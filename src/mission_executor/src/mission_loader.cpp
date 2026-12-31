#include "mission_executor/mission_loader.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <regex>
#include <sstream>
#include <unordered_map>

#include <ament_index_cpp/get_packages_with_prefixes.hpp>
#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_cpp/utils/shared_library.h>
#include <behaviortree_cpp/xml_parsing.h>
#include <behaviortree_ros2/plugins.hpp>

#include "search_settings.hpp"

namespace mission_executor
{

namespace
{

namespace fs = std::filesystem;
using tinyxml2::XMLElement;

fs::path shareOf(const std::map<std::string, std::string> & installed, const std::string & package)
{
  return (fs::path(installed.at(package)) / "share" / package).lexically_normal();
}

// Sorted, so that every run reports the same. A link to a deleted source file is not a file.
std::vector<fs::path> filesIn(const fs::path & directory, const std::string & extension)
{
  std::vector<fs::path> files;
  std::error_code none;
  for (const auto & entry : fs::directory_iterator(directory, none)) {
    if (entry.path().extension() == extension && entry.is_regular_file()) {
      files.push_back(entry.path());
    }
  }
  std::sort(files.begin(), files.end());
  return files;
}

std::string attribute(const XMLElement & element, const char * name)
{
  const char * value = element.Attribute(name);
  return value == nullptr ? "" : value;
}

bool autoremaps(const XMLElement & call)
{
  return call.Attribute("_autoremap") && BT::convertFromString<bool>(attribute(call, "_autoremap"));
}

// The element and everything in it, parents first. A created tree has its nodes in this order.
void collect(const XMLElement & element, std::vector<const XMLElement *> & elements)
{
  elements.push_back(&element);
  for (auto child = element.FirstChildElement(); child; child = child->NextSiblingElement()) {
    collect(*child, elements);
  }
}

std::vector<const XMLElement *> nodesOf(const XMLElement & behavior_tree)
{
  std::vector<const XMLElement *> elements;
  collect(behavior_tree, elements);
  elements.erase(elements.begin());
  return elements;
}

// The registered name of the node that an element stands for.
std::string nodeName(const XMLElement & element)
{
  const std::string tag = element.Name();
  const bool generic =
    tag == "Action" || tag == "Condition" || tag == "Control" || tag == "Decorator";
  return generic ? attribute(element, "ID") : tag;
}

void registerPlugin(
  BT::BehaviorTreeFactory & factory, const fs::path & file, const BT::RosNodeParams & params)
{
  BT::SharedLibrary library(file.string());
  if (library.hasSymbol(BT::ROS_PLUGIN_SYMBOL)) {
    ::RegisterRosNode(factory, file, params);
  } else if (library.hasSymbol(BT::PLUGIN_SYMBOL)) {
    factory.registerFromPlugin(file.string());
  } else {
    throw BT::RuntimeError(
      "registers no nodes; it needs BT_REGISTER_ROS_NODES and the definition BT_PLUGIN_EXPORT");
  }
}

std::set<std::string> nodesIn(const fs::path & plugin, const BT::RosNodeParams & params)
{
  BT::BehaviorTreeFactory factory;
  registerPlugin(factory, plugin, params);
  std::set<std::string> nodes;
  for (const auto & [name, manifest] : factory.manifests()) {
    if (factory.builtinNodes().count(name) == 0) {
      nodes.insert(name);
    }
  }
  return nodes;
}

// Only for a message about a mission that is refused anyway: which installed packages have it?
std::string owners(
  const std::map<std::string, std::string> & installed, const std::vector<std::string> & declared,
  const std::function<bool(const fs::path &)> & has)
{
  std::string found;
  for (const auto & [package, prefix] : installed) {
    if (
      std::find(declared.begin(), declared.end(), package) == declared.end() &&
      has(shareOf(installed, package))) {
      found += (found.empty() ? "" : " and ") + package;
    }
  }
  return found.empty() ? "no installed package has it"
                       : found + " has it: add that package to `packages`";
}

bool definesTree(const fs::path & share, const std::string & id)
{
  for (const auto & file : filesIn(share / "trees", ".xml")) {
    tinyxml2::XMLDocument xml;
    if (xml.LoadFile(file.c_str()) != tinyxml2::XML_SUCCESS || !xml.RootElement()) {
      continue;
    }
    for (auto tree = xml.RootElement()->FirstChildElement("BehaviorTree"); tree;
         tree = tree->NextSiblingElement("BehaviorTree")) {
      if (attribute(*tree, "ID") == id) {
        return true;
      }
    }
  }
  return false;
}

bool definesNode(const fs::path & share, const std::string & name, const BT::RosNodeParams & params)
{
  for (const auto & file : filesIn(share / "plugins", ".so")) {
    try {
      if (nodesIn(file, params).count(name) != 0) {
        return true;
      }
    } catch (const std::exception &) {
      continue;  // Not a plugin of ours, or broken: this package is not the answer.
    }
  }
  return false;
}

// The ports that our own nodes cannot work without. BehaviorTree.CPP says nothing when a tree leaves
// one out, and the node would only find out in flight.
const std::map<std::string, std::vector<std::string>> kNeeded = {
  {"GoTo", {"x", "y", "z", "frame"}},
  {"Takeoff", {"height"}},
  {"TimeLimit", {"seconds"}},
  {"Wait", {"seconds"}}};

// How a script uses the blackboard entry `key`.
struct ScriptUse
{
  enum Kind { kReads, kAssigns, kCreates, kChanges } kind;  // the last one is += and the like
  std::string key;
};

std::vector<ScriptUse> usesOf(const std::string & script, const BT::NodeConfig & config)
{
  // Text and numbers are matched first, so that nothing inside them looks like a name.
  static const std::regex token(
    R"('[^']*'|"[^"]*"|\d\w*|([A-Za-z_@]\w*)(?:\s*(:=|[-+*/]=|=(?!=)))?)");
  std::vector<ScriptUse> uses;
  for (std::sregex_iterator it(script.begin(), script.end(), token), end; it != end; ++it) {
    const auto name = (*it)[1].str();
    if (
      name.empty() || name == "true" || name == "false" ||
      (config.enums && config.enums->count(name) != 0)) {
      continue;
    }
    const auto assignment = (*it)[2].str();
    uses.push_back(
      {assignment == ":="   ? ScriptUse::kCreates
       : assignment == "="  ? ScriptUse::kAssigns
       : assignment.empty() ? ScriptUse::kReads
                            : ScriptUse::kChanges,
       name});
  }
  return uses;
}

}  // namespace

MissionLoader::MissionLoader(
  std::vector<std::string> packages, const std::string & mission, BT::BehaviorTreeFactory & factory,
  const BT::RosNodeParams & params)
: installed_(ament_index_cpp::get_packages_with_prefixes()), mission_(mission)
{
  if (packages.empty()) {
    throw MissionError("no package given: mission_packages must start with the mission's own");
  }
  const auto own_package = packages.front();
  packages.push_back("mission_executor");
  for (const auto & package : packages) {
    if (isDeclared(package)) {
      continue;
    }
    if (installed_.count(package) == 0) {
      problems_.push_back("package " + package + " is not installed");
      continue;
    }
    const auto share = shareOf(installed_, package);
    if (filesIn(share / "trees", ".xml").empty() && filesIn(share / "plugins", ".so").empty()) {
      problems_.push_back(
        "package " + package + " has neither trees (share/" + package +
        "/trees/*.xml) nor nodes (share/" + package + "/plugins/*.so)");
      continue;
    }
    packages_.push_back(package);
  }
  throwIfProblems();

  loadPlugins(factory, params);
  for (const auto & package : packages_) {
    readTrees(package);
  }
  for (const auto & [id, tree] : trees_) {
    if (factory.manifests().count(id) != 0) {
      const auto owner = node_owner_.find(id);
      problems_.push_back(
        position(tree) + ": tree " + id + " has the name of a node in " +
        (owner == node_owner_.end() ? "BehaviorTree.CPP" : owner->second));
    }
  }
  const auto root = trees_.find(mission_);
  if (root == trees_.end()) {
    problems_.push_back(
      "tree " + mission_ + " is not in " + own_package + "/trees; " +
      owners(installed_, packages_, [&](const fs::path & share) {
        return definesTree(share, mission_);
      }));
  } else if (files_[root->second.file].label.rfind(own_package + "/", 0) != 0) {
    problems_.push_back(
      position(root->second) + ": tree " + mission_ + " is not in " + own_package +
      ", the mission's own package; call it from a tree there with <SubTree ID=\"" + mission_ +
      "\"/>");
  }
  throwIfProblems();
  checkUsedFiles(factory, params);
}

bool MissionLoader::isDeclared(const std::string & package) const
{
  return std::find(packages_.begin(), packages_.end(), package) != packages_.end();
}

std::string MissionLoader::position(size_t file, const XMLElement & element) const
{
  return files_[file].label + ":" + std::to_string(element.GetLineNum());
}

void MissionLoader::throwIfProblems() const
{
  std::string all;
  for (const auto & problem : problems_) {
    all += (all.empty() ? "" : "\n") + problem;
  }
  if (!all.empty()) {
    throw MissionError(all);
  }
}

void MissionLoader::loadPlugins(BT::BehaviorTreeFactory & factory, const BT::RosNodeParams & params)
{
  for (const auto & package : packages_) {
    for (const auto & file : filesIn(shareOf(installed_, package) / "plugins", ".so")) {
      const auto label = package + "/plugins/" + file.filename().string();
      try {
        registerPlugin(factory, file, params);
      } catch (const std::exception & error) {
        // A name that is taken stops the plugin halfway. Alone, it shows all its names.
        const auto known = problems_.size();
        try {
          for (const auto & node : nodesIn(file, params)) {
            const auto owner = node_owner_.find(node);
            if (owner != node_owner_.end()) {
              problems_.push_back(label + ": node " + node + " is also in " + owner->second);
            }
          }
        } catch (const std::exception &) {
          // It fails alone too, for the reason above.
        }
        if (problems_.size() == known) {
          problems_.push_back(label + ": " + error.what());
        }
      }
      for (const auto & [node, manifest] : factory.manifests()) {
        if (factory.builtinNodes().count(node) == 0) {
          node_owner_.emplace(node, label);
        }
      }
    }
  }
}

void MissionLoader::readTrees(const std::string & package)
{
  for (const auto & file : filesIn(shareOf(installed_, package) / "trees", ".xml")) {
    readFile(file, package + "/trees/" + file.filename().string());
  }
}

size_t MissionLoader::readFile(const fs::path & path, const std::string & label)
{
  const auto [known, added] = file_index_.emplace(fs::weakly_canonical(path), files_.size());
  if (!added) {
    return known->second;
  }
  const size_t index = files_.size();
  std::ifstream stream(path);
  files_.push_back(
    {path,
     label,
     {std::istreambuf_iterator<char>(stream), {}},
     std::make_unique<tinyxml2::XMLDocument>(),
     {},
     {}});
  auto & xml = *files_[index].xml;
  if (xml.Parse(files_[index].text.c_str()) != tinyxml2::XML_SUCCESS || !xml.RootElement()) {
    problems_.push_back(
      label + ":" + std::to_string(xml.ErrorLineNum()) +
      ": not valid XML: " + (xml.Error() ? xml.ErrorName() : "no root element"));
    return index;
  }
  for (auto tree = xml.RootElement()->FirstChildElement("BehaviorTree"); tree;
       tree = tree->NextSiblingElement("BehaviorTree")) {
    const auto id = attribute(*tree, "ID");
    if (id.empty()) {
      problems_.push_back(position(index, *tree) + ": <BehaviorTree> needs an ID");
      continue;
    }
    const auto [first, unique] = trees_.emplace(id, Definition{index, tree});
    if (!unique) {
      problems_.push_back(
        position(index, *tree) + ": tree " + id + " is also in " + position(first->second));
    }
  }
  for (auto include = xml.RootElement()->FirstChildElement("include"); include;
       include = include->NextSiblingElement("include")) {
    readInclude(index, *include);
  }
  return index;
}

// Finds the same file as BehaviorTree.CPP, which would also take it from any other package. A
// mistake counts only if the mission uses the file with the <include>.
void MissionLoader::readInclude(size_t file, const XMLElement & include)
{
  const auto where = position(file, include) + ": ";
  const auto written = attribute(include, "path");
  const auto package = attribute(include, "ros_pkg");
  fs::path path = written;
  if (path.is_relative()) {
    if (!package.empty() && installed_.count(package) == 0) {
      files_[file].include_problems.push_back(where + "package " + package + " is not installed");
      return;
    }
    path =
      (package.empty() ? files_[file].path.parent_path() : shareOf(installed_, package)) / path;
  }
  path = path.lexically_normal();
  std::string owner;
  for (const auto & [name, prefix] : installed_) {
    const auto inside = path.lexically_relative(shareOf(installed_, name));
    if (!inside.empty() && *inside.begin() != "..") {
      owner = name;
      break;
    }
  }
  if (owner.empty()) {
    files_[file].include_problems.push_back(
      where + "included file " + path.string() + " is not in a package");
  } else if (!isDeclared(owner)) {
    files_[file].include_problems.push_back(
      where + "included file " + written + " is in " + owner +
      ", which the mission does not declare: add that package to `packages`");
  } else if (written.empty() || !fs::is_regular_file(path)) {
    files_[file].include_problems.push_back(
      where + "included file '" + written + "' does not exist");
  } else {
    const auto share = shareOf(installed_, owner);
    // Not in one expression with files_[file]: reading a file can move the others.
    const auto included =
      readFile(path, owner + "/" + path.lexically_relative(share).generic_string());
    files_[file].includes.push_back(included);
  }
}

// BehaviorTree.CPP loads files, not trees, so everything in a file that the mission uses must be
// right. Files that it does not use may need packages that it does not declare.
void MissionLoader::checkUsedFiles(
  const BT::BehaviorTreeFactory & factory, const BT::RosNodeParams & params)
{
  std::vector<size_t> open{trees_.at(mission_).file};
  while (!open.empty()) {
    const size_t file = open.back();
    open.pop_back();
    if (!used_files_.insert(file).second) {
      continue;
    }
    open.insert(open.end(), files_[file].includes.begin(), files_[file].includes.end());
    problems_.insert(
      problems_.end(), files_[file].include_problems.begin(), files_[file].include_problems.end());
    for (const auto & [id, tree] : trees_) {
      if (tree.file != file) {
        continue;
      }
      for (const auto * element : nodesOf(*tree.element)) {
        const auto where = position(file, *element) + ": ";
        const auto name = nodeName(*element);
        if (name == "SubTree") {
          const auto called = attribute(*element, "ID");
          const auto target = trees_.find(called);
          if (target != trees_.end()) {
            open.push_back(target->second.file);
          } else if (!called.empty()) {
            problems_.push_back(
              where + "tree " + called + " is in no package of this mission; " +
              owners(installed_, packages_, [&](const fs::path & share) {
                return definesTree(share, called);
              }));
          }
        } else if (name.empty() || factory.manifests().count(name) != 0) {
          continue;
        } else if (trees_.count(name) != 0) {
          problems_.push_back(
            where + name + " is a tree, not a node: write <SubTree ID=\"" + name + "\" .../>");
        } else {
          problems_.push_back(
            where + "node " + name + " is in no package of this mission; " +
            owners(installed_, packages_, [&](const fs::path & share) {
              return definesNode(share, name, params);
            }));
        }
      }
    }
  }
  throwIfProblems();

  std::unordered_map<std::string, BT::NodeType> nodes;
  for (const auto & [name, manifest] : factory.manifests()) {
    nodes.emplace(name, manifest.type);
  }
  for (const size_t file : used_files_) {
    try {
      // Registering checks this too, but counts the lines of a copy without blank lines.
      BT::VerifyXML(files_[file].text, nodes);
    } catch (const std::exception & error) {
      problems_.push_back(files_[file].label + ": " + error.what());
    }
  }
  throwIfProblems();
}

// Registers the text that was checked: the file can have changed since.
void MissionLoader::registerTrees(BT::BehaviorTreeFactory & factory) const
{
  for (const size_t file : used_files_) {
    tinyxml2::XMLDocument xml;
    xml.Parse(files_[file].text.c_str());
    // The included files are registered here too, and nobody has to find them again.
    while (auto * include = xml.RootElement()->FirstChildElement("include")) {
      xml.RootElement()->DeleteChild(include);
    }
    tinyxml2::XMLPrinter printer;
    xml.Print(&printer);
    try {
      factory.registerBehaviorTreeFromText(printer.CStr());
    } catch (const std::exception & error) {
      throw MissionError(files_[file].label + ": " + error.what());
    }
  }
}

// BehaviorTree.CPP does not say in which file it failed. Find the innermost tree that fails alone
// in the same way.
std::string MissionLoader::culprit(
  BT::BehaviorTreeFactory & factory, const std::string & error) const
{
  std::set<std::string> visited;
  std::string found;
  std::function<void(const std::string &)> visit = [&](const std::string & id) {
    if (!visited.insert(id).second) {
      return;
    }
    for (const auto * element : nodesOf(*trees_.at(id).element)) {
      if (nodeName(*element) == "SubTree") {
        visit(attribute(*element, "ID"));
      }
    }
    if (!found.empty()) {
      return;
    }
    try {
      const auto tree = factory.createTree(id);
    } catch (const std::exception & alone) {
      if (alone.what() == error) {
        found = position(trees_.at(id));
      }
    }
  };
  visit(mission_);
  return found.empty() ? position(trees_.at(mission_)) : found;
}

void MissionLoader::check(
  BT::BehaviorTreeFactory & factory, const std::function<void(BT::Blackboard &)> & set_values,
  std::optional<TakeoffLimits> takeoff) const
{
  // Like TreeExecutionServer: the mission's blackboard has an empty one above it.
  const auto global = BT::Blackboard::create();
  BT::Tree tree;
  try {
    tree = factory.createTree(mission_, BT::Blackboard::create(global));
    set_values(*tree.rootBlackboard());
  } catch (const std::exception & error) {
    throw MissionError(culprit(factory, error.what()) + ": " + error.what());
  }

  // A scope is one use of a tree, with its own blackboard. BehaviorTree.CPP already joined the
  // entries that are passed on, so a value set anywhere is found under every name it has.
  struct Use
  {
    size_t scope, node;
    std::string key;
  };
  const auto & scopes = tree.subtrees;
  std::vector<std::vector<const XMLElement *>> elements;
  std::map<const BT::TreeNode *, Use> callers;
  std::vector<Use> reads, assignments, changes, writes;
  const auto where = [&](const Use & use) {
    return position(trees_.at(scopes[use.scope]->tree_ID).file, *elements[use.scope][use.node]);
  };
  std::set<std::string> problems;
  for (size_t scope = 0; scope < scopes.size(); ++scope) {
    elements.push_back(nodesOf(*trees_.at(scopes[scope]->tree_ID).element));
    for (size_t node = 0; node < scopes[scope]->nodes.size(); ++node) {
      const BT::TreeNode & self = *scopes[scope]->nodes[node];
      const auto & config = self.config();
      std::vector<std::string> scripts;
      for (const auto & [when, script] : config.pre_conditions) {
        scripts.push_back(script);
      }
      for (const auto & [when, script] : config.post_conditions) {
        scripts.push_back(script);
      }
      if (self.type() == BT::NodeType::SUBTREE) {
        const auto * call = dynamic_cast<const BT::DecoratorNode *>(&self);
        callers[call->child()] = {scope, node, ""};
      } else {
        for (const auto & [port, value] : config.input_ports) {
          const auto key = BT::TreeNode::getRemappedKey(port, value);
          if (key) {
            // Also the ports that a node reads and writes: it needs a value to begin with.
            reads.push_back({scope, node, std::string(key.value())});
          } else if (
            (self.registrationName() == "Script" && port == "code") ||
            (self.registrationName() == "ScriptCondition" && port == "code") ||
            (self.registrationName() == "Precondition" && port == "if")) {
            scripts.push_back(value);
          } else if (self.registrationName() == "SetBlackboard" && port == "output_key") {
            if (value.empty()) {
              problems.insert(where({scope, node, ""}) + ": SetBlackboard needs an output_key");
            } else {
              writes.push_back({scope, node, value});
            }
          }
        }
        for (const auto & [port, value] : config.output_ports) {
          const auto key = BT::TreeNode::getRemappedKey(port, value);
          if (key && config.input_ports.count(port) == 0) {
            writes.push_back({scope, node, std::string(key.value())});
          }
        }
      }
      for (const auto & script : scripts) {
        for (const auto & use : usesOf(script, config)) {
          if (use.kind == ScriptUse::kChanges) {  // needs a value first, and changes it
            reads.push_back({scope, node, use.key});
            changes.push_back({scope, node, use.key});
            continue;
          }
          (use.kind == ScriptUse::kReads     ? reads
           : use.kind == ScriptUse::kAssigns ? assignments
                                             : writes)
            .push_back({scope, node, use.key});
        }
      }
    }
  }

  // `x = 1` in a script needs an entry x, which any port that uses {x} has created by now.
  for (const auto & use : assignments) {
    (scopes[use.scope]->blackboard->getEntry(use.key) ? writes : reads).push_back(use);
  }
  const auto entry = [&](const Use & use) {
    auto & board = *scopes[use.scope]->blackboard;
    if (!board.getEntry(use.key)) {
      board.createEntry(use.key, BT::PortInfo());
    }
    return board.getEntry(use.key);
  };
  std::set<std::shared_ptr<BT::Blackboard::Entry>> written;
  for (const auto & use : writes) {
    written.insert(entry(use));
  }
  auto changing = written;  // what need not keep the value that it has before takeoff
  for (const auto & use : changes) {
    changing.insert(entry(use));
  }

  const auto keyOf = [](const std::string & port, const std::string & value) {
    const auto key = BT::TreeNode::getRemappedKey(port, value);
    return key ? std::optional(std::string(key.value())) : std::nullopt;
  };

  // The scopes below are separate. Walk the expanded tree once in document order to see
  // which takeoffs still start at mission height zero, even across subtree calls.
  std::set<const BT::TreeNode *> before_landing;
  bool landed = false;
  BT::applyRecursiveVisitor(tree.rootNode(), [&](const BT::TreeNode * item) {
    if (item->registrationName() == "Land") {
      landed = true;
    } else if (!landed && item->registrationName() == "Takeoff") {
      before_landing.insert(item);
    }
  });

  // BehaviorTree.CPP takes "3 s" for 3 and "0,5" for 0, so look at every text that becomes a number.
  // Those of the mission's own parameters are numbers in the tree already.
  std::map<std::shared_ptr<BT::Blackboard::Entry>, std::string> texts;
  const auto parameters = BT::Blackboard::create();
  set_values(*parameters);
  for (const auto key : parameters->getKeys()) {
    const auto & value = parameters->getEntry(std::string(key))->value;
    if (value.isString()) {
      texts[tree.rootBlackboard()->getEntry(std::string(key))] = value.cast<std::string>();
    }
  }
  for (size_t scope = 0; scope < scopes.size(); ++scope) {
    for (size_t node = 0; node < scopes[scope]->nodes.size(); ++node) {
      const BT::TreeNode & self = *scopes[scope]->nodes[node];
      const auto & given = self.config().input_ports;
      const auto problem = where({scope, node, ""}) + ": " + self.registrationName() + " needs a ";
      const auto known = kNeeded.find(self.registrationName());
      const auto needed = known == kNeeded.end() ? std::vector<std::string>{} : known->second;
      for (const auto & port : needed) {
        const auto value = given.find(port);
        if (value == given.end() || value->second.empty()) {
          problems.insert(problem + "value for " + port);
        }
      }
      // The check before takeoff can only look for a server whose name stays the same.
      for (const std::string port : {"action_name", "service_name"}) {
        const auto value = given.find(port);
        const auto key = value == given.end() ? std::nullopt : keyOf(port, value->second);
        if (key && changing.count(entry({scope, node, *key})) != 0) {
          problems.insert(
            where({scope, node, ""}) + ": the server of " + self.registrationName() + " is {" +
            *key + "}, which the tree changes; every server must be known before takeoff");
        }
      }
      // Static port combinations that the flight adapter always refuses in flight.
      const auto static_port = [&](const std::string & port) -> std::optional<std::string> {
        const auto used = given.find(port);
        if (used == given.end()) {
          return std::nullopt;
        }
        if (const auto key = BT::TreeNode::getRemappedKey(port, used->second)) {
          const auto source = entry({scope, node, std::string(key.value())});
          if (source->value.empty() || changing.count(source) != 0) {
            return std::nullopt;
          }
          const auto parameter = texts.find(source);
          if (parameter != texts.end()) {
            return parameter->second;
          }
          return source->value.isString() ? std::optional(source->value.cast<std::string>())
                                          : std::nullopt;
        }
        return used->second;
      };
      const auto static_number = [&](const std::string & port) -> std::optional<double> {
        const auto used = given.find(port);
        if (used == given.end() || used->second.empty()) {
          return std::nullopt;
        }
        if (const auto key = BT::TreeNode::getRemappedKey(port, used->second)) {
          const auto source = entry({scope, node, std::string(key.value())});
          if (source->value.empty() || changing.count(source) != 0) {
            return std::nullopt;
          }
        }
        const auto number = self.getInput<double>(port);
        return number ? std::optional(number.value()) : std::nullopt;
      };
      const auto valid_frame = [](const std::string & f) {
        return f == "mission" || f == "takeoff" || f == "body_level";
      };
      const auto & reg = self.registrationName();
      const auto require_non_negative = [&](const std::string & port) {
        if (const auto v = static_number(port); v && std::isfinite(*v) && *v < 0.0) {
          problems.insert(where({scope, node, ""}) + ": " + reg + " needs a non-negative " + port);
        }
      };
      const auto require_positive = [&](const std::string & port) {
        if (const auto v = static_number(port); v && std::isfinite(*v) && *v <= 0.0) {
          problems.insert(where({scope, node, ""}) + ": " + reg + " needs a positive " + port);
        }
      };
      if (reg == "Hold") {
        const auto dur = static_number("duration");
        std::optional<bool> until;
        if (given.count("until_replaced") != 0) {
          const auto & raw = given.at("until_replaced");
          bool dynamic = false;
          if (const auto key = BT::TreeNode::getRemappedKey("until_replaced", raw)) {
            const auto source = entry({scope, node, std::string(key.value())});
            dynamic = source->value.empty() || changing.count(source) != 0;
          }
          if (!dynamic) {
            if (const auto parsed = self.getInput<bool>("until_replaced")) {
              until = parsed.value();
            } else {
              problems.insert(
                where({scope, node, ""}) + ": Hold needs true or false for until_replaced, not " +
                raw);
            }
          }
        }
        if (dur && std::isfinite(*dur) && *dur < 0.0) {
          problems.insert(where({scope, node, ""}) + ": Hold needs a non-negative duration");
        } else if (dur && std::isfinite(*dur) && until) {
          if (*until && *dur > 0.0) {
            problems.insert(
              where({scope, node, ""}) + ": Hold cannot use both duration and until_replaced");
          } else if (!*until && *dur == 0.0) {
            problems.insert(
              where({scope, node, ""}) +
              ": Hold needs either a positive duration or until_replaced=\"true\"");
          }
        }
      } else if (reg == "SearchArea") {
        // What the tree sets itself is checked when the search begins.
        const bool known_now = std::none_of(given.begin(), given.end(), [&](const auto & port) {
          const auto key = keyOf(port.first, port.second);
          return key && changing.count(entry({scope, node, *key})) != 0;
        });
        try {
          if (known_now) {
            SearchSettings::read(self);
          }
        } catch (const std::exception & error) {
          problems.insert(where({scope, node, ""}) + ": " + error.what());
        }
        const auto & search = dynamic_cast<const BT::ControlNode &>(self);
        if (
          search.childrenCount() != 2 || search.child(0)->registrationName() != "GoTo" ||
          search.child(1)->registrationName() != "Hold") {
          problems.insert(where({scope, node, ""}) + ": SearchArea needs GoTo then Hold");
        } else {
          // The lanes are places in mission, and only a timed Hold ends by itself.
          if (search.child(0)->getInput<std::string>("frame").value_or("") != "mission") {
            problems.insert(where({scope, node, ""}) + ": SearchArea needs GoTo frame=\"mission\"");
          }
          if (!(search.child(1)->getInput<double>("duration").value_or(0) > 0)) {
            problems.insert(
              where({scope, node, ""}) + ": SearchArea needs Hold with a positive duration");
          }
        }
      } else if (reg == "Takeoff") {
        require_positive("height");
        if (const auto h = static_number("height"); takeoff && h && std::isfinite(*h) && *h > 0) {
          // Takeoff.action carries a float. FlightCore applies the margin only to allowed_space.
          const double height = static_cast<float>(*h);
          const auto above = [](double value, double limit) {
            constexpr double kRelativeMargin = 1e-6;  // flight_core.above
            return value > limit + kRelativeMargin * std::max(1.0, std::abs(limit));
          };
          const auto refuse = [&](const char * field, double limit) {
            std::ostringstream text;
            text << where({scope, node, ""}) << ": Takeoff height " << std::setprecision(9) << *h
                 << " m is outside the vehicle limits: " << field << " is " << limit << " m";
            problems.insert(text.str());
          };
          if (height < takeoff->min_takeoff_height) {
            refuse("flight.min_takeoff_height_m", takeoff->min_takeoff_height);
          } else if (before_landing.count(&self)) {
            if (above(height, takeoff->max_height)) {
              refuse("allowed_space.max_height_m", takeoff->max_height);
            } else if (above(takeoff->min_height, height)) {
              refuse("allowed_space.min_height_m", takeoff->min_height);
            }
          }
        }
        require_non_negative("max_climb_speed");
        require_non_negative("timeout");
      } else if (reg == "GoTo") {
        for (const char * p :
             {"max_horizontal_speed", "max_vertical_speed", "max_yaw_rate", "tolerance",
              "settle_time", "timeout"}) {
          require_non_negative(p);
        }
        if (const auto frame = static_port("frame");
            frame && !frame->empty() && !valid_frame(*frame)) {
          problems.insert(
            where({scope, node, ""}) + ": GoTo has unknown frame '" + *frame +
            "': use mission, takeoff or body_level");
        }
        const auto mode = given.count("heading_mode") ? static_port("heading_mode")
                                                      : std::optional<std::string>("keep");
        if (mode) {
          if (
            *mode != "keep" && *mode != "angle" && *mode != "face_point" && *mode != "face_path") {
            problems.insert(
              where({scope, node, ""}) + ": GoTo has unknown heading_mode '" + *mode +
              "': use keep, angle, face_point or face_path");
          } else {
            if (*mode == "angle" && !given.count("heading")) {
              problems.insert(
                where({scope, node, ""}) + ": GoTo with heading_mode 'angle' needs heading");
            }
            if (*mode == "face_point") {
              for (const char * p : {"face_x", "face_y", "face_frame"}) {
                if (!given.count(p)) {
                  problems.insert(
                    where({scope, node, ""}) + ": GoTo with heading_mode 'face_point' needs " + p);
                }
              }
              if (const auto ff = static_port("face_frame");
                  ff && !ff->empty() && !valid_frame(*ff)) {
                problems.insert(
                  where({scope, node, ""}) + ": GoTo has unknown face_frame '" + *ff +
                  "': use mission, takeoff or body_level");
              }
            }
            for (const auto & [p, owner_mode] :
                 std::initializer_list<std::pair<const char *, const char *>>{
                   {"heading", "angle"},
                   {"face_x", "face_point"},
                   {"face_y", "face_point"},
                   {"face_frame", "face_point"}}) {
              if (given.count(p) && *mode != owner_mode) {
                problems.insert(
                  where({scope, node, ""}) + ": GoTo with heading_mode '" + *mode +
                  "' does not use " + p);
              }
            }
          }
        }
      } else if (reg == "BeginMission") {
        for (const char * p :
             {"max_horizontal_speed", "max_climb_speed", "max_descent_speed", "max_yaw_rate",
              "max_radius", "min_height", "max_height"}) {
          require_non_negative(p);
        }
        if (given.count("min_height") != given.count("max_height")) {
          problems.insert(
            where({scope, node, ""}) +
            ": BeginMission needs both min_height and max_height, or neither");
        } else if (const auto low = static_number("min_height"), high = static_number("max_height");
                   low && high && *low > *high) {
          problems.insert(
            where({scope, node, ""}) + ": BeginMission min_height must not be above max_height");
        }
      } else if (reg == "TimeLimit") {
        require_positive("seconds");
      } else if (reg == "Wait") {
        require_non_negative("seconds");
      } else if (reg == "TargetVisible") {
        require_non_negative("max_age_s");
      }
      // Not from the node itself: a subtree has no pointer to its manifest.
      const auto manifest = factory.manifests().find(self.registrationName());
      if (manifest == factory.manifests().end()) {
        continue;
      }
      for (const auto & [port, info] : manifest->second.ports) {
        const auto used = given.find(port);
        if (info.type() != typeid(double) || used == given.end() || used->second.empty()) {
          continue;
        }
        const std::string & value = used->second;
        std::string text = value;
        if (const auto key = BT::TreeNode::getRemappedKey(port, value)) {
          const auto source = entry({scope, node, std::string(key.value())});
          if (source->value.empty() || changing.count(source) != 0) {
            continue;  // nobody sets it, see below, or it comes in flight
          }
          const auto parameter = texts.find(source);
          text = parameter != texts.end()               ? parameter->second
                 : source->value.type() == typeid(bool) ? "a bool"
                 : source->value.isString()             ? source->value.cast<std::string>()
                                                        : "";
        }
        char * end = nullptr;
        std::strtod(text.c_str(), &end);
        const bool complete = *end == '\0';
        const auto number = self.getInput<double>(port);
        if (!complete || !number || !std::isfinite(number.value())) {
          problems.insert(problem + "number for " + port + ", not " + value);
        }
      }
    }
  }

  for (const auto & read : reads) {
    const auto wanted = entry(read);
    if (!wanted->value.empty() || written.count(wanted) != 0) {
      continue;
    }
    const auto reader =
      scopes[read.scope]->nodes[read.node]->registrationName() + " in " + where(read);
    // Follow the value outwards, to the call that does not pass it on. No call passes @ or _ names.
    auto missing = read;
    const auto starts_with = [&](char mark) { return missing.key.front() == mark; };
    while (missing.scope != 0 && !starts_with('@') && !starts_with('_')) {
      const auto & caller = callers.at(scopes[missing.scope]->nodes.front().get());
      const auto & call = *elements[caller.scope][caller.node];
      const auto passed = attribute(call, missing.key.c_str());
      const auto outer = BT::TreeNode::getRemappedKey(missing.key, passed);
      if (outer) {
        missing = {caller.scope, caller.node, std::string(outer.value())};
      } else if (passed.empty() && autoremaps(call)) {
        missing = {caller.scope, caller.node, missing.key};
      } else {
        problems.insert(
          where(caller) + ": subtree " + scopes[missing.scope]->tree_ID + " is called without " +
          missing.key + ", which " + reader + " needs");
        break;
      }
    }
    if (missing.scope == 0 || starts_with('@') || starts_with('_')) {
      problems.insert(
        where(missing) + ": {" + missing.key + "} is never set, but " + reader + " needs it: " +
        (starts_with('_') ? "a name with _ stays inside its tree, and no node there writes it"
                          : "it is not a parameter of the mission, and no node writes it"));
    }
  }
  // _autoremap passes the caller's values, but BehaviorTree.CPP creates the tree before the mission
  // or a node has set them, and then takes the default of the subtree's model instead.
  for (const auto & [first, caller] : callers) {
    const auto & call = *elements[caller.scope][caller.node];
    if (!autoremaps(call)) {
      continue;
    }
    for (size_t scope = 0; scope < scopes.size(); ++scope) {
      if (scopes[scope]->nodes.front().get() != first) {
        continue;
      }
      for (const auto & key : scopes[scope]->blackboard->getKeyNames()) {
        const auto outer = scopes[caller.scope]->blackboard->getEntry(key);
        if (
          key.front() != '_' && !call.Attribute(key.c_str()) && outer &&
          outer != scopes[scope]->blackboard->getEntry(key)) {
          problems.insert(
            where(caller) + ": subtree " + scopes[scope]->tree_ID + " has a default for " + key +
            ", which _autoremap would use instead of the caller's value: pass " + key + "=\"{" +
            key + "}\", or a value of your own");
        }
      }
    }
  }
  std::string all;
  for (const auto & problem : problems) {
    all += (all.empty() ? "" : "\n") + problem;
  }
  if (!all.empty()) {
    throw MissionError(all);
  }
}

}  // namespace mission_executor
