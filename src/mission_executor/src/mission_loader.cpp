#include "mission_executor/mission_loader.hpp"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <optional>
#include <regex>
#include <unordered_map>

#include <ament_index_cpp/get_packages_with_prefixes.hpp>
#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_cpp/utils/shared_library.h>
#include <behaviortree_cpp/xml_parsing.h>
#include <behaviortree_ros2/plugins.hpp>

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
  try {
    return call.Attribute("_autoremap") &&
           BT::convertFromString<bool>(attribute(call, "_autoremap"));
  } catch (const std::exception &) {
    return true;  // Creating the tree finds the same mistake, and check() names the file.
  }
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

// How a script uses the blackboard entry `key`.
struct ScriptUse
{
  enum Kind { kReads, kAssigns, kCreates } kind;
  std::string key;
};

std::vector<ScriptUse> usesOf(const std::string & script, const BT::NodeConfig & config)
{
  // Text and numbers are matched first, so that nothing inside them looks like a name.
  static const std::regex token(R"('[^']*'|"[^"]*"|\d\w*|([A-Za-z_@]\w*)(?:\s*(:=|=(?!=)))?)");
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
      {assignment == ":="  ? ScriptUse::kCreates
       : assignment == "=" ? ScriptUse::kAssigns
                           : ScriptUse::kReads,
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
        // First into a factory of its own: a name that is taken would stop the plugin halfway.
        bool unique = true;
        for (const auto & node : nodesIn(file, params)) {
          const auto [owner, added] = node_owner_.emplace(node, label);
          if (!added) {
            unique = false;
            problems_.push_back(label + ": node " + node + " is also in " + owner->second);
          }
        }
        if (unique) {
          registerPlugin(factory, file, params);
        }
      } catch (const std::exception & error) {
        problems_.push_back(label + ": " + error.what());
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
  files_.push_back({path, label, std::make_unique<tinyxml2::XMLDocument>(), {}, {}});
  auto & xml = *files_[index].xml;
  if (xml.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS || !xml.RootElement()) {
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
        } else if (!name.empty() && factory.manifests().count(name) == 0) {
          problems_.push_back(
            where + "node " + name + " is in no package of this mission; " +
            owners(installed_, packages_, [&](const fs::path & share) {
              return definesNode(share, name, params);
            }));
        }
      }
    }
  }
  checkSubtreeInputs();
  throwIfProblems();

  std::unordered_map<std::string, BT::NodeType> nodes;
  for (const auto & [name, manifest] : factory.manifests()) {
    nodes.emplace(name, manifest.type);
  }
  for (const size_t file : used_files_) {
    try {
      // Registering checks this too, but counts the lines of a copy without blank lines.
      std::ifstream stream(files_[file].path);
      const std::string content{std::istreambuf_iterator<char>(stream), {}};
      BT::VerifyXML(content, nodes);
    } catch (const std::exception & error) {
      problems_.push_back(files_[file].label + ": " + error.what());
    }
  }
  throwIfProblems();
}

// The inputs that a <TreeNodesModel> declares for a subtree.
void MissionLoader::checkSubtreeInputs()
{
  struct Port
  {
    std::string position, kind;
    std::optional<std::string> fallback;
  };
  std::map<std::string, std::map<std::string, Port>> models;
  for (const size_t file : used_files_) {
    const auto * all = files_[file].xml->RootElement()->FirstChildElement("TreeNodesModel");
    for (auto model = all ? all->FirstChildElement("SubTree") : nullptr; model;
         model = model->NextSiblingElement("SubTree")) {
      for (auto port = model->FirstChildElement(); port; port = port->NextSiblingElement()) {
        const std::string kind = port->Name();
        if (kind != "input_port" && kind != "output_port" && kind != "inout_port") {
          continue;
        }
        Port declared{position(file, *port), kind, std::nullopt};
        if (port->Attribute("default")) {
          declared.fallback = attribute(*port, "default");
        }
        const auto id = attribute(*model, "ID");
        const auto name = attribute(*port, "name");
        const auto [first, unique] = models[id].emplace(name, declared);
        if (
          !unique &&
          (first->second.kind != declared.kind || first->second.fallback != declared.fallback)) {
          problems_.push_back(
            declared.position + ": port " + name + " of subtree " + id +
            " is declared differently in " + first->second.position);
        }
      }
    }
  }
  for (const auto & [id, tree] : trees_) {
    if (used_files_.count(tree.file) == 0) {
      continue;
    }
    for (const auto * call : nodesOf(*tree.element)) {
      const auto model = models.find(attribute(*call, "ID"));
      if (nodeName(*call) != "SubTree" || model == models.end() || autoremaps(*call)) {
        continue;
      }
      for (const auto & [name, port] : model->second) {
        if (!port.fallback && !call->Attribute(name.c_str())) {
          problems_.push_back(
            position(tree.file, *call) + ": subtree " + model->first + " is called without " +
            name + ", which " + port.position + " declares");
        }
      }
    }
  }
}

void MissionLoader::registerTrees(BT::BehaviorTreeFactory & factory) const
{
  for (const size_t file : used_files_) {
    try {
      factory.registerBehaviorTreeFromFile(files_[file].path);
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
  BT::BehaviorTreeFactory & factory, const std::function<void(BT::Blackboard &)> & set_values) const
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
  std::vector<Use> reads, assignments, writes;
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
            writes.push_back({scope, node, value});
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

  const auto where = [&](const Use & use) {
    return position(trees_.at(scopes[use.scope]->tree_ID).file, *elements[use.scope][use.node]);
  };
  std::set<std::string> problems;
  for (const auto & read : reads) {
    const auto wanted = entry(read);
    if (!wanted->value.empty() || written.count(wanted) != 0) {
      continue;
    }
    const auto reader =
      scopes[read.scope]->nodes[read.node]->registrationName() + " in " + where(read);
    // Follow the value outwards, to the call that does not pass it on.
    auto missing = read;
    while (missing.scope != 0 && missing.key.front() != '@') {
      const auto & caller = callers.at(scopes[missing.scope]->nodes.front().get());
      const auto & call = *elements[caller.scope][caller.node];
      const auto passed = attribute(call, missing.key.c_str());
      const auto outer = BT::TreeNode::getRemappedKey(missing.key, passed);
      if (outer) {
        missing = {caller.scope, caller.node, std::string(outer.value())};
      } else if (passed.empty() && autoremaps(call) && missing.key.front() != '_') {
        missing = {caller.scope, caller.node, missing.key};
      } else {
        problems.insert(
          where(caller) + ": subtree " + scopes[missing.scope]->tree_ID + " is called without " +
          missing.key + ", which " + reader + " needs");
        break;
      }
    }
    if (missing.scope == 0 || missing.key.front() == '@') {
      problems.insert(
        where(missing) + ": {" + missing.key + "} is never set, but " + reader +
        " needs it: it is not a parameter of the mission, and no node writes it");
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
            key + "}\"");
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
