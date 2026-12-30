#pragma once

// Finds, loads and checks the trees and nodes of the packages that a mission declares.

#include <cstddef>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <tinyxml2.h>

namespace mission_executor
{

/// Why a mission must not fly: one line per mistake, each naming its file.
class MissionError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/// From the selected vehicle, in the order supplied by vehicle.mission_parameters.
struct TakeoffLimits
{
  double min_takeoff_height, min_height, max_height, relative_margin;
};

/// BehaviorTree.ROS2 can load whole directories itself, but it logs a file or plugin that fails
/// and goes on without it, and of two trees with one ID the last one read replaces the other.
/// This class stops instead.
class MissionLoader
{
public:
  /// Loads the plugins of the packages into the factory, and reads their trees. The first package
  /// owns the mission. The nodes of mission_executor are always there. Throws MissionError.
  MissionLoader(
    std::vector<std::string> packages, const std::string & mission,
    BT::BehaviorTreeFactory & factory, const BT::RosNodeParams & params);

  /// Registers the files that the mission uses, and no others, as they were when they were checked.
  void registerTrees(BT::BehaviorTreeFactory & factory) const;

  /// Creates the mission's tree without ticking it and checks that everything it reads is set by
  /// someone. `set_values` writes the mission's parameters. Throws MissionError.
  void check(
    BT::BehaviorTreeFactory & factory, const std::function<void(BT::Blackboard &)> & set_values,
    std::optional<TakeoffLimits> takeoff = std::nullopt) const;

private:
  struct File
  {
    std::filesystem::path path;
    std::string label;  // package/trees/name.xml
    std::string text;
    std::unique_ptr<tinyxml2::XMLDocument> xml;
    std::vector<size_t> includes;
    std::vector<std::string> include_problems;
  };
  struct Definition
  {
    size_t file;
    const tinyxml2::XMLElement * element;
  };

  void loadPlugins(BT::BehaviorTreeFactory & factory, const BT::RosNodeParams & params);
  void readTrees(const std::string & package);
  size_t readFile(const std::filesystem::path & path, const std::string & label);
  void readInclude(size_t file, const tinyxml2::XMLElement & include);
  void checkUsedFiles(const BT::BehaviorTreeFactory & factory, const BT::RosNodeParams & params);
  std::string culprit(BT::BehaviorTreeFactory & factory, const std::string & error) const;

  std::string position(size_t file, const tinyxml2::XMLElement & element) const;
  std::string position(const Definition & tree) const { return position(tree.file, *tree.element); }
  bool isDeclared(const std::string & package) const;
  void throwIfProblems() const;

  const std::map<std::string, std::string> installed_;  // package to prefix
  std::vector<std::string> packages_;
  const std::string mission_;
  std::vector<File> files_;
  std::map<std::filesystem::path, size_t> file_index_;
  std::map<std::string, Definition> trees_;
  std::map<std::string, std::string> node_owner_;  // node to plugin
  std::set<size_t> used_files_;
  std::vector<std::string> problems_;
};

}  // namespace mission_executor
