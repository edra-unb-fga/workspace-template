#pragma once

#include <cmath>
#include <string>

#include <behaviortree_cpp/control_node.h>

namespace mission_executor
{

// The loader and the running tree read the same settings. Check again at the first tick in
// case a script changed one of them.
struct SearchSettings
{
  double min_x, max_x, min_y, max_y, spacing;
  bool along_x;
  double stop_after;

  static SearchSettings read(const BT::TreeNode & node)
  {
    const auto number = [&](const char * port) {
      const auto value = node.getInput<double>(port);
      if (!value || !std::isfinite(*value)) {
        throw BT::RuntimeError("SearchArea needs a number for ", port);
      }
      return *value;
    };
    const auto x0 = number("min_x"), x1 = number("max_x");
    const auto y0 = number("min_y"), y1 = number("max_y");
    const auto spacing = number("spacing"), n = number("target_count");
    const auto along = node.getInput<std::string>("along");
    const auto early = node.getInput<bool>("stop_early");
    if (!(x1 > x0)) {
      throw BT::RuntimeError("SearchArea needs max_x greater than min_x");
    }
    if (!(y1 > y0)) {
      throw BT::RuntimeError("SearchArea needs max_y greater than min_y");
    }
    if (spacing <= 0) {
      throw BT::RuntimeError("SearchArea needs positive spacing");
    }
    if (n < 1 || std::floor(n) != n) {
      throw BT::RuntimeError("SearchArea needs a positive integer target_count");
    }
    if (!along || (*along != "longer" && *along != "x" && *along != "y")) {
      throw BT::RuntimeError("SearchArea needs longer, x or y for along");
    }
    if (!early) {
      throw BT::RuntimeError("SearchArea needs true or false for stop_early");
    }
    const bool along_x = *along == "x" || (*along == "longer" && x1 - x0 >= y1 - y0);
    return {x0, x1, y0, y1, spacing, along_x, *early ? n : 0};
  }
};

}  // namespace mission_executor
