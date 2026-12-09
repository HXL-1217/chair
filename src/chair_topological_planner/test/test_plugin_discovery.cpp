#include <gtest/gtest.h>

#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_loader.hpp"

TEST(ModeAwarePlannerPlugin, IsDiscoverableThroughNav2GlobalPlannerInterface)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  const std::string plugin_name =
    "chair_topological_planner/ModeAwareTopologicalPlanner";
  ASSERT_TRUE(loader.isClassAvailable(plugin_name));
  const auto planner = loader.createSharedInstance(plugin_name);
  ASSERT_NE(planner, nullptr);
}
