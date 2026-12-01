// Copyright (c) 2021, Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License. Reserved.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_util/lifecycle_node.hpp"
#include "rbs_navfn_planner/navfn_planner.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

TEST(NavfnTest, RenamedPluginLoadsFromRbsPackage)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
    "nav2_core", "nav2_core::GlobalPlanner");
  EXPECT_EQ(loader.getClassPackage("rbs_navfn_planner::NavfnPlanner"), "rbs_navfn_planner");
  EXPECT_NE(loader.createSharedInstance("rbs_navfn_planner::NavfnPlanner"), nullptr);
}

TEST(NavfnTest, GridFallbackChoosesLowestFractionalPotential)
{
  rbs_navfn_planner::NavFn navfn(7, 7);
  int start[] = {3, 3};
  int goal[] = {5, 3};
  navfn.setStart(start);
  navfn.setGoal(goal);
  std::fill_n(navfn.potarr, navfn.ns, rbs_navfn_planner::kUnassignedPotential);
  navfn.potarr[3 * navfn.nx + 3] = 160.0f;
  navfn.potarr[2 * navfn.nx + 2] = 100.8f;  // Scanned first, dead end.
  navfn.potarr[3 * navfn.nx + 4] = 100.2f;  // Lower neighbor leads to the goal.
  navfn.potarr[3 * navfn.nx + 5] = 0.0f;

  ASSERT_EQ(navfn.calcPath(10), 3);
  EXPECT_FLOAT_EQ(navfn.getPathX()[1], 4.0f);
  EXPECT_FLOAT_EQ(navfn.getPathY()[1], 3.0f);
}

TEST(NavfnTest, PathExtractionChecksBorderBeforeReadingNeighbors)
{
  rbs_navfn_planner::NavFn navfn(7, 5);
  int edges[][2] = {{0, 2}, {6, 2}, {3, 0}, {3, 4}, {0, 0}, {6, 0}, {0, 4}, {6, 4}};
  for (auto & edge : edges) {
    SCOPED_TRACE(::testing::Message() << "edge=(" << edge[0] << "," << edge[1] << ")");
    const int index = edge[1] * navfn.nx + edge[0];
    std::fill_n(navfn.potarr, navfn.ns, rbs_navfn_planner::kUnassignedPotential);
    // A zero potential across a row boundary must never be reached in one step.
    int distant_goal[] = {edge[0] == 0 ? 6 : 0, edge[0] == 0 ? 1 : 3};
    navfn.setGoal(distant_goal);
    navfn.potarr[distant_goal[1] * navfn.nx + distant_goal[0]] = 0.0f;
    EXPECT_EQ(navfn.calcPath(4, edge), 0);

    // The adjacent interior cell can still reach a legitimate border goal.
    std::fill_n(navfn.potarr, navfn.ns, rbs_navfn_planner::kUnassignedPotential);
    int inside[] = {std::clamp(edge[0], 1, navfn.nx - 2), std::clamp(edge[1], 1, navfn.ny - 2)};
    navfn.setGoal(edge);
    navfn.potarr[index] = 0.0f;
    navfn.potarr[inside[1] * navfn.nx + inside[0]] = rbs_navfn_planner::kNeutralCost;
    ASSERT_EQ(navfn.calcPath(4, inside), 2);
    EXPECT_FLOAT_EQ(navfn.getPathX()[1], edge[0]);
    EXPECT_FLOAT_EQ(navfn.getPathY()[1], edge[1]);
  }
  int outside[] = {navfn.nx, navfn.ny - 2};  // Aliases the next row if flattened unchecked.
  navfn.potarr[(outside[1] + 1) * navfn.nx] = 0.0f;
  EXPECT_EQ(navfn.calcPath(4, outside), 0);
}

TEST(NavfnTest, GradientRequiresFourInMapNeighbors)
{
  rbs_navfn_planner::NavFn navfn(7, 5);
  navfn.setupNavFn();
  navfn.potarr[13] = 0.0f;  // Across the left edge from cell 14.
  for (int n : {-1, 0, 3, 14, 20, 28, 31, 34, navfn.ns}) {
    EXPECT_FLOAT_EQ(navfn.gradCell(n), 0.0f) << "cell " << n;
  }
  const int inside = navfn.nx + 1;
  navfn.potarr[inside] = rbs_navfn_planner::kNeutralCost;
  navfn.potarr[inside - 1] = 0.0f;
  EXPECT_GT(navfn.gradCell(inside), 0.0f);
  EXPECT_LT(navfn.gradx[inside], 0.0f);
}

class OpenMapPlanner : public rbs_navfn_planner::NavfnPlanner
{
public:
  OpenMapPlanner(bool astar, bool final_approach)
  : map_(200, 200, 0.05, -5.0, -5.0, 0)
  {
    costmap_ = &map_;
    planner_ = std::make_unique<rbs_navfn_planner::NavFn>(200, 200);
    clock_ = std::make_shared<rclcpp::Clock>();
    global_frame_ = "map";
    tolerance_ = 0.0;
    allow_unknown_ = false;
    use_astar_ = astar;
    use_final_approach_orientation_ = final_approach;
  }

  ~OpenMapPlanner() override
  {
    if (costmap_ros_) {costmap_ros_->on_cleanup(rclcpp_lifecycle::State());}
  }

  void enableSmoothing()
  {
    costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("smoothing_test_costmap");
    costmap_ros_->on_configure(rclcpp_lifecycle::State());
    std::vector<geometry_msgs::msg::Point> footprint(4);
    footprint[0].x = footprint[3].x = -0.25;
    footprint[1].x = footprint[2].x = 0.25;
    footprint[0].y = footprint[1].y = -0.10;
    footprint[2].y = footprint[3].y = 0.10;
    costmap_ros_->setRobotFootprint(footprint);
    enable_path_smoothing_ = true;
    smoothing_options_.max_smoothing_time_ms = 1000.0;
  }

  unsigned char cellCost(unsigned int x, unsigned int y) const {return map_.getCost(x, y);}
  nav2_costmap_2d::Costmap2D & map() {return map_;}

  void setTolerance(double tolerance) {tolerance_ = tolerance;}

  void finish(const geometry_msgs::msg::Pose & goal, nav_msgs::msg::Path & path)
  {
    smoothApproachToGoal(goal, path);
  }

  void setCost(double x, double y, unsigned char cost)
  {
    unsigned int mx, my;
    ASSERT_TRUE(map_.worldToMap(x, y, mx, my));
    map_.setCost(mx, my, cost);
  }

private:
  nav2_costmap_2d::Costmap2D map_;
};

TEST(NavfnTest, RepeatedPlansUseCurrentCostsAndMapDimensions)
{
  for (bool astar : {false, true}) {
    SCOPED_TRACE(astar ? "A*" : "Dijkstra");
    OpenMapPlanner planner(astar, false);
    auto & map = planner.map();
    const unsigned int wall_x = map.getSizeInCellsX() / 2;
    const unsigned int opening_y = map.getSizeInCellsY() / 2;
    for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
      map.setCost(wall_x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
    geometry_msgs::msg::PoseStamped start, goal;
    start.pose.orientation.w = goal.pose.orientation.w = 1.0;
    start.pose.position.x = -1.0;
    goal.pose.position.x = 1.0;
    const auto plan = [&] {return planner.createPlan(start, goal, [] {return false;});};

    map.setCost(wall_x, opening_y, nav2_costmap_2d::FREE_SPACE);
    ASSERT_FALSE(plan().poses.empty());
    map.setCost(wall_x, opening_y, nav2_costmap_2d::LETHAL_OBSTACLE);
    EXPECT_THROW(plan(), nav2_core::NoValidPathCouldBeFound);
    map.setCost(wall_x, opening_y, nav2_costmap_2d::FREE_SPACE);
    ASSERT_FALSE(plan().poses.empty());

    map.resizeMap(240, 200, map.getResolution(), map.getOriginX(), map.getOriginY());
    goal.pose.position.x = 6.0;  // Beyond the old map's upper x bound of 5 m.
    const auto expanded = plan();
    ASSERT_FALSE(expanded.poses.empty());
    EXPECT_EQ(expanded.poses.back().pose.position, goal.pose.position);
  }
}

TEST(NavfnTest, GoalShortcutPreservesPrefixGoalAndCostBoundary)
{
  nav_msgs::msg::Path original;
  original.header.frame_id = "map";
  for (double x : {-0.15, -0.10, -0.05, 0.0}) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = original.header;
    pose.pose.position.x = x;
    pose.pose.orientation.w = 1.0;
    original.poses.push_back(pose);
  }
  auto goal = original.poses.back();
  goal.pose.position.x = 0.001;
  goal.pose.position.y = 0.015;
  goal.pose.orientation.z = std::sin(0.6);
  goal.pose.orientation.w = std::cos(0.6);
  auto unchanged = original;
  unchanged.poses.push_back(goal);
  for (unsigned char cost : {0, 100, 253, 254, 255}) {
    OpenMapPlanner planner(true, false);
    // Adjacent to the old tail: higher inflation, inscribed, lethal and unknown
    // cells must all prevent this optional, conservatively bounded shortcut.
    planner.setCost(0.02, 0.06, cost);
    auto path = original;
    planner.finish(goal.pose, path);
    EXPECT_EQ(path.poses.back(), goal);
    EXPECT_EQ(path.poses.front(), original.poses.front());
    if (cost != 0) {
      EXPECT_EQ(path, unchanged);
    } else {
      EXPECT_NE(path, unchanged);
      EXPECT_EQ(path.poses[1], original.poses[1]);
      for (size_t i = 2; i + 1 < path.poses.size(); ++i) {
        const auto & a = path.poses[i - 1].pose.position;
        const auto & b = path.poses[i].pose.position;
        const auto & c = path.poses[i + 1].pose.position;
        EXPECT_LE(std::abs(std::remainder(std::atan2(c.y - b.y, c.x - b.x) -
          std::atan2(b.y - a.y, b.x - a.x), 2.0 * M_PI)), M_PI / 4.0);
      }
    }
  }
}

TEST(NavfnTest, TranslationHeadingsFollowPathAndPreserveGoalPolicy)
{
  for (bool astar : {false, true}) {
    for (bool final_approach : {false, true}) {
      OpenMapPlanner planner(astar, final_approach);
      for (double direction : {0.0, 1.5707963267948966, 3.141592653589793, -1.2}) {
        geometry_msgs::msg::PoseStamped start, goal;
        start.header.frame_id = goal.header.frame_id = "map";
        start.pose.orientation.w = 1.0;
        goal.pose.position.x = 2.0 * std::cos(direction);
        goal.pose.position.y = 2.0 * std::sin(direction);
        goal.pose.orientation.z = std::sin(0.6);
        goal.pose.orientation.w = std::cos(0.6);
        const auto path = planner.createPlan(start, goal, [] {return false;});
        ASSERT_GT(path.poses.size(), 2U);
        double last_tangent = 0.0;
        for (std::size_t i = 0; i + 1 < path.poses.size(); ++i) {
          const auto & a = path.poses[i].pose;
          const auto & b = path.poses[i + 1].pose;
          const double dx = b.position.x - a.position.x;
          const double dy = b.position.y - a.position.y;
          if (std::hypot(dx, dy) < 1e-8) {continue;}
          last_tangent = std::atan2(dy, dx);
          const double yaw = 2.0 * std::atan2(a.orientation.z, a.orientation.w);
          ASSERT_LE(std::abs(std::remainder(yaw - last_tangent, 2.0 * M_PI)),
            M_PI / 4.0 + 1e-6);
          if (i + 2 < path.poses.size()) {
            const double end_yaw = 2.0 * std::atan2(b.orientation.z, b.orientation.w);
            ASSERT_LE(std::abs(std::remainder(end_yaw - last_tangent, 2.0 * M_PI)),
              M_PI / 4.0 + 1e-6);
          }
        }
        const auto & end = path.poses.back().pose;
        EXPECT_NEAR(end.position.x, goal.pose.position.x, 1e-9);
        EXPECT_NEAR(end.position.y, goal.pose.position.y, 1e-9);
        const double goal_yaw = 2.0 * std::atan2(end.orientation.z, end.orientation.w);
        EXPECT_NEAR(std::remainder(goal_yaw - (final_approach ? last_tangent : 1.2),
          2.0 * M_PI), 0.0, 1e-6);
      }
    }
  }
}


TEST(NavfnTest, SmoothingPreservesSearchEndpointsToleranceAndGoalPolicy)
{
  for (bool astar : {false, true}) {
    for (bool final_approach : {false, true}) {
      OpenMapPlanner planner(astar, final_approach);
      planner.setTolerance(0.5);
      geometry_msgs::msg::PoseStamped start, goal;
      start.header.frame_id = goal.header.frame_id = "map";
      start.pose.orientation.w = 1.0;
      goal.pose.position.x = 2.03;
      goal.pose.position.y = 0.04;
      goal.pose.orientation.z = std::sin(0.6);
      goal.pose.orientation.w = std::cos(0.6);
      const auto raw = planner.createPlan(start, goal, [] {return false;});
      planner.enableSmoothing();
      const auto smooth = planner.createPlan(start, goal, [] {return false;});
      ASSERT_GT(smooth.poses.size(), 2U);
      EXPECT_EQ(smooth.poses.front().pose.position, raw.poses.front().pose.position);
      EXPECT_EQ(smooth.poses.back().pose.position, raw.poses.back().pose.position);
      const auto & a = smooth.poses[smooth.poses.size() - 2].pose.position;
      const auto & b = smooth.poses.back().pose.position;
      const auto & q = smooth.poses.back().pose.orientation;
      const double expected = final_approach ? std::atan2(b.y - a.y, b.x - a.x) : 1.2;
      EXPECT_NEAR(std::remainder(2 * std::atan2(q.z, q.w) - expected, 2 * M_PI), 0, 1e-6);
      EXPECT_THROW(planner.createPlan(start, goal, [] {return true;}), nav2_core::PlannerCancelled);
    }
  }
}

TEST(NavfnTest, SmoothingRejectsFootprintCollisionOnSinglePosePath)
{
  OpenMapPlanner planner(false, false);
  planner.enableSmoothing();
  planner.setCost(0.2, 0.0, 254);
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.orientation.w = 1.0;
  EXPECT_THROW(planner.createPlan(pose, pose, [] {return false;}),
    nav2_core::NoValidPathCouldBeFound);
}

TEST(NavfnTest, SearchStartCellClearingDoesNotHideFootprintCollision)
{
  OpenMapPlanner planner(false, false);
  planner.enableSmoothing();
  planner.setCost(0.0, 0.0, 254);
  geometry_msgs::msg::PoseStamped start, goal;
  start.pose.orientation.w = goal.pose.orientation.w = 1.0;
  goal.pose.position.x = 1.0;
  for (int request = 0; request < 2; ++request) {
    EXPECT_THROW(planner.createPlan(start, goal, [] {return false;}),
      nav2_core::NoValidPathCouldBeFound);
  }
}

TEST(NavfnTest, OffGridStartChangesOnlyPrivateSearchCosts)
{
  for (bool smoothing : {false, true}) {
    OpenMapPlanner planner(true, false);
    if (smoothing) {planner.enableSmoothing();}
    geometry_msgs::msg::PoseStamped start, goal;
    start.pose.position.x = 0.03;  // physical cell 100, NavFn cell 101
    start.pose.orientation.w = goal.pose.orientation.w = 1.0;
    goal.pose.position.x = 1.0;
    planner.setCost(0.03, 0.0, 37);
    for (unsigned char search_cost : {87, 254}) {
      planner.setCost(0.06, 0.0, search_cost);
      const auto check_map = [&]() {
          EXPECT_EQ(planner.cellCost(100, 100), 37);
          EXPECT_EQ(planner.cellCost(101, 100), search_cost);
        };
      EXPECT_THROW(planner.createPlan(start, goal, [] {return true;}), nav2_core::PlannerCancelled);
      check_map();
      for (int request = 0; request < 2; ++request) {
        if (smoothing && search_cost == 254) {
          EXPECT_THROW(planner.createPlan(start, goal, [] {return false;}),
            nav2_core::NoValidPathCouldBeFound);
        } else {
          const auto path = planner.createPlan(start, goal, [] {return false;});
          ASSERT_FALSE(path.poses.empty());
          EXPECT_EQ(path.poses.back().pose.position, goal.pose.position);
        }
        check_map();
      }
    }
  }
}

TEST(NavfnTest, RoundedUpperAndRightEdgesRespectGoalTolerance)
{
  for (bool astar : {false, true}) {
    for (bool right_edge : {false, true}) {
      OpenMapPlanner planner(astar, false);
      geometry_msgs::msg::PoseStamped inside, edge;
      inside.pose.orientation.w = edge.pose.orientation.w = 1.0;
      (right_edge ? inside.pose.position.x : inside.pose.position.y) = 4.0;
      (right_edge ? edge.pose.position.x : edge.pose.position.y) = 4.99;
      EXPECT_THROW(planner.createPlan(edge, inside, [] {return false;}), nav2_core::StartOutsideMapBounds);
      EXPECT_THROW(planner.createPlan(inside, edge, [] {return false;}), nav2_core::GoalOutsideMapBounds);
      planner.setTolerance(0.20);
      const auto path = planner.createPlan(inside, edge, [] {return false;});
      ASSERT_FALSE(path.poses.empty());
      const auto & end = path.poses.back().pose.position;
      const double distance = std::hypot(end.x - edge.pose.position.x, end.y - edge.pose.position.y);
      EXPECT_GT(distance, 0.0);
      EXPECT_LE(distance, 0.20);
    }
  }
}

TEST(NavfnTest, SmoothingKeepsToleranceAdjustedEndpoint)
{
  for (bool astar : {false, true}) {
    OpenMapPlanner planner(astar, false);
    planner.setTolerance(0.5);
    geometry_msgs::msg::PoseStamped start, goal;
    start.pose.orientation.w = goal.pose.orientation.w = 1.0;
    goal.pose.position.x = 2.0;
    // Navfn cannot search through an inscribed cell; full-footprint validation
    // uses the lethal cells rather than treating inflation as physical obstacles.
    planner.setCost(2.0, 0.0, 253);
    const auto raw = planner.createPlan(start, goal, [] {return false;});
    ASSERT_NE(raw.poses.back().pose.position, goal.pose.position);
    planner.enableSmoothing();
    const auto smooth = planner.createPlan(start, goal, [] {return false;});
    EXPECT_EQ(smooth.poses.back().pose.position, raw.poses.back().pose.position);
  }
}

TEST(NavfnTest, PublishesRawAndReturnsTheSelectedPathForFollowPath)
{
  using Path = nav_msgs::msg::Path;
  using namespace std::chrono_literals;
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("path_topics_test");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("topics_costmap");
  costmap->on_configure(rclcpp_lifecycle::State());
  auto * map = costmap->getCostmap();
  map->resizeMap(100, 100, 0.05, -2.5, -2.5);
  std::fill_n(map->getCharMap(), 100 * 100, 0);
  rbs_navfn_planner::NavfnPlanner planner;
  planner.configure(node, "GridBased", nullptr, costmap);
  planner.activate();
  // The optional refinement alone must still return and publish only the raw plan.
  ASSERT_FALSE(node->get_parameter("GridBased.enable_stage3").as_bool());
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("GridBased.enable_stage3", true)).successful);
  auto raw = node->create_subscription<Path>("raw_plan", 10, [](Path::ConstSharedPtr) {});
  auto smoothed = node->create_subscription<Path>("smoothed_plan", 10, [](Path::ConstSharedPtr) {});
  auto stage_2 = node->create_subscription<Path>("stage_2_plan", 10, [](Path::ConstSharedPtr) {});
  auto wait_until = [](auto ready) {
      const auto deadline = std::chrono::steady_clock::now() + 3s;
      while (!ready()) {
        if (std::chrono::steady_clock::now() >= deadline) {return false;}
        std::this_thread::sleep_for(5ms);
      }
      return true;
    };
  ASSERT_TRUE(wait_until([&] {
        return raw->get_publisher_count() && smoothed->get_publisher_count() &&
               stage_2->get_publisher_count();
    }));
  geometry_msgs::msg::PoseStamped start, goal;
  start.pose.orientation.w = goal.pose.orientation.w = 1.0;
  goal.pose.position.x = 1.0;
  rclcpp::MessageInfo info;
  Path raw_msg, smooth_msg, stage_2_msg;
  for (bool enabled : {false, true, false}) {
    ASSERT_TRUE(node->set_parameters_atomically({
        rclcpp::Parameter("GridBased.use_astar", enabled),
        rclcpp::Parameter("GridBased.enable_path_smoothing", enabled),
        rclcpp::Parameter("GridBased.max_smoothing_time_ms", 1000.0)}).successful);
    const auto selected = planner.createPlan(start, goal, [] {return false;});
    ASSERT_TRUE(wait_until([&] {return raw->take(raw_msg, info);}));
    if (enabled) {
      ASSERT_TRUE(wait_until([&] {return smoothed->take(smooth_msg, info);}));
      ASSERT_TRUE(wait_until([&] {return stage_2->take(stage_2_msg, info);}));
      EXPECT_EQ(selected, smooth_msg);
      EXPECT_EQ(selected, stage_2_msg);
      EXPECT_NE(raw_msg.poses.size(), smooth_msg.poses.size());
    } else {
      EXPECT_EQ(selected, raw_msg);
      EXPECT_FALSE(smoothed->take(smooth_msg, info));
      EXPECT_FALSE(stage_2->take(stage_2_msg, info));
    }
  }
  // Smoothing is off. The cancelled single-pose request must not publish a raw plan.
  EXPECT_THROW(planner.createPlan(start, start, [] {return true;}), nav2_core::PlannerCancelled);
  const auto next_plan = planner.createPlan(start, goal, [] {return false;});
  ASSERT_TRUE(wait_until([&] {return raw->take(raw_msg, info);}));
  EXPECT_EQ(raw_msg, next_plan);
  planner.deactivate();
  planner.cleanup();
  costmap->on_cleanup(rclcpp_lifecycle::State());
}

TEST(NavfnTest, Stage3SwitchSelectsRefinedGeometryAcrossActivation)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("stage3_switch_test");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("stage3_switch_costmap");
  costmap->on_configure(rclcpp_lifecycle::State());
  auto * map = costmap->getCostmap();
  map->resizeMap(200, 200, 0.04, -4.0, -4.0);
  // A circular inflation field produces a repeatable multi-bend detour.
  for (unsigned y = 0; y < 200; ++y) {
    for (unsigned x = 0; x < 200; ++x) {
      double wx, wy;
      map->mapToWorld(x, y, wx, wy);
      const double r = std::hypot(wx, wy);
      map->setCost(x, y, r < 0.75 ? 254 :
        static_cast<unsigned char>(252.0 * std::exp(-4.0 * (r - 0.75))));
    }
  }
  node->declare_parameter("GridBased.enable_path_smoothing", true);
  node->declare_parameter("GridBased.enable_stage3", true);
  node->declare_parameter("GridBased.use_astar", true);
  node->declare_parameter("GridBased.use_rdp", true);
  node->declare_parameter("GridBased.max_smoothing_time_ms", 1000.0);
  geometry_msgs::msg::PoseStamped start, goal;
  start.pose.orientation.w = goal.pose.orientation.w = 1.0;
  start.pose.position.x = -3.2;
  goal.pose.position.x = 3.2;
  goal.pose.position.y = 1.0;
  rbs_navfn_planner::NavfnPlanner planner;
  planner.configure(node, "GridBased", nullptr, costmap);
  planner.activate();
  const auto positions = [&]() {
      std::vector<geometry_msgs::msg::Point> points;
      for (const auto & p : planner.createPlan(start, goal, [] {return false;}).poses) {
        points.push_back(p.pose.position);
      }
      return points;
    };
  const auto refined = positions();
  planner.deactivate();
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("GridBased.enable_stage3", false)).successful);
  planner.activate();
  const auto baseline = positions();
  EXPECT_NE(baseline, refined);
  ASSERT_FALSE(node->set_parameters_atomically({
      rclcpp::Parameter("GridBased.enable_stage3", true),
      rclcpp::Parameter("GridBased.output_spacing", -1.0)}).successful);
  EXPECT_EQ(baseline, positions());
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("GridBased.enable_stage3", true)).successful);
  EXPECT_EQ(refined, positions());
  planner.deactivate();
  ASSERT_TRUE(node->set_parameters_atomically({
      rclcpp::Parameter("GridBased.enable_path_smoothing", false),
      rclcpp::Parameter("GridBased.enable_stage3", true)}).successful);
  planner.activate();
  const auto raw = positions();
  EXPECT_NE(raw, refined);
  EXPECT_NE(raw, baseline);
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("GridBased.enable_stage3", false)).successful);
  EXPECT_EQ(raw, positions());
  planner.deactivate();
  planner.cleanup();
  costmap->on_cleanup(rclcpp_lifecycle::State());
}

TEST(NavfnTest, GoalToleranceMustBeFiniteAndNonnegative)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("goal_tolerance_test");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("tolerance_costmap");
  costmap->on_configure(rclcpp_lifecycle::State());
  node->declare_parameter("test.tolerance", 0.0);
  rbs_navfn_planner::NavfnPlanner planner;
  const double infinity = std::numeric_limits<double>::infinity();
  const double invalid[] = {-0.1, infinity, -infinity, std::numeric_limits<double>::quiet_NaN()};
  for (double value : invalid) {
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("test.tolerance", value)).successful);
    EXPECT_THROW(planner.configure(node, "test", nullptr, costmap), nav2_core::PlannerException);
  }
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("test.tolerance", 0.0)).successful);
  planner.configure(node, "test", nullptr, costmap);
  planner.activate();
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("test.tolerance", 0.2)).successful);
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("test.tolerance", 0.0)).successful);
  for (double value : invalid) {
    const auto result = node->set_parameters_atomically({
      rclcpp::Parameter("test.enable_path_smoothing", true),
      rclcpp::Parameter("test.tolerance", value)});
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(node->get_parameter("test.enable_path_smoothing").as_bool());
    EXPECT_DOUBLE_EQ(node->get_parameter("test.tolerance").as_double(), 0.0);
  }
  // A rejected batch must also leave the planner using exact-goal semantics.
  auto * map = costmap->getCostmap();
  map->resizeMap(10, 10, 0.1, 0, 0);
  map->setCost(5, 5, nav2_costmap_2d::LETHAL_OBSTACLE);
  geometry_msgs::msg::PoseStamped pose;
  map->mapToWorld(5, 5, pose.pose.position.x, pose.pose.position.y);
  EXPECT_THROW(planner.createPlan(pose, pose, [] {return false;}), nav2_core::GoalOccupied);
  planner.deactivate();
  planner.cleanup();
  costmap->on_cleanup(rclcpp_lifecycle::State());
}

TEST(NavfnTest, testDynamicParameter)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("Navfntest");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap");
  costmap->on_configure(rclcpp_lifecycle::State());
  auto planner =
    std::make_unique<rbs_navfn_planner::NavfnPlanner>();
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  planner->configure(node, "test", tf, costmap);
  planner->activate();

  auto rec_param = std::make_shared<rclcpp::AsyncParametersClient>(
    node->get_node_base_interface(), node->get_node_topics_interface(),
    node->get_node_graph_interface(),
    node->get_node_services_interface());

  auto results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("test.tolerance", 1.0),
      rclcpp::Parameter("test.use_astar", true),
      rclcpp::Parameter("test.allow_unknown", true),
      rclcpp::Parameter("test.use_final_approach_orientation", true),
      rclcpp::Parameter("test.enable_path_smoothing", true),
      rclcpp::Parameter("test.output_spacing", 0.05)});

  rclcpp::spin_until_future_complete(
    node->get_node_base_interface(),
    results);

  ASSERT_TRUE(results.get().successful);
  const auto rejected = node->set_parameters_atomically({
    rclcpp::Parameter("test.output_spacing", 0.0),
    rclcpp::Parameter("test.enable_path_smoothing", false)});
  EXPECT_FALSE(rejected.successful);
  EXPECT_TRUE(node->get_parameter("test.enable_path_smoothing").as_bool());
  EXPECT_DOUBLE_EQ(node->get_parameter("test.output_spacing").as_double(), 0.05);
  EXPECT_EQ(node->get_parameter("test.tolerance").as_double(), 1.0);
  EXPECT_EQ(node->get_parameter("test.use_astar").as_bool(), true);
  EXPECT_EQ(node->get_parameter("test.allow_unknown").as_bool(), true);
  EXPECT_EQ(node->get_parameter("test.use_final_approach_orientation").as_bool(), true);
  planner->deactivate();
  planner->cleanup();
  costmap->on_cleanup(rclcpp_lifecycle::State());
}
