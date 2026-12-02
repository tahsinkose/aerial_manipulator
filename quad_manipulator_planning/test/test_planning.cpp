#include <quad_manipulator_planning/birrt_star.h>
#include <quad_manipulator_planning/geometry.h>
#include <quad_manipulator_planning/orchard_world.h>
#include <quad_manipulator_planning/sbirrt_star.h>

#include <gtest/gtest.h>

namespace qp = quad_manipulator_planning;
using qp::Point;

TEST(Geometry, SegmentDistance) {
  // Crossing segments.
  EXPECT_NEAR(qp::segment_distance(Point(-1, 0, 0), Point(1, 0, 0), Point(0, -1, 0), Point(0, 1, 0)), 0.0, 1e-12);
  // Skew segments one above the other.
  EXPECT_NEAR(qp::segment_distance(Point(-1, 0, 0), Point(1, 0, 0), Point(0, -1, 2), Point(0, 1, 2)), 2.0, 1e-12);
  // Parallel segments.
  EXPECT_NEAR(qp::segment_distance(Point(0, 0, 0), Point(1, 0, 0), Point(0, 3, 0), Point(1, 3, 0)), 3.0, 1e-12);
  // Closest at the ends.
  EXPECT_NEAR(qp::segment_distance(Point(0, 0, 0), Point(1, 0, 0), Point(4, 4, 0), Point(5, 4, 0)), 5.0, 1e-12);
  // A point and a segment.
  EXPECT_NEAR(qp::segment_distance(Point(0, 2, 0), Point(0, 2, 0), Point(-1, 0, 0), Point(1, 0, 0)), 2.0, 1e-12);
  EXPECT_NEAR(qp::polyline_distance({Point(0, 0, 0)}, {Point(3, 4, 0)}), 5.0, 1e-12);
}

TEST(OrchardWorld, Obstacles) {
  const qp::OrchardWorld world(Point(-5, -5, 0), Point(5, 5, 2), {{Eigen::Vector2d(0, 0), 0.5}}, 0.5);
  EXPECT_TRUE(world.is_free(Point(1.1, 0, 1)));
  EXPECT_FALSE(world.is_free(Point(0.9, 0, 1)));
  EXPECT_FALSE(world.is_free(Point(-2, 0.5, 1), Point(2, 0.5, 1)));
  EXPECT_TRUE(world.is_free(Point(-2, 1.2, 1), Point(2, 1.2, 1)));
  EXPECT_FALSE(world.is_free(Point(0, 3, 1), Point(0, 6, 1)));
}

TEST(BiRRTStar, PlansAroundAWall) {
  // A row of trees with one gap, between the start and the goal.
  std::vector<qp::Cylinder> trees;
  for (double y = -6; y <= 6; y += 1.0) {
    if (std::abs(y - 4) > 0.1) {
      trees.push_back({Eigen::Vector2d(0, y), 0.3});
    }
  }
  const qp::OrchardWorld world(Point(-5, -6, 0.5), Point(5, 6, 1.5), trees, 0.3);
  const qp::BiRRTStar planner(
      {}, [&world](const auto &a, const auto &b) { return world.is_free(Point(a), Point(b)); },
      [&world](std::mt19937 &rng) {
        Eigen::VectorXd state(3);
        for (int axis = 0; axis < 3; ++axis) {
          state[axis] = std::uniform_real_distribution<double>(world.lower()[axis], world.upper()[axis])(rng);
        }
        return state;
      });
  std::mt19937 rng(3);
  const Eigen::VectorXd start = Point(-3, 0, 1);
  const Eigen::VectorXd goal = Point(3, 0, 1);
  const auto path = planner.plan(start, goal, rng);
  ASSERT_GE(path.size(), 3u);
  EXPECT_TRUE(path.front().isApprox(start));
  EXPECT_TRUE(path.back().isApprox(goal));
  double length = 0.0;
  for (size_t k = 1; k < path.size(); ++k) {
    EXPECT_TRUE(world.is_free(Point(path[k - 1]), Point(path[k])));
    length += (path[k] - path[k - 1]).norm();
  }
  // Through the gap at y = 4 is about 10 m. A detour around the row would be over 13 m.
  EXPECT_LT(length, 11.5);
}

namespace {

// Two robots in a flat space that swap sides, so their own paths cross.
std::vector<qp::RobotTask> crossing_tasks() {
  std::vector<qp::RobotTask> tasks(2);
  tasks[0].start = Point(0, -2, 1);
  tasks[0].goal = Point(6, 2, 1);
  tasks[1].start = Point(0, 2, 1);
  tasks[1].goal = Point(6, -2, 1);
  for (auto &task : tasks) {
    task.before_start = {Point(task.start.x(), task.start.y(), 0), task.start};
    task.after_goal = {task.goal};
  }
  return tasks;
}

qp::SBiRRTStar::Params test_params() {
  qp::SBiRRTStar::Params params;
  params.separation = 1.0;
  return params;
}

}  // namespace

TEST(SBiRRTStar, ResolvesCrossingPaths) {
  // Flat, so the robots can't pass over each other.
  const qp::OrchardWorld world(Point(-3, -5, 1), Point(9, 5, 1), {}, 0.3);
  const auto tasks = crossing_tasks();
  const auto result = qp::SBiRRTStar(test_params(), world).plan(tasks, 7);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(result.initial_conflicts.size(), 1u);
  EXPECT_EQ(result.largest_collision_set, 2);
  for (size_t i = 0; i < 2; ++i) {
    EXPECT_TRUE(result.paths[i].front().isApprox(tasks[i].start));
    EXPECT_TRUE(result.paths[i].back().isApprox(tasks[i].goal));
    for (size_t k = 1; k < result.paths[i].size(); ++k) {
      EXPECT_TRUE(world.is_free(result.paths[i][k - 1], result.paths[i][k]));
    }
  }
  EXPECT_GE(qp::polyline_distance(qp::SBiRRTStar::occupied(tasks[0], result.paths[0]),
                                  qp::SBiRRTStar::occupied(tasks[1], result.paths[1])),
            1.0);
}

TEST(SBiRRTStar, KeepsPathsThatDontCollide) {
  const qp::OrchardWorld world(Point(-3, -5, 1), Point(9, 5, 1), {}, 0.3);
  auto tasks = crossing_tasks();
  std::swap(tasks[0].goal, tasks[1].goal);
  std::swap(tasks[0].after_goal, tasks[1].after_goal);
  const auto result = qp::SBiRRTStar(test_params(), world).plan(tasks, 7);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_TRUE(result.initial_conflicts.empty());
  EXPECT_EQ(result.iterations, 1);
  EXPECT_EQ(result.largest_collision_set, 0);
  for (size_t i = 0; i < 2; ++i) {
    EXPECT_EQ(result.paths[i], result.individual_paths[i]);
  }
}

TEST(SBiRRTStar, RejectsOverlappingStarts) {
  const qp::OrchardWorld world(Point(-3, -5, 1), Point(9, 5, 1), {}, 0.3);
  auto tasks = crossing_tasks();
  tasks[1].start = tasks[0].start + Point(0.5, 0, 0);
  tasks[1].before_start = {Point(tasks[1].start.x(), tasks[1].start.y(), 0), tasks[1].start};
  EXPECT_FALSE(qp::SBiRRTStar(test_params(), world).plan(tasks, 7).success);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
