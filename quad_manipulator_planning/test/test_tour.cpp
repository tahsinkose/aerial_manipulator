#include <quad_manipulator_planning/tour.h>

#include <gtest/gtest.h>

#include <cmath>

namespace qp = quad_manipulator_planning;
using qp::Point;

TEST(Tour, Angles) {
  EXPECT_NEAR(qp::ccw_angle(0.0, M_PI_2), M_PI_2, 1e-12);
  EXPECT_NEAR(qp::ccw_angle(M_PI_2, 0.0), 3 * M_PI_2, 1e-12);
  EXPECT_NEAR(qp::ccw_angle(-M_PI + 0.1, M_PI - 0.1), 2 * M_PI - 0.2, 1e-12);
  EXPECT_NEAR(qp::ccw_angle(1.0, 1.0), 0.0, 1e-12);
  // A full orbit, then on to the exit.
  EXPECT_NEAR(qp::tour_sweep(0.0, M_PI), 3 * M_PI, 1e-12);
  EXPECT_NEAR(qp::tour_sweep(M_PI, M_PI), 2 * M_PI, 1e-12);
}

TEST(Tour, Tasks) {
  qp::TourParams params;
  const Point start(9, -4, 1.55);
  const std::vector<Eigen::Vector2d> trees = {{11, -2}, {7, 2}};
  const auto tasks = qp::tour_tasks(start, trees, params);
  ASSERT_EQ(tasks.size(), 3u);

  // Takeoff, then to the side of the first tree facing the start.
  EXPECT_TRUE(tasks[0].start.isApprox(start));
  EXPECT_TRUE(tasks[0].before_start.front().isApprox(Point(9, -4, params.ground_z)));
  EXPECT_NEAR((tasks[0].goal.head<2>() - trees[0]).norm(), params.portal_distance, 1e-9);
  EXPECT_NEAR(tasks[0].goal.z(), params.portal_height, 1e-12);
  EXPECT_NEAR((tasks[0].goal.head<2>() - trees[0]).normalized().dot((start.head<2>() - trees[0]).normalized()), 1.0,
              1e-9);

  for (size_t k = 0; k < trees.size(); ++k) {
    const auto &after = tasks[k].after_goal;
    EXPECT_TRUE(after.front().isApprox(tasks[k].goal));
    // The orbit, at its radius and height, sweeping a full circle and more.
    double swept = 0.0;
    for (size_t p = 1; p + 1 < after.size(); ++p) {
      EXPECT_NEAR((after[p].head<2>() - trees[k]).norm(), params.orbit_radius, 1e-9);
      EXPECT_NEAR(after[p].z(), params.orbit_height, 1e-12);
      if (p > 1) {
        const Eigen::Vector2d a = after[p - 1].head<2>() - trees[k];
        const Eigen::Vector2d b = after[p].head<2>() - trees[k];
        const double step = std::atan2(a.x() * b.y() - a.y() * b.x(), a.dot(b));
        EXPECT_GT(step, 0.0) << "counterclockwise";
        swept += step;
      }
    }
    EXPECT_GE(swept, 2 * M_PI);
    // Leaves from the portal that the next task starts at.
    EXPECT_TRUE(after.back().isApprox(tasks[k + 1].start));
    EXPECT_TRUE(tasks[k + 1].before_start.back().isApprox(tasks[k + 1].start));
    EXPECT_NEAR((tasks[k + 1].before_start.front().head<2>() - trees[k]).norm(), params.orbit_radius, 1e-9);
  }
  // From the second tree toward the first, and back to the start to land.
  EXPECT_NEAR((tasks[1].goal.head<2>() - trees[1]).normalized().dot((trees[0] - trees[1]).normalized()), 1.0, 1e-9);
  EXPECT_TRUE(tasks[2].goal.isApprox(start));
  EXPECT_TRUE(tasks[2].after_goal.back().isApprox(Point(9, -4, params.ground_z)));
}

TEST(Tour, NeedsATree) { EXPECT_THROW(qp::tour_tasks(Point(0, 0, 1), {}, qp::TourParams()), std::invalid_argument); }

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
