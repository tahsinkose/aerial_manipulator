#include <quad_manipulator_planning/tour.h>

#include <cmath>
#include <stdexcept>

namespace quad_manipulator_planning {

namespace {

double direction(const Eigen::Vector2d &from, const Eigen::Vector2d &to) {
  const Eigen::Vector2d d = to - from;
  return std::atan2(d.y(), d.x());
}

Point on_orbit(const Eigen::Vector2d &tree, double angle, const TourParams &params) {
  return Point(tree.x() + params.orbit_radius * std::cos(angle), tree.y() + params.orbit_radius * std::sin(angle),
               params.orbit_height);
}

}  // namespace

double ccw_angle(double from, double to) {
  double angle = std::fmod(to - from, 2 * M_PI);
  if (angle < 0) {
    angle += 2 * M_PI;
  }
  return angle;
}

double tour_sweep(double entry_angle, double exit_angle) { return 2 * M_PI + ccw_angle(entry_angle, exit_angle); }

Point portal(const Eigen::Vector2d &tree, const Eigen::Vector2d &toward, const TourParams &params) {
  const Eigen::Vector2d d = (toward - tree).normalized() * params.portal_distance;
  return Point(tree.x() + d.x(), tree.y() + d.y(), params.portal_height);
}

Polyline orbit_points(const Eigen::Vector2d &tree, double entry_angle, double sweep, const TourParams &params) {
  const int count = std::max(1, static_cast<int>(std::ceil(sweep / params.orbit_step)));
  Polyline points;
  for (int k = 0; k <= count; ++k) {
    points.push_back(on_orbit(tree, entry_angle + sweep * k / count, params));
  }
  return points;
}

std::vector<TreeVisit> tour_visits(const Point &start, const std::vector<Eigen::Vector2d> &trees) {
  const Eigen::Vector2d home = start.head<2>();
  std::vector<TreeVisit> visits;
  for (size_t k = 0; k < trees.size(); ++k) {
    const Eigen::Vector2d from = k == 0 ? home : trees[k - 1];
    const Eigen::Vector2d to = k + 1 < trees.size() ? trees[k + 1] : home;
    const double entry = direction(trees[k], from);
    visits.push_back({trees[k], entry, tour_sweep(entry, direction(trees[k], to))});
  }
  return visits;
}

std::vector<RobotTask> tour_tasks(const Point &start, const std::vector<Eigen::Vector2d> &trees,
                                  const TourParams &params) {
  if (trees.empty()) {
    throw std::invalid_argument("A tour needs at least one tree");
  }
  const Eigen::Vector2d home = start.head<2>();
  const Point ground(start.x(), start.y(), params.ground_z);
  const std::vector<TreeVisit> visits = tour_visits(start, trees);
  std::vector<RobotTask> tasks;
  for (size_t k = 0; k <= trees.size(); ++k) {
    RobotTask task;
    if (k == 0) {
      task.start = start;
      task.before_start = {ground, start};
    } else {
      // Out from the previous orbit, which ends facing where the robot goes now.
      const Eigen::Vector2d &previous = trees[k - 1];
      const Eigen::Vector2d next = k < trees.size() ? trees[k] : home;
      task.start = portal(previous, next, params);
      task.before_start = {on_orbit(previous, direction(previous, next), params), task.start};
    }
    if (k == trees.size()) {
      task.goal = start;
      task.after_goal = {start, ground};
    } else {
      const TreeVisit &visit = visits[k];
      const Eigen::Vector2d from = k == 0 ? home : trees[k - 1];
      const Eigen::Vector2d to = k + 1 < trees.size() ? trees[k + 1] : home;
      task.goal = portal(visit.tree, from, params);
      task.after_goal = {task.goal};
      for (const Point &point : orbit_points(visit.tree, visit.entry_angle, visit.sweep, params)) {
        task.after_goal.push_back(point);
      }
      task.after_goal.push_back(portal(visit.tree, to, params));
    }
    tasks.push_back(task);
  }
  return tasks;
}

}  // namespace quad_manipulator_planning
