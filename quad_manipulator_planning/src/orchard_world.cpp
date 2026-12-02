#include <quad_manipulator_planning/orchard_world.h>

#include <algorithm>
#include <utility>

namespace quad_manipulator_planning {

namespace {

// Smallest distance between a point and a segment in the plane.
double planar_distance(const Eigen::Vector2d &point, const Eigen::Vector2d &from, const Eigen::Vector2d &to) {
  const Eigen::Vector2d d = to - from;
  const double length2 = d.squaredNorm();
  const double s = length2 > 1e-12 ? std::clamp((point - from).dot(d) / length2, 0.0, 1.0) : 0.0;
  return (from + s * d - point).norm();
}

}  // namespace

OrchardWorld::OrchardWorld(const Point &lower, const Point &upper, std::vector<Cylinder> obstacles,
                           double robot_radius)
    : lower_(lower), upper_(upper), obstacles_(std::move(obstacles)), robot_radius_(robot_radius) {}

bool OrchardWorld::is_free(const Point &point) const { return is_free(point, point); }

bool OrchardWorld::is_free(const Point &from, const Point &to) const {
  // The box is convex, so a segment is inside if its ends are.
  for (const Point &end : {from, to}) {
    if ((end.array() < lower_.array()).any() || (end.array() > upper_.array()).any()) {
      return false;
    }
  }
  for (const Cylinder &obstacle : obstacles_) {
    if (planar_distance(obstacle.center, from.head<2>(), to.head<2>()) < obstacle.radius + robot_radius_) {
      return false;
    }
  }
  return true;
}

}  // namespace quad_manipulator_planning
