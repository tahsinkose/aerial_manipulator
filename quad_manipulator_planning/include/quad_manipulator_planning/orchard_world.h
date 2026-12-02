#pragma once

#include <quad_manipulator_planning/geometry.h>

#include <Eigen/Core>
#include <vector>

namespace quad_manipulator_planning {

// A vertical cylinder taller than anywhere the robots fly, such as a tree.
struct Cylinder {
  Eigen::Vector2d center;
  double radius;
};

// The static obstacles for one robot: an axis-aligned box it must stay in and cylinders it must keep away from.
class OrchardWorld {
 public:
  OrchardWorld(const Point &lower, const Point &upper, std::vector<Cylinder> obstacles, double robot_radius);

  // True if a robot centred at the point is inside the box and clear of all obstacles.
  bool is_free(const Point &point) const;

  // True if a robot moving in a straight line between the points stays inside the box and clear of all obstacles.
  bool is_free(const Point &from, const Point &to) const;

  const Point &lower() const { return lower_; }
  const Point &upper() const { return upper_; }
  const std::vector<Cylinder> &obstacles() const { return obstacles_; }
  double robot_radius() const { return robot_radius_; }

 private:
  Point lower_;
  Point upper_;
  std::vector<Cylinder> obstacles_;
  double robot_radius_;
};

}  // namespace quad_manipulator_planning
