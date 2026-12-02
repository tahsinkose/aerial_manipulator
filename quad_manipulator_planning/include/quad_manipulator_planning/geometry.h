#pragma once

#include <Eigen/Core>
#include <vector>

namespace quad_manipulator_planning {

using Point = Eigen::Vector3d;
// Points connected by straight segments. A single point is a valid polyline.
using Polyline = std::vector<Point>;

// Smallest distance between the segments [p0, p1] and [q0, q1]. Either may have zero length.
double segment_distance(const Point &p0, const Point &p1, const Point &q0, const Point &q1);

// Smallest distance between the segment [p0, p1] and the polyline.
double segment_polyline_distance(const Point &p0, const Point &p1, const Polyline &polyline);

// Smallest distance between two polylines.
double polyline_distance(const Polyline &a, const Polyline &b);

double polyline_length(const Polyline &polyline);

// Appends the points of tail to polyline, skipping a first point that repeats the last one.
void append(Polyline &polyline, const Polyline &tail);

}  // namespace quad_manipulator_planning
