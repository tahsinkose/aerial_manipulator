#include <quad_manipulator_planning/geometry.h>

#include <algorithm>
#include <limits>

namespace quad_manipulator_planning {

double segment_distance(const Point &p0, const Point &p1, const Point &q0, const Point &q1) {
  // Closest points of two segments, from Ericson, Real-Time Collision Detection, 5.1.9.
  constexpr double kEpsilon = 1e-12;
  const Point d1 = p1 - p0;
  const Point d2 = q1 - q0;
  const Point r = p0 - q0;
  const double a = d1.squaredNorm();
  const double e = d2.squaredNorm();
  const double f = d2.dot(r);
  double s = 0.0;
  double t = 0.0;
  if (a <= kEpsilon && e <= kEpsilon) {
    return r.norm();
  }
  if (a <= kEpsilon) {
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1.dot(r);
    if (e <= kEpsilon) {
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = d1.dot(d2);
      const double denom = a * e - b * b;
      s = denom > kEpsilon ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
      t = (b * s + f) / e;
      if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }
  return ((p0 + d1 * s) - (q0 + d2 * t)).norm();
}

double segment_polyline_distance(const Point &p0, const Point &p1, const Polyline &polyline) {
  double distance = std::numeric_limits<double>::infinity();
  if (polyline.size() == 1) {
    return segment_distance(p0, p1, polyline[0], polyline[0]);
  }
  for (size_t k = 1; k < polyline.size(); ++k) {
    distance = std::min(distance, segment_distance(p0, p1, polyline[k - 1], polyline[k]));
  }
  return distance;
}

double polyline_distance(const Polyline &a, const Polyline &b) {
  double distance = std::numeric_limits<double>::infinity();
  if (a.size() == 1) {
    return segment_polyline_distance(a[0], a[0], b);
  }
  for (size_t k = 1; k < a.size(); ++k) {
    distance = std::min(distance, segment_polyline_distance(a[k - 1], a[k], b));
  }
  return distance;
}

double polyline_length(const Polyline &polyline) {
  double length = 0.0;
  for (size_t k = 1; k < polyline.size(); ++k) {
    length += (polyline[k] - polyline[k - 1]).norm();
  }
  return length;
}

void append(Polyline &polyline, const Polyline &tail) {
  for (const Point &point : tail) {
    if (polyline.empty() || !polyline.back().isApprox(point, 1e-9)) {
      polyline.push_back(point);
    }
  }
}

}  // namespace quad_manipulator_planning
