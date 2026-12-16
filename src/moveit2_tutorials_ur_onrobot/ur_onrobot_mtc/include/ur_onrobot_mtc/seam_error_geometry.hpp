#pragma once
// Pure geometry: distances in metres to the intended seam, never to its
// tessellated rendering. No ROS/Eigen dependency, so these formulas can be tested.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>
#include <stdexcept>

namespace ur_onrobot_mtc::seam_error
{
using Point = std::array<double, 3>;
inline Point add(Point a, Point b) { return {a[0]+b[0], a[1]+b[1], a[2]+b[2]}; }
inline Point sub(Point a, Point b) { return {a[0]-b[0], a[1]-b[1], a[2]-b[2]}; }
inline Point mul(Point a, double k) { return {a[0]*k, a[1]*k, a[2]*k}; }
inline double dot(Point a, Point b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
inline double norm(Point a) { return std::sqrt(dot(a,a)); }
inline bool finite(Point p) { return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]); }
struct Reference
{
  bool circular = false;
  Point start{}, end{}, center{}, normal{0,0,1};
  double radius = 0;
  void validate() const
  {
    if (!finite(start) || !finite(end) || !finite(center) || !finite(normal))
      throw std::invalid_argument("Non-finite seam geometry");
    if (circular) {
      if (!std::isfinite(radius) || radius <= 0 || norm(normal) < 1e-12 ||
          norm(sub(start,center)) < 1e-12 ||
          norm(sub(sub(start,center),mul(normal,dot(sub(start,center),normal)/dot(normal,normal)))) < 1e-12)
        throw std::invalid_argument("Invalid reference circle");
    } else if (norm(sub(end,start)) < 1e-12) {
      throw std::invalid_argument("Empty reference segment");
    }
  }
  Point nearest(Point p) const
  {
    if (!finite(p)) throw std::invalid_argument("Non-finite measured point");
    if (!circular) {
      const Point axis = sub(end,start);
      const double u = std::clamp(dot(sub(p,start),axis)/dot(axis,axis),0.0,1.0);
      return add(start,mul(axis,u)); // Finite segment, including endpoints.
    }
    const Point n = mul(normal,1.0/norm(normal));
    const Point d = sub(p,center);
    Point radial = sub(d,mul(n,dot(d,n)));
    if (norm(radial) < 1e-12) {
      const Point first = sub(start,center);
      radial = sub(first,mul(n,dot(first,n)));
    }
    return add(center,mul(radial,radius/norm(radial)));
  }
  double distance(Point p) const { return norm(sub(p,nearest(p))); }
};
// Gate by controller trajectory time, not by the measured error: large errors
// must remain in the dataset. Duplicates/out-of-order samples are rejected.
struct Window
{
  double begin = 0, end = 0, last = -1;
  bool take(double time)
  {
    if (!std::isfinite(time) || time < begin || time > end || time <= last) return false;
    last = time;
    return true;
  }
};
// The planner records this waypoint index while joining descent and weld.
// Read its time AFTER the complete trajectory has been time-parameterized.
// The reference geometry (including a closed circle) never decides the gate.
inline Window weldWindowFromIndex(const std::vector<double>& times,std::size_t seam_start_index)
{
  if (times.size()<2 || seam_start_index>=times.size()-1)
    throw std::invalid_argument("Missing explicit descent-to-weld boundary");
  for (std::size_t i=0;i<times.size();++i) {
    if (!std::isfinite(times[i]) || times[i]<0 || (i && times[i]<times[i-1]))
      throw std::invalid_argument("Invalid weld trajectory timestamps");
  }
  if (times.back()<=times[seam_start_index])
    throw std::invalid_argument("Empty weld-only time interval");
  Window window;
  window.begin=times[seam_start_index];window.end=times.back();
  return window;
}
struct Statistics
{
  std::size_t count = 0;
  double sum_squared = 0, maximum = 0;
  void add(double error)
  {
    if (!std::isfinite(error) || error < 0) throw std::invalid_argument("Invalid seam error");
    ++count; sum_squared += error*error; maximum = std::max(maximum,error);
  }
  double rmse() const { return count ? std::sqrt(sum_squared/count) : NAN; }
};
} // namespace ur_onrobot_mtc::seam_error
