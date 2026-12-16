#include "ur_onrobot_mtc/seam_error_geometry.hpp"
#include <iostream>
#include <stdexcept>
using namespace ur_onrobot_mtc::seam_error;
void near(double actual,double expected)
{
  if (!std::isfinite(actual) || std::abs(actual-expected)>1e-10)
    throw std::runtime_error("Incorrect geometric distance/statistic");
}
void require(bool value) {if (!value) throw std::runtime_error("Failed boundary/validation test");}
int main()
{
  Reference line;line.start={0,0,0};line.end={0.02,0,0};line.validate();
  near(line.distance({0.01,0.003,0.004}),0.005);
  near(line.distance({-0.003,0.004,0}),0.005); // Finite segment, not infinite line.
  near(line.distance({0.024,0,0.003}),0.005);
  Reference circle;circle.circular=true;circle.start={0.01,0,0};circle.end=circle.start;
  circle.radius=0.01;circle.validate();
  near(circle.distance({0.013,0,0.004}),0.005); // Radial + out-of-plane error.
  near(circle.distance({0,0,0}),0.01);
  // Circle in a tilted/non-world-XY plane.
  circle.normal={0,1,0};circle.center={0,0,0.1};circle.start={0.01,0,0.1};circle.end=circle.start;
  circle.validate();near(circle.distance({0.013,0.004,0.1}),0.005);
  // Exact circle points have zero error between the 48 rendered waypoints.
  circle.normal={0,0,1};circle.center={0,0,0};circle.start={0.01,0,0};
  const double angle=3.141592653589793/48;
  near(circle.distance({0.01*std::cos(angle),0.01*std::sin(angle),0}),0);
  // Explicit boundary works independently of IK position error, duplicate
  // geometry at a circular seam's end, and uneven waypoint spacing.
  auto line_window=weldWindowFromIndex({0,0.6,1.2,2.0,3.0},2);
  near(line_window.begin,1.2);near(line_window.end,3.0);
  require(!line_window.take(1.199));require(line_window.take(1.2));
  auto circle_window=weldWindowFromIndex({0,0.7,1.5,1.8,2.1,2.4,3.7},2);
  near(circle_window.begin,1.5);near(circle_window.end,3.7);
  require(!circle_window.take(1.49));require(circle_window.take(1.5));
  auto zero_begin=weldWindowFromIndex({0,1},0);near(zero_begin.begin,0);
  const auto bad_window=[](const std::vector<double>& times,std::size_t index) {
    try { (void)weldWindowFromIndex(times,index);return false; }
    catch (const std::invalid_argument&) {return true;}
  };
  require(bad_window({},0));require(bad_window({0},0));
  require(bad_window({0,1},1));require(bad_window({0,1},99));
  require(bad_window({0,1,1},1));require(bad_window({0,2,1},0));
  require(bad_window({0,NAN,2},0));require(bad_window({-1,0,2},1));
  Window w;w.begin=2;w.end=4;
  require(!w.take(1.99)); require(w.take(2)); require(!w.take(2));
  require(w.take(3));require(!w.take(2.5));require(w.take(4));require(!w.take(4.01));
  require(!w.take(NAN));
  Statistics s;require(std::isnan(s.rmse()));s.add(0.003);s.add(0.004);
  near(s.rmse(),std::sqrt(0.000025/2));near(s.maximum,0.004);
  bool rejected=false;try {Reference bad;bad.validate();}catch(const std::invalid_argument&){rejected=true;}
  require(rejected);
  std::cout << "All seam geometry, statistics and weld-only time-window tests passed\n";
}
