#include "ur_onrobot_mtc/solder_error_monitor.hpp"
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

namespace ur_onrobot_mtc
{
namespace
{
// World residual = measured tip minus closest point, in mm.
// Circle station follows the right-hand rule around the reference normal.
struct SeamLocation
{
  double station=NAN, percent=NAN, left=NAN;
  seam_error::Point delta{NAN,NAN,NAN};
};
SeamLocation locate(const seam_error::Reference& ref, seam_error::Point actual,
                    seam_error::Point nearest)
{
  using namespace seam_error;
  SeamLocation out;
  out.delta=mul(sub(actual,nearest),1000);
  Point tangent=sub(ref.end,ref.start);
  if (ref.circular) {
    const auto n=mul(ref.normal,1/norm(ref.normal));
    const auto r=sub(nearest,ref.center);
    const auto d=sub(actual,ref.center);
    if (norm(sub(d,mul(n,dot(d,n))))<1e-12) return out; // Ambiguous azimuth.
    tangent={n[1]*r[2]-n[2]*r[1],n[2]*r[0]-n[0]*r[2],n[0]*r[1]-n[1]*r[0]};
    const auto first=sub(ref.start,ref.center);
    const double turn=2*std::acos(-1.0);
    double angle=std::atan2(-dot(tangent,first),dot(r,first));
    if (angle<0) angle+=turn;
    if (angle>=turn-1e-12) angle=0;
    out.station=1000*angle*ref.radius;
    out.percent=100*angle/turn;
  } else {
    const double fraction=std::clamp(dot(sub(nearest,ref.start),tangent)/dot(tangent,tangent),0.,1.);
    out.station=1000*fraction*norm(tangent);
    out.percent=100*fraction;
  }
  // Positive to the left looking along the XY tangent, positive Z upwards.
  const double xy=std::hypot(tangent[0],tangent[1]);
  if (xy>1e-12) out.left=(tangent[0]*out.delta[1]-tangent[1]*out.delta[0])/xy;
  return out;
}
struct WeldReport
{
  double expected=NAN, travel=NAN, before=NAN, beyond=NAN, span=NAN;
  double left=NAN, right=NAN, left_at=NAN, right_at=NAN;
  const char* side="N/A";
  const char* length="N/A";
};

template<class Samples>
WeldReport describeWeld(const seam_error::Reference& ref, const Samples& samples, double tol)
{
  using namespace seam_error;
  WeldReport w;
  const Point axis=sub(ref.end,ref.start);
  w.expected=1000*(ref.circular ? 2*std::acos(-1.0)*ref.radius : norm(axis));
  if (samples.size()<2) return w;
  w.travel=0;
  double lo=INFINITY, hi=-INFINITY;
  for (std::size_t i=0;i<samples.size();++i) {
    const auto& p=samples[i];
    if (i) w.travel+=1000*norm(sub(p.actual,samples[i-1].actual));
    const auto loc=locate(ref,p.actual,p.nearest);
    if (std::isfinite(loc.left)) {
      if (std::isnan(w.left)) w.left=w.right=0;
      if (loc.left>w.left) { w.left=loc.left; w.left_at=loc.station; }
      if (-loc.left>w.right) { w.right=-loc.left; w.right_at=loc.station; }
    }
    if (!ref.circular) {
      // Unclamped projection retains travel past either endpoint.
      const double x=1000*dot(sub(p.actual,ref.start),axis)/norm(axis);
      lo=std::min(lo,x);
      hi=std::max(hi,x);
    }
  }
  if (!ref.circular) {
    w.before=std::max(0.,-lo);
    w.beyond=std::max(0.,hi-w.expected);
    w.span=hi-lo;
  }
  if (std::isfinite(w.left))
    w.side=w.left>tol ? (w.right>tol ? "HAI_BEN":"TRAI") : (w.right>tol ? "PHAI":"TRONG_NGUONG");
  w.length=w.travel>w.expected+tol ? "DAI_HON" :
           w.travel<w.expected-tol ? "NGAN_HON":"TRONG_NGUONG";
  return w;
}
using Feedback = control_msgs::action::FollowJointTrajectory::Impl::FeedbackMessage;
using GoalId = std::array<uint8_t,16>;
seam_error::Point point(const Eigen::Vector3d& p) { return {p.x(),p.y(),p.z()}; }
double seconds(const builtin_interfaces::msg::Duration& d) { return d.sec + 1e-9*d.nanosec; }
int64_t stamp(const builtin_interfaces::msg::Time& t) { return int64_t(t.sec)*1000000000LL+t.nanosec; }
std::string uuid(const GoalId& id)
{
  std::ostringstream out;
  for (const auto byte : id) out << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte);
  return out.str();
}
}
class SolderErrorMonitor::Impl : public std::enable_shared_from_this<SolderErrorMonitor::Impl>
{
public:
  explicit Impl(rclcpp::Node::SharedPtr n) : node(std::move(n))
  {
    declare("solder.error.report_threshold_mm",0.05);
    declare("solder.error.enabled",true);
    declare("solder.error.output_dir",std::string("/tmp/solder_tracking"));
    declare("solder.error.min_time_coverage",0.8);
    declare("solder.error.max_feedback_gap_seconds",0.10);
    declare("solder.error.left_feedback_topic",std::string(
      "/left_joint_trajectory_controller/follow_joint_trajectory/_action/feedback"));
    declare("solder.error.right_feedback_topic",std::string(
      "/right_joint_trajectory_controller/follow_joint_trajectory/_action/feedback"));
  }
  template<class T> void declare(const std::string& key, const T& value)
  { if (!node->has_parameter(key)) node->declare_parameter<T>(key,value); }
  void subscribe()
  {
    const std::weak_ptr<Impl> weak=shared_from_this();
    for (int arm=0;arm<2;++arm) {
      const std::string key=arm==0 ? "solder.error.left_feedback_topic" : "solder.error.right_feedback_topic";
      // Best effort also matches reliable action publishers; missing samples
      // remain visible through count, coverage and maximum gap.
      subscriptions[arm]=node->create_subscription<Feedback>(
        node->get_parameter(key).as_string(),rclcpp::QoS(200).best_effort(),
        [weak,arm](Feedback::ConstSharedPtr msg) {
          if (auto self=weak.lock()) self->receive(arm,*msg);
        });
    }
  }
  struct Sample
  {
    double time;
    seam_error::Point actual, desired, nearest;
    double error, tracking;
  };
  struct Session
  {
    explicit Session(const moveit::core::RobotState& initial) : state(initial) {}
    moveit::core::RobotState state;
    Eigen::Isometry3d hand_to_tip=Eigen::Isometry3d::Identity();
    seam_error::Reference reference;
    seam_error::Window window;
    std::string tcp, file;
    std::vector<std::string> joints;
    std::optional<GoalId> previous_goal, goal;
    int arm=0, component=0,pad=0;
    int64_t armed_stamp=0;
    double threshold_mm=0.05;
    double min_coverage=0.8,max_gap_limit=0.1;
    std::size_t rejected=0;
    bool overflow=false;
    std::vector<Sample> samples;
  };
  void start(moveit::planning_interface::MoveGroupInterface& group,
             const moveit::planning_interface::MoveGroupInterface::Plan& plan,
             const Eigen::Isometry3d& hand_to_tip, const seam_error::Reference& reference,
             int component,int pad,std::size_t seam_start_index)
  {
    if (!node->get_parameter("solder.error.enabled").as_bool()) return;
    reference.validate();
    if (group.getRobotModel()->getModelFrame()!="world")
      throw std::runtime_error("Seam reference is in world but RobotModel frame is not world");
    const auto& msg=plan.trajectory_.joint_trajectory;
    if (msg.joint_names.empty() || msg.points.size()<2)
      throw std::runtime_error("Cannot evaluate empty contact trajectory");
    moveit::core::RobotState initial(group.getRobotModel());
    initial.setToDefaultValues();
    moveit::core::robotStateMsgToRobotState(plan.start_state_,initial);
    initial.update();
    auto next=std::make_unique<Session>(initial);
    next->tcp=group.getEndEffectorLink();
    if (next->tcp.empty() || !group.getRobotModel()->getLinkModel(next->tcp))
      throw std::runtime_error("Cannot find solder TCP link for forward kinematics");
    next->arm=next->tcp.rfind("left_",0)==0 ? 0 : 1;
    if (next->tcp.rfind(next->arm==0 ? "left_" : "right_",0)!=0)
      throw std::runtime_error("Cannot infer solder arm from TCP link name");
    const std::set<std::string> unique(msg.joint_names.begin(),msg.joint_names.end());
    if (unique.size()!=msg.joint_names.size()) throw std::runtime_error("Duplicate trajectory joints");
    const auto& variables = group.getRobotModel()->getVariableNames();
    const std::set<std::string> known_variables(variables.begin(), variables.end());
    for (const auto& name:msg.joint_names) {
      if (!known_variables.count(name)) throw std::runtime_error("Unknown solder joint: "+name);
    }
    // This index is generated at planning time, not inferred from FK distance.
    std::vector<double> planned_times;
    planned_times.reserve(msg.points.size());
    for (const auto& waypoint:msg.points) planned_times.push_back(seconds(waypoint.time_from_start));
    next->window=seam_error::weldWindowFromIndex(planned_times,seam_start_index);
    next->hand_to_tip=hand_to_tip;
    next->reference=reference;
    next->joints=msg.joint_names;
    next->component=component;next->pad=pad;
    next->threshold_mm=node->get_parameter("solder.error.report_threshold_mm").as_double();
    if (!std::isfinite(next->threshold_mm) || next->threshold_mm<0)
      throw std::runtime_error("Invalid solder.error.report_threshold_mm");
    next->min_coverage=node->get_parameter("solder.error.min_time_coverage").as_double();
    next->max_gap_limit=node->get_parameter("solder.error.max_feedback_gap_seconds").as_double();
    if (!std::isfinite(next->min_coverage) || next->min_coverage<=0 || next->min_coverage>1 ||
        !std::isfinite(next->max_gap_limit) || next->max_gap_limit<=0)
      throw std::runtime_error("Invalid solder.error sampling quality parameters");
    const auto directory=node->get_parameter("solder.error.output_dir").as_string();
    if (directory.empty()) throw std::runtime_error("Empty solder.error.output_dir");
    std::filesystem::create_directories(directory);
    const auto tag=std::chrono::system_clock::now().time_since_epoch().count();
    next->file=(std::filesystem::path(directory)/("weld_"+std::to_string(tag)+"_c"+
        std::to_string(component)+"_p"+std::to_string(pad))).string();
    // Detect an unwritable output directory before starting execution.
    std::ofstream probe(next->file+".csv");
    if (!probe) throw std::runtime_error("Cannot open weld CSV: "+next->file);
    next->samples.reserve(4096);
    std::lock_guard<std::mutex> lock(mutex);
    if (session) throw std::runtime_error("Weld measurement already active");
    next->previous_goal=last_goals[next->arm];
    next->armed_stamp=node->now().nanoseconds();
    RCLCPP_INFO(node->get_logger(),"SOLDER ERROR ARMED c=%d pad=%d weld_time=[%.6f,%.6f] source=controller_actual seam_start_index=%zu",
                component,pad,next->window.begin,next->window.end,seam_start_index);
    session=std::move(next);
  }
  void receive(int arm,const Feedback& message)
  {
    std::lock_guard<std::mutex> lock(mutex);
    last_goals[arm]=message.goal_id.uuid;
    if (!session || session->arm!=arm) return;
    auto& s=*session;
    const auto& f=message.feedback;
    if (stamp(f.header.stamp)<s.armed_stamp ||
        (s.previous_goal && message.goal_id.uuid==*s.previous_goal)) return;
    if (s.goal && message.goal_id.uuid!=*s.goal) return;
    const std::set<std::string> names(f.joint_names.begin(),f.joint_names.end());
    const std::set<std::string> expected(s.joints.begin(),s.joints.end());
    if (names!=expected || names.size()!=f.joint_names.size() ||
        f.actual.positions.size()!=f.joint_names.size() ||
        f.desired.positions.size()!=f.joint_names.size()) { ++s.rejected;return; }
    for (std::size_t j=0;j<f.joint_names.size();++j)
      if (!std::isfinite(f.actual.positions[j]) || !std::isfinite(f.desired.positions[j])) { ++s.rejected;return; }
    if (!s.goal) s.goal=message.goal_id.uuid;
    const double time=seconds(f.desired.time_from_start);
    if (!s.window.take(time)) return; // Excludes descent/dwell/retreat.
    if (s.samples.size()>=100000) {s.overflow=true;return;}
    try {
      for (std::size_t j=0;j<f.joint_names.size();++j)
        s.state.setVariablePosition(f.joint_names[j],f.actual.positions[j]);
      s.state.update();
      const auto actual=point((s.state.getGlobalLinkTransform(s.tcp)*s.hand_to_tip).translation());
      for (std::size_t j=0;j<f.joint_names.size();++j)
        s.state.setVariablePosition(f.joint_names[j],f.desired.positions[j]);
      s.state.update();
      const auto desired=point((s.state.getGlobalLinkTransform(s.tcp)*s.hand_to_tip).translation());
      const auto nearest=s.reference.nearest(actual);
      const double error=seam_error::norm(seam_error::sub(actual,nearest));
      const double tracking=seam_error::norm(seam_error::sub(actual,desired));
      if (!std::isfinite(error) || !std::isfinite(tracking)) {++s.rejected;return;}
      s.samples.push_back({time,actual,desired,nearest,error,tracking});
    } catch (const std::exception&) { ++s.rejected; }
  }
  void finish(bool succeeded)
  {
    std::unique_ptr<Session> result;
    {std::lock_guard<std::mutex> lock(mutex);result=std::move(session);}
    if (!result) return;
    const auto& s=*result;
    seam_error::Statistics geometry,tracking,command_path;
    const double duration=s.window.end-s.window.begin;
    double gap=duration,coverage=0;
    if (!s.samples.empty()) {
      coverage=(s.samples.back().time-s.samples.front().time)/duration;
      gap=std::max(s.samples.front().time-s.window.begin,s.window.end-s.samples.back().time);
      for (std::size_t i=1;i<s.samples.size();++i)
        gap=std::max(gap,s.samples[i].time-s.samples[i-1].time);
    }
    // Evaluate desired tip against the same reference, at the same sample times.
    // Keep feedback callbacks, measured samples and validity thresholds unchanged.
    SeamLocation peak;
    seam_error::Point target_mm{NAN,NAN,NAN};
    double peak_elapsed=NAN, command_at_peak=NAN, tracking_at_peak=NAN;
    for (const auto& sample:s.samples) {
      const double cmd=s.reference.distance(sample.desired);
      if (!geometry.count || sample.error>geometry.maximum) {
        peak=locate(s.reference,sample.actual,sample.nearest);
        target_mm=seam_error::mul(sample.nearest,1000);
        peak_elapsed=sample.time-s.window.begin;
        command_at_peak=cmd;
        tracking_at_peak=sample.tracking;
      }
      geometry.add(sample.error);
      tracking.add(sample.tracking);
      command_path.add(cmd);
    }
    const bool valid=succeeded && s.samples.size()>=2 && coverage>=s.min_coverage &&
                     gap<=s.max_gap_limit && !s.overflow && s.rejected==0;
    try {
      std::ofstream csv(s.file+".csv");
      csv.exceptions(std::ios::failbit|std::ios::badbit);
      csv << std::setprecision(12)
          << "time_from_start_s,weld_elapsed_s,actual_x_m,actual_y_m,actual_z_m,desired_x_m,desired_y_m,desired_z_m,nearest_x_m,nearest_y_m,nearest_z_m,geometric_error_mm,tracking_error_mm,command_path_mm,station_mm,station_pct,dx_mm,dy_mm,dz_mm,left_mm\n";
      for (const auto& v:s.samples) {
        csv << v.time << ',' << v.time-s.window.begin;
        for (auto point_value:{v.actual,v.desired,v.nearest})
          for (double x:point_value) csv << ',' << x;
        const auto loc=locate(s.reference,v.actual,v.nearest);
        csv << ',' << 1000*v.error << ',' << 1000*v.tracking << ',' << 1000*s.reference.distance(v.desired)
            << ',' << loc.station << ',' << loc.percent;
        for (double x:loc.delta) csv << ',' << x;
        csv << ',' << loc.left << '\n';
      }
      csv.close();
      const auto w=describeWeld(s.reference,s.samples,s.threshold_mm);
      const char* side=valid?w.side:"INVALID";
      const char* length=valid?w.length:"INVALID";
      const char* end_status=!valid?"INVALID":s.reference.circular?"N/A":
          w.beyond>s.threshold_mm?"VUOT_CUOI":"KHONG_VUOT_NGUONG";
      std::ofstream summary(s.file+"_summary.csv");
      summary.exceptions(std::ios::failbit|std::ios::badbit);
      summary << std::setprecision(12)
          << "component,pad,reference,execution_success,data_valid,samples,rejected,overflow,time_coverage,max_gap_s,weld_begin_s,weld_end_s,rmse_mm,max_error_mm,tracking_rmse_mm,tracking_max_mm,start_error_mm,end_error_mm,goal_id,command_rmse_mm,command_max_mm,peak_elapsed_s,command_at_peak_mm,tracking_at_peak_mm,peak_station_mm,peak_station_pct,peak_ref_x_mm,peak_ref_y_mm,peak_ref_z_mm,peak_dx_mm,peak_dy_mm,peak_dz_mm,peak_left_mm,threshold_mm,side,max_left_mm,left_at_mm,max_right_mm,right_at_mm,expected_mm,sampled_travel_mm,extra_travel_mm,length_status,span_mm,before_start_mm,past_end_mm,end_status\n"
          << s.component << ',' << s.pad << ',' << (s.reference.circular?"circle":"segment") << ','
          << succeeded << ',' << valid << ',' << s.samples.size() << ',' << s.rejected << ',' << s.overflow << ','
          << coverage << ',' << gap << ',' << s.window.begin << ',' << s.window.end << ','
          << 1000*geometry.rmse() << ',' << (geometry.count?1000*geometry.maximum:NAN) << ','
          << 1000*tracking.rmse() << ',' << (tracking.count?1000*tracking.maximum:NAN) << ','
          << (s.samples.empty()?NAN:1000*seam_error::norm(seam_error::sub(s.samples.front().actual,s.reference.start))) << ','
          << (s.samples.empty()?NAN:1000*seam_error::norm(seam_error::sub(s.samples.back().actual,s.reference.end))) << ','
          << (s.goal?uuid(*s.goal):"none") << ',' << 1000*command_path.rmse() << ','
          << (command_path.count?1000*command_path.maximum:NAN) << ',' << peak_elapsed << ','
          << 1000*command_at_peak << ',' << 1000*tracking_at_peak
          << ',' << peak.station << ',' << peak.percent;
      for (double x:target_mm) summary << ',' << x;
      for (double x:peak.delta) summary << ',' << x;
      summary << ',' << peak.left << ',' << s.threshold_mm << ',' << side
              << ',' << w.left << ',' << w.left_at << ',' << w.right << ',' << w.right_at
              << ',' << w.expected << ',' << w.travel << ',' << w.travel-w.expected << ',' << length
              << ',' << w.span << ',' << w.before << ',' << w.beyond << ',' << end_status << '\n';
      summary.close();
      RCLCPP_INFO(node->get_logger(),
          "SOLDER_REPORT c=%d pad=%d lech=%s trai=%.4fmm tai %.4fmm phai=%.4fmm tai %.4fmm "
          "duong_di_mau=%s (%.4f/%.4fmm delta=%+.4fmm) %s qua_cuoi=%.4fmm truoc_dau=%.4fmm nguong=%.4fmm",
          s.component,s.pad,side,w.left,w.left_at,w.right,w.right_at,length,w.travel,w.expected,
          w.travel-w.expected,end_status,w.beyond,w.before,s.threshold_mm);
      if (geometry.count) {
        RCLCPP_INFO(node->get_logger(),
            "SOLDER_PEAK c=%d pad=%d valid=%d t=%.6fs error=%.6fmm station=%.4fmm (%.2f%%) "
            "ref_world_mm=(%.4f,%.4f,%.4f) delta_mm=(%+.5f,%+.5f,%+.5f) left_mm=%+.5f",
            s.component,s.pad,valid,peak_elapsed,1000*geometry.maximum,peak.station,peak.percent,
            target_mm[0],target_mm[1],target_mm[2],peak.delta[0],peak.delta[1],peak.delta[2],peak.left);
      }
      RCLCPP_INFO(node->get_logger(),
          "UR3E_AB pad=%d valid=%d command_RMSE_mm=%.6f command_MAX_mm=%.6f peak_s=%.6f command_at_peak_mm=%.6f tracking_at_peak_mm=%.6f",
          s.pad,valid,1000*command_path.rmse(),command_path.count?1000*command_path.maximum:NAN,
          peak_elapsed,1000*command_at_peak,1000*tracking_at_peak);
      RCLCPP_INFO(node->get_logger(),
          "SOLDER ERROR c=%d pad=%d valid=%d execution=%d N=%zu coverage=%.3f max_gap=%.4fs RMSE=%.6fmm MAX=%.6fmm tracking_RMSE=%.6fmm CSV=%s.csv",
          s.component,s.pad,valid,succeeded,s.samples.size(),coverage,gap,1000*geometry.rmse(),
          geometry.count?1000*geometry.maximum:NAN,1000*tracking.rmse(),s.file.c_str());
      if (!valid) RCLCPP_WARN(node->get_logger(),
          "SOLDER ERROR INVALID/PARTIAL: do not use these metrics as a complete weld result. Check feedback topic, sampling, clock and execution result.");
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node->get_logger(),"Cannot save weld measurements: %s",e.what());
    }
  }
  rclcpp::Node::SharedPtr node;
  std::mutex mutex;
  std::array<std::optional<GoalId>,2> last_goals;
  std::array<rclcpp::Subscription<Feedback>::SharedPtr,2> subscriptions;
  std::unique_ptr<Session> session;
};
SolderErrorMonitor::SolderErrorMonitor(rclcpp::Node::SharedPtr node)
  : impl_(std::make_shared<Impl>(std::move(node))) { impl_->subscribe(); }
SolderErrorMonitor::~SolderErrorMonitor()=default;
void SolderErrorMonitor::start(moveit::planning_interface::MoveGroupInterface& group,
  const moveit::planning_interface::MoveGroupInterface::Plan& plan,
  const Eigen::Isometry3d& hand_to_tip,const seam_error::Reference& reference,int component,int pad,std::size_t seam_start_index)
{ impl_->start(group,plan,hand_to_tip,reference,component,pad,seam_start_index); }
void SolderErrorMonitor::finish(bool succeeded) { impl_->finish(succeeded); }
} // namespace ur_onrobot_mtc
