#include <fstream>
#include "ur_onrobot_mtc/tasks/solder_task.hpp"
#include "ur_onrobot_mtc/pcb_geometry.hpp"
#include "ur_onrobot_mtc/solder_error_monitor.hpp"

// RRTConnect plans free-space transfers; Cartesian interpolation follows each
// derived rectangular pad edge and performs the contact/descent stroke.

#include <Eigen/Geometry>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <controller_manager_msgs/srv/list_hardware_components.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <atomic>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/collision_detection/collision_matrix.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/msg/planner_interface_description.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <string>
#include <future>
#include <map>
#include <set>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>
#include <moveit_msgs/msg/planning_scene.hpp>

namespace ur_onrobot_mtc
{
namespace
{
using Group = moveit::planning_interface::MoveGroupInterface;
using Scene = moveit::planning_interface::PlanningSceneInterface;
using Transform = Eigen::Isometry3d;
using namespace std::chrono_literals;

Transform transform(const geometry_msgs::msg::Pose& p)
{
  Transform t = Transform::Identity();
  const Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (!std::isfinite(q.norm()) || q.norm() < 1e-9)
    throw std::runtime_error("Invalid scene quaternion");
  t.linear() = q.normalized().toRotationMatrix();
  t.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  return t;
}

geometry_msgs::msg::Pose pose(const Transform& t)
{
  geometry_msgs::msg::Pose p;
  const Eigen::Quaterniond q(t.linear());
  p.position.x = t.translation().x(); p.position.y = t.translation().y(); p.position.z = t.translation().z();
  p.orientation.x = q.x(); p.orientation.y = q.y(); p.orientation.z = q.z(); p.orientation.w = q.w();
  return p;
}

Eigen::Vector3d vector(const std::array<double, 3>& v) { return {v[0], v[1], v[2]}; }
std::string prefix(ArmSide arm) { return arm == ArmSide::LEFT ? "left_" : "right_"; }

// ros2_control message compatibility: older releases use class_type.
// If neither field exists, return empty and reject reset (never bypass the check).
template <typename Component>
auto hardwarePlugin(const Component& component, int)
    -> decltype(std::string(component.plugin_name))
{ return component.plugin_name; }
template <typename Component>
auto hardwarePlugin(const Component& component, long)
    -> decltype(std::string(component.class_type))
{ return component.class_type; }
template <typename Component>
std::string hardwarePlugin(const Component&, ...)
{ return {}; }

// Only allow each object's own gripper to touch it during pickup/release.
// Restore individual pairs against the latest ACM, preserving other changes.
class GraspContacts
{
public:
  explicit GraspContacts(rclcpp::Node::SharedPtr node) : node_(std::move(node))
  {
    client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  }
  ~GraspContacts()
  {
    try { restore(); }
    catch (const std::exception& e) {
      RCLCPP_ERROR(node_->get_logger(), "SOLDER collision-rule restore failed: %s", e.what());
    }
  }

  void allow(const std::string& object, const std::vector<std::string>& links)
  {
    auto matrix = read();
    for (const auto& link : links) {
      collision_detection::AllowedCollision::Type type;
      const bool present = matrix.getEntry(object, link, type);
      if (present && type == collision_detection::AllowedCollision::CONDITIONAL)
        throw std::runtime_error("Conditional collision rule cannot be overridden");
      saved_.push_back({object, link, present, present && type == collision_detection::AllowedCollision::ALWAYS});
      matrix.setEntry(object, link, true);
    }
    write(matrix);
  }

  void restore()
  {
    if (saved_.empty()) return;
    auto matrix = read();
    for (auto it = saved_.rbegin(); it != saved_.rend(); ++it) {
      if (it->present) matrix.setEntry(it->object, it->link, it->allowed);
      else matrix.removeEntry(it->object, it->link);
    }
    write(matrix);
    saved_.clear();
  }

private:
  collision_detection::AllowedCollisionMatrix read()
  {
    if (!client_->wait_for_service(3s)) throw std::runtime_error("PlanningScene service unavailable");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
    auto future = client_->async_send_request(request);
    if (future.wait_for(3s) != std::future_status::ready)
      throw std::runtime_error("PlanningScene request timed out");
    return collision_detection::AllowedCollisionMatrix(future.get()->scene.allowed_collision_matrix);
  }
  void write(const collision_detection::AllowedCollisionMatrix& matrix)
  {
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true;
    matrix.getMessage(diff.allowed_collision_matrix);
    if (!scene_.applyPlanningScene(diff)) throw std::runtime_error("Cannot update grasp collision rules");
  }
  struct Saved { std::string object, link; bool present, allowed; };
  std::vector<Saved> saved_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr client_;
  Scene scene_;
};
}  // namespace

class SolderTask::Impl
{
public:
  explicit Impl(std::shared_ptr<DualArmInterface> robot) : robot_(std::move(robot)), node_(robot_->node())
  {
    error_monitor_ = std::make_unique<SolderErrorMonitor>(node_);
    scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    if (!node_->has_parameter("solder.holder_arm")) node_->declare_parameter<std::string>("solder.holder_arm", "left");
    if (!node_->has_parameter("solder.dwell_seconds")) node_->declare_parameter<double>("solder.dwell_seconds", 1.5);
    if (!node_->has_parameter("solder.approach_height")) node_->declare_parameter<double>("solder.approach_height", 0.06);
    if (!node_->has_parameter("solder.planner_timeout_seconds"))
      node_->declare_parameter<double>("solder.planner_timeout_seconds", 1.5);
    // Use this only if MoveIt cannot provide its runtime planner catalog.
    // When the catalog is available, refreshPlannerCatalog() selects the
    // advertised RRTConnect ID or the pipeline default.
    planner_trials_ = {"move_group:RRTConnectkConfigDefault"};
    planner_timeout_seconds_ = node_->get_parameter("solder.planner_timeout_seconds").as_double();
    status_pub_ = node_->create_publisher<std_msgs::msg::String>("/solder_status", rclcpp::QoS(1).transient_local());
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/solder_process_markers", rclcpp::QoS(1).transient_local());
  }

  bool execute(int component)
  {
    try {
      if (reset_incomplete_) throw std::runtime_error("Previous RESET incomplete: run reset successfully before solder");
      if (component < 0 || component > 3) throw std::runtime_error("Use solder [1|2|3|all]");
      if (!robot_->executeEnabled()) throw std::runtime_error("SOLDER needs execute:=true on fake hardware");
      const ArmSide holder = DualArmInterface::parseArmSide(node_->get_parameter("solder.holder_arm").as_string());
      if (holder != ArmSide::LEFT && holder != ArmSide::RIGHT) throw std::runtime_error("Invalid solder.holder_arm");
      const ArmSide solderer = holder == ArmSide::LEFT ? ArmSide::RIGHT : ArmSide::LEFT;
      dwell_ = node_->get_parameter("solder.dwell_seconds").as_double();
      clearance_ = node_->get_parameter("solder.approach_height").as_double();
      planner_timeout_seconds_ = node_->get_parameter("solder.planner_timeout_seconds").as_double();
      if (!std::isfinite(dwell_) || dwell_ < 0.0 || dwell_ > 30.0 ||
          !std::isfinite(clearance_) || clearance_ < 0.02 || clearance_ > 0.15 ||
          !std::isfinite(planner_timeout_seconds_) || planner_timeout_seconds_ < 0.1 ||
          planner_timeout_seconds_ > 10.0)
        throw std::runtime_error("Invalid solder dwell, approach height, or planner settings");
      if (!scene_.getAttachedObjects().empty())
        throw std::runtime_error("Start SOLDER with both hands free; inspect status after a failed task");

      Group holder_group(node_, prefix(holder) + "ur_onrobot_manipulator");
      Group tool_group(node_, prefix(solderer) + "ur_onrobot_manipulator");
      configure(holder_group, holder); configure(tool_group, solderer);
      // Capture ONCE, before pickup changes the scene or controller state.
      // Keep this baseline across subsequent solder/reset commands.
      captureResetBaseline();
      refreshPlannerCatalog(tool_group);
      const auto model = holder_group.getRobotModel();
      const auto* holder_hand = model->getJointModelGroup(prefix(holder) + "ur_onrobot_gripper");
      const auto* tool_hand = model->getJointModelGroup(prefix(solderer) + "ur_onrobot_gripper");
      if (!holder_hand || !tool_hand) throw std::runtime_error("Missing gripper groups");

      std::vector<int> selected;
      for (int i = 1; i <= 3; ++i) if (component == 0 || component == i) selected.push_back(i);
      // Verify all required geometry before either arm moves.
      const Transform board = worldPose("pcb");
      const Transform tool_source = worldPose("solder_tool");
      requireBox("pcb", 0, {pcb::board_x, pcb::board_y, pcb::board_z});
      requireBox("solder_tool", 0, {pcb::handle_length, pcb::handle_width, pcb::handle_height});
      requireBox("solder_tool", 1, {pcb::shaft_length, pcb::shaft_width, pcb::shaft_width});
      requireBox("solder_tool", 2, {pcb::tip_length, pcb::tip_width, pcb::tip_width});
      // Capture both the position AND axes of the tip before PICK removes the
      // tool from the world. The scene may store upright or horizontal boxes.
      const auto tool_geometry = scene_.getObjects({"solder_tool"}).at("solder_tool");
      if (tool_geometry.primitive_poses.size() != tool_geometry.primitives.size())
        throw std::runtime_error("Missing solder_tool primitive poses");
      const Transform tool_to_tip = transform(tool_geometry.primitive_poses.at(2)) *
          Eigen::Translation3d(pcb::tip_length / 2.0, 0, 0);
      RCLCPP_INFO(node_->get_logger(), "SOLDER PCB centre=(%.4f %.4f %.4f), tool tip offset=(%.4f %.4f %.4f)",
                  board.translation().x(), board.translation().y(), board.translation().z(),
                  tool_to_tip.translation().x(), tool_to_tip.translation().y(), tool_to_tip.translation().z());
      for (int i : selected) {

        if (completed_.count(i)) throw std::runtime_error("Component already soldered in this session");
        const std::string component_id = "component_" + std::to_string(i);
        if (i == 3)
          requireCylinder(component_id, pcb::cylinder_height, pcb::cylinder_diameter / 2.0);
        else
          requireBox(component_id, 0, {pcb::component_x, pcb::component_y, pcb::component_z});
      }

      GraspContacts tool_contacts(node_);
      tool_contacts.allow("solder_tool", tool_hand->getLinkModelNamesWithCollisionGeometry());
      status("PICK_TOOL");
      if (!robot_->pick("solder_tool", solderer)) throw std::runtime_error("Tool pickup failed");
      const Transform hand_to_tool = heldTransform("solder_tool", solderer);
      const Transform hand_to_tip = hand_to_tool * tool_to_tip;

      // Stage the soldering arm farther behind the board while the other arm
      // picks and positions the component. Keep the iron attached; the pad
      // planner will approach it from this clear staging pose afterward.
      Transform tool_standby = tool_source;
      tool_standby.translation() += Eigen::Vector3d(0.0, -0.0, 0.05);
      status("MOVE_TOOL_CLEAR");
      move(tool_group, tool_standby * hand_to_tool.inverse());

      // Use the component-arm waiting pose specified by the RViz joint target.
      const auto* holder_joints = model->getJointModelGroup(prefix(holder) + "ur_onrobot_manipulator");
      if (!holder_joints) throw std::runtime_error("Missing holder manipulator group");
      const std::string holder_joint_prefix = prefix(holder);
      const std::map<std::string, double> holder_wait_by_name{
          {holder_joint_prefix + "shoulder_pan_joint", -23.0 * M_PI / 180.0},
          {holder_joint_prefix + "shoulder_lift_joint", -45.0 * M_PI / 180.0},
          {holder_joint_prefix + "elbow_joint", 45.0 * M_PI / 180.0},
          {holder_joint_prefix + "wrist_1_joint", -90.0 * M_PI / 180.0},
          {holder_joint_prefix + "wrist_2_joint", -90.0 * M_PI / 180.0},
          {holder_joint_prefix + "wrist_3_joint", 0.0}};
      std::vector<double> holder_ready_positions;
      for (const auto& variable : holder_joints->getVariableNames()) {
        const auto it = holder_wait_by_name.find(variable);
        if (it == holder_wait_by_name.end())
          throw std::runtime_error("Missing component-arm wait angle for joint: " + variable);
        holder_ready_positions.push_back(it->second);
      }
      if (holder_ready_positions.size() != holder_wait_by_name.size())
        throw std::runtime_error("Component-arm wait pose does not match the manipulator joint group");

      for (int i : selected) {
        const std::string object = "component_" + std::to_string(i);
        GraspContacts component_contacts(node_);
        component_contacts.allow(object, holder_hand->getLinkModelNamesWithCollisionGeometry());
        status("PICK_COMPONENT " + std::to_string(i));
        if (!robot_->pick(object, holder)) throw std::runtime_error("Component pickup failed");
        const Transform hand_to_component = heldTransform(object, holder);
        const Transform target = board * Eigen::Translation3d(vector(pcb::componentOffset(i - 1)));
        status("TRANSFER_COMPONENT " + std::to_string(i));
        const Transform above = positionComponent(holder_group, target, hand_to_component,
                                                   board.linear().col(2), i);
        // Set the component down, release it into the world scene, and clear
        // the holder arm before testing whether the solder arm can reach pads.
        status("RELEASE_COMPONENT " + std::to_string(i));
        if (!robot_->releaseHeldObject(object)) throw std::runtime_error("Component release failed");
        status("RETREAT_HOLDER " + std::to_string(i));
        cartesian(holder_group, above * hand_to_component.inverse());
        // RETREAT_HOLDER already returned the empty gripper to the tested
        // preplace pose. Restore collision checks before free-space planning.
        component_contacts.restore();

        if (holder == ArmSide::LEFT) {
          // An extra vertical raise can leave the reachable workspace. Use a
          // joint-space goal so RRTConnect can change wrist orientation and
          // find a collision-free route directly from the successful retreat.
          status("HOME_LEFT_AFTER_RELEASE " + std::to_string(i));
          moveNamedTarget(holder_group, "left_home", "after component release");
        } else {
          // Preserve the existing right-holder parking behaviour.
          Transform holder_park = above * hand_to_component.inverse();
          Transform holder_park_high = holder_park;
          holder_park_high.translation() += board.linear().col(2) * 0.05;
          status("PARK_HOLDER_RAISE " + std::to_string(i));
          cartesianOrPlan(holder_group, holder_park_high, "PARK_HOLDER_RAISE");
          const double board_side = -1.0;
          holder_park = holder_park_high;
          holder_park.translation() += board.linear().col(1) * (board_side * 0.17);
          RCLCPP_INFO(node_->get_logger(),
                      "SOLDER holder park TCP=(%.4f %.4f %.4f)",
                      holder_park.translation().x(), holder_park.translation().y(),
                      holder_park.translation().z());
          status("PARK_HOLDER " + std::to_string(i));
          cartesianOrPlan(holder_group, holder_park, "PARK_HOLDER");
        }
        status("HOLDER_CLEAR " + std::to_string(i));

        if (i == 3) {
          solderCircularSeam(tool_group, board, hand_to_tip, i, solderer);
        } else {
          for (std::size_t pad = 0; pad < 2; ++pad)
            solderPad(tool_group, board, hand_to_tip, i, pad, solderer);
        }

        completed_.insert(i);
        // Return the soldering arm to its clear standby pose, then move the
        // component arm to its configured wait pose for the next pick.
        move(tool_group, tool_standby * hand_to_tool.inverse());
        if (i != selected.back()) {
          status("RESET_HOLDER_READY " + std::to_string(i));
          moveJointTarget(holder_group, holder_ready_positions, "next component pick");
        }
      }

      status("RETURN_TOOL");
      Transform tool_above = tool_source;
      tool_above.translation().z() += clearance_;
      move(tool_group, tool_above * hand_to_tool.inverse());
      cartesian(tool_group, tool_source * hand_to_tool.inverse());
      if (!robot_->releaseHeldObject("solder_tool")) throw std::runtime_error("Tool release failed");
      cartesian(tool_group, tool_above * hand_to_tool.inverse());
      tool_contacts.restore();
      status("DONE");
      return true;
    } catch (const std::exception& e) {
      status(std::string("FAILED: ") + e.what());
      RCLCPP_ERROR(node_->get_logger(), "SOLDER stopped: %s. Inspect status and attached objects before recovery.", e.what());
      return false;
    }
  }


  // Serialized by CommandDispatcher, just like execute(). This is a fake-hardware
  // reset, not a collision-free robot motion. Never enable it on real hardware.
  bool reset()
  {
    try {
      if (!robot_->executeEnabled()) throw std::runtime_error("RESET needs execute:=true");
      captureResetBaseline();
      requireFakeHardware();
      settlePendingResetGoals();
      const std::set<std::string> ids = {"pcb", "component_1", "component_2", "component_3", "solder_tool"};
      const auto attached = scene_.getAttachedObjects();
      for (const auto& entry : attached)
        if (!ids.count(entry.first))
          throw std::runtime_error("RESET refused: unrelated attached object " + entry.first);

      reset_incomplete_ = true;
      status("RESETTING");
      // No monitor session should normally survive execute(); close a partial
      // one as failed rather than mixing reset feedback into measured welds.
      error_monitor_->finish(false);
      for (const auto& target : reset_targets_) resetController(target);
      verifyResetJoints();

      // Apply detach + original world poses in ONE diff. Do not respawn a second
      // copy of an attached iron, and do not replace measured /joint_states.
      moveit_msgs::msg::PlanningScene diff;
      diff.is_diff = true;
      diff.robot_state.is_diff = true;
      for (const auto& entry : attached) {
        auto removal = entry.second;
        removal.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
        diff.robot_state.attached_collision_objects.push_back(removal);
      }
      diff.world = reset_scene_.world;
      for (auto& object : diff.world.collision_objects)
        object.operation = moveit_msgs::msg::CollisionObject::ADD;
      diff.allowed_collision_matrix = reset_scene_.allowed_collision_matrix;
      diff.object_colors = reset_scene_.object_colors;
      if (!scene_.applyPlanningScene(diff)) throw std::runtime_error("Cannot restore PCB PlanningScene");
      if (!scene_.getAttachedObjects().empty())
        throw std::runtime_error("Attached objects remain after reset");
      if (!robot_->clearHeldObjectsAfterSimulationReset())
        throw std::runtime_error("Cannot clear held-object bookkeeping");

      const auto restored = scene_.getObjects({"pcb", "component_1", "component_2", "component_3", "solder_tool"});
      for (const auto& original : reset_scene_.world.collision_objects) {
        const auto it = restored.find(original.id);
        if (it == restored.end() ||
            (transform(it->second.pose).matrix() - transform(original.pose).matrix()).norm() > 1e-6 ||
            it->second.primitives.size() != original.primitives.size())
          throw std::runtime_error("RESET world object not restored: " + original.id);
      }
      completed_.clear();
      marks_.markers.clear();
      path_marks_.markers.clear();
      visualization_msgs::msg::MarkerArray clear;
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "world";
      marker.header.stamp = node_->now();
      marker.action = visualization_msgs::msg::Marker::DELETEALL;
      clear.markers.push_back(marker);
      marker_pub_->publish(clear); // transient-local history also replaces old marks
      reset_incomplete_ = false;
      status("RESET_DONE");
      RCLCPP_INFO(node_->get_logger(), "RESET complete: ready for solder 1/2/3/all; previous CSV files preserved");
      return true;
    } catch (const std::exception& e) {
      status(std::string("RESET_FAILED: ") + e.what());
      RCLCPP_ERROR(node_->get_logger(), "RESET failed: %s. Retry reset after fixing the reported controller/scene issue.", e.what());
      return false;
    }
  }

private:
  struct ResetTarget
  {
    std::string controller;
    std::vector<std::string> joints;
    std::vector<double> positions;
    double seconds;
  };

  void captureResetBaseline()
  {
    if (reset_baseline_ready_) return;
    if (!scene_.getAttachedObjects().empty())
      throw std::runtime_error("Cannot capture RESET baseline while an object is attached");
    Group group(node_, "dual_arms");
    const auto state = group.getCurrentState(5.0);
    if (!state) throw std::runtime_error("No joint states for RESET baseline");
    std::vector<ResetTarget> targets;
    for (const auto arm : {ArmSide::LEFT, ArmSide::RIGHT}) {
      for (const bool gripper : {false, true}) {
        const auto pre = prefix(arm);
        Group measured_group(node_, pre + (gripper ? "ur_onrobot_gripper" : "ur_onrobot_manipulator"));
        const auto measured = measured_group.getCurrentState(5.0);
        if (!measured) throw std::runtime_error("No joint state for RESET group " + pre);
        const auto* jmg = measured->getRobotModel()->getJointModelGroup(
            pre + (gripper ? "ur_onrobot_gripper" : "ur_onrobot_manipulator"));
        if (!jmg) throw std::runtime_error("Missing RESET joint group " + pre);
        ResetTarget target;
        target.controller = "/" + pre + (gripper ? "finger_width_trajectory_controller" : "joint_trajectory_controller");
        // Send active joints only: mimic variables must not enter controller goals.
        for (const auto* joint : jmg->getActiveJointModels()) {
          if (joint->getVariableCount() != 1) throw std::runtime_error("RESET supports single-variable joints only");
          const auto& name = joint->getVariableNames().front();
          const double position = measured->getVariablePosition(name);
          if (!std::isfinite(position)) throw std::runtime_error("Invalid initial joint " + name);
          target.joints.push_back(name);
          target.positions.push_back(position);
        }
        if (target.joints.empty()) throw std::runtime_error("Empty RESET joint group");
        target.seconds = gripper ? 1.0 : 6.0;
        targets.push_back(std::move(target));
      }
    }
    if (!scene_client_->wait_for_service(3s)) throw std::runtime_error("PlanningScene service unavailable");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components =
        moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY |
        moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX |
        moveit_msgs::msg::PlanningSceneComponents::OBJECT_COLORS;
    auto future = scene_client_->async_send_request(request);
    if (future.wait_for(3s) != std::future_status::ready) throw std::runtime_error("RESET scene capture timed out");
    auto baseline = future.get()->scene;
    const std::set<std::string> ids = {"pcb", "component_1", "component_2", "component_3", "solder_tool"};
    auto& objects = baseline.world.collision_objects;
    objects.erase(std::remove_if(objects.begin(), objects.end(), [&](const auto& object) {
      return !ids.count(object.id);
    }), objects.end());
    std::set<std::string> found;
    for (const auto& object : objects) found.insert(object.id);
    if (found != ids) throw std::runtime_error("PCB scene not ready: reset baseline needs PCB, 3 components and solder_tool");
    auto& colors = baseline.object_colors;
    colors.erase(std::remove_if(colors.begin(), colors.end(), [&](const auto& color) {
      return !ids.count(color.id);
    }), colors.end());
    reset_scene_ = std::move(baseline);
    reset_targets_ = std::move(targets);
    reset_baseline_ready_ = true;
    RCLCPP_INFO(node_->get_logger(), "RESET baseline captured before first solder: original PCB objects and measured joints");
  }

  void requireFakeHardware()
  {
    // Query the running controller manager, not the locally generated URDF:
    // its robot_description can differ from the hardware that is actually active.
    auto client = node_->create_client<controller_manager_msgs::srv::ListHardwareComponents>(
        "/controller_manager/list_hardware_components");
    if (!client->wait_for_service(3s)) throw std::runtime_error("Cannot verify fake hardware: controller_manager service unavailable");
    auto future = client->async_send_request(
        std::make_shared<controller_manager_msgs::srv::ListHardwareComponents::Request>());
    if (future.wait_for(3s) != std::future_status::ready) throw std::runtime_error("Fake hardware verification timed out");
    std::set<std::string> verified;
    const auto hardware = future.get();
    for (const auto& component : hardware->component) {
      const std::string plugin = hardwarePlugin(component, 0);
      const bool fake = plugin == "mock_components/GenericSystem" ||
                        plugin == "fake_components/GenericSystem" ||
                        plugin == "test_hardware_components/TestSingleJointActuator";
      for (const auto& interface : component.command_interfaces) {
        for (const auto& target : reset_targets_) {
          for (const auto& joint : target.joints) {
            if (interface.name != joint + "/position") continue;
            if (!fake || component.state.id != 3 || !interface.is_available)
              throw std::runtime_error("RESET is fake-hardware only; unverified/inactive hardware for " + joint + ": " + plugin);
            verified.insert(joint);
          }
        }
      }
    }
    for (const auto& target : reset_targets_)
      for (const auto& joint : target.joints)
        if (!verified.count(joint)) throw std::runtime_error("No verified fake position interface for " + joint);
  }

  void resetController(const ResetTarget& target)
  {
    using Action = control_msgs::action::FollowJointTrajectory;
    using Handle = rclcpp_action::ClientGoalHandle<Action>;
    auto client = rclcpp_action::create_client<Action>(node_, target.controller + "/follow_joint_trajectory");
    if (!client->wait_for_action_server(3s)) throw std::runtime_error("RESET controller unavailable: " + target.controller);
    Action::Goal goal;
    goal.trajectory.joint_names = target.joints;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = target.positions;
    point.velocities.assign(target.positions.size(), 0.0);
    point.time_from_start = rclcpp::Duration::from_seconds(target.seconds);
    goal.trajectory.points.push_back(point);
    auto abandoned = std::make_shared<std::atomic<bool>>(false);
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback = [client, abandoned](const Handle::SharedPtr& handle) {
      if (handle && abandoned->load()) client->async_cancel_goal(handle);
    };
    auto sent = client->async_send_goal(goal, options);
    if (sent.wait_for(3s) != std::future_status::ready) {
      abandoned->store(true);
      // Keep the client alive until any late acceptance callback cancels it.
      reset_pending_goals_.push_back({client, sent});
      throw std::runtime_error("RESET goal acceptance timed out: " + target.controller);
    }
    auto handle = sent.get();
    if (!handle) throw std::runtime_error("RESET goal rejected: " + target.controller);
    auto result = client->async_get_result(handle);
    if (result.wait_for(20s) != std::future_status::ready) {
      client->async_cancel_goal(handle);
      reset_pending_goals_.push_back({client, sent});
      throw std::runtime_error("RESET controller timed out: " + target.controller);
    }
    const auto finished = result.get();
    if (finished.code != rclcpp_action::ResultCode::SUCCEEDED || !finished.result ||
        finished.result->error_code != Action::Result::SUCCESSFUL)
      throw std::runtime_error("RESET execution failed: " + target.controller);
  }

  void settlePendingResetGoals()
  {
    // A timeout must not leave a late-accepted reset goal running into the next
    // trial. Keep it pending until the controller confirms a terminal result.
    for (const auto& pending : reset_pending_goals_) {
      if (pending.acceptance.wait_for(0s) != std::future_status::ready)
        throw std::runtime_error("Previous RESET goal is still awaiting acceptance; retry reset after controller recovery");
      const auto handle = pending.acceptance.get();
      if (!handle) continue;
      pending.client->async_cancel_goal(handle);
      auto result = pending.client->async_get_result(handle);
      if (result.wait_for(3s) != std::future_status::ready)
        throw std::runtime_error("Previous RESET controller has not stopped yet; retry reset after controller recovery");
      (void)result.get();
    }
    reset_pending_goals_.clear();
  }

  void verifyResetJoints()
  {
    Group group(node_, "dual_arms");
    for (int attempt = 0; attempt < 30; ++attempt) {
      const auto state = group.getCurrentState(1.0);
      bool ok = static_cast<bool>(state);
      if (state) {
        for (const auto& target : reset_targets_)
          for (std::size_t i = 0; i < target.joints.size(); ++i) {
            const double actual = state->getVariablePosition(target.joints[i]);
            const double tolerance = target.seconds < 2.0 ? 1e-4 : 1e-3;
            ok = ok && std::isfinite(actual) && std::abs(actual - target.positions[i]) <= tolerance;
          }
      }
      if (ok) return;
      rclcpp::sleep_for(100ms);
    }
    throw std::runtime_error("RESET joint_states do not match initial joints");
  }

  void configure(Group& group, ArmSide arm)
  {
    group.setEndEffectorLink(prefix(arm) + "gripper_tcp");
    group.setPoseReferenceFrame("world");
    group.setPlannerId("RRTConnectkConfigDefault");
    group.setPlanningTime(8.0);
    group.setNumPlanningAttempts(4);
    group.setMaxVelocityScalingFactor(0.10);
    group.setMaxAccelerationScalingFactor(0.10);
  }

  Transform worldPose(const std::string& object)
  {
    const auto objects = scene_.getObjects({object});
    const auto it = objects.find(object);
    if (it == objects.end() || it->second.header.frame_id != "world")
      throw std::runtime_error("Missing world-frame scene object: " + object);
    const auto poses = scene_.getObjectPoses({object});
    if (!poses.count(object)) throw std::runtime_error("Missing object pose: " + object);
    return transform(poses.at(object));
  }

  void requireBox(const std::string& id, std::size_t index, const std::array<double, 3>& size)
  {
    const auto objects = scene_.getObjects({id});
    if (!objects.count(id)) throw std::runtime_error("Run pcb_solder.launch.py first: missing " + id);
    const auto& primitives = objects.at(id).primitives;
    if (index >= primitives.size() || primitives[index].type != shape_msgs::msg::SolidPrimitive::BOX ||
        primitives[index].dimensions.size() != 3)
      throw std::runtime_error("Unexpected PCB scene geometry: " + id);
    for (std::size_t j = 0; j < 3; ++j)
      if (std::abs(primitives[index].dimensions[j] - size[j]) > 1e-6)
        throw std::runtime_error("Scene dimensions differ from shared PCB geometry: " + id);
  }

  void requireCylinder(const std::string& id, double height, double radius)
  {
    const auto objects = scene_.getObjects({id});
    if (!objects.count(id)) throw std::runtime_error("Run pcb_solder.launch.py first: missing " + id);
    const auto& primitives = objects.at(id).primitives;
    if (primitives.size() != 1 ||
        primitives[0].type != shape_msgs::msg::SolidPrimitive::CYLINDER ||
        primitives[0].dimensions.size() != 2)
      throw std::runtime_error("Expected cylinder collision geometry: " + id);
    if (std::abs(primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT] - height) > 1e-6 ||
        std::abs(primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS] - radius) > 1e-6)
      throw std::runtime_error("Scene dimensions differ from shared PCB geometry: " + id);
  }


  Transform heldTransform(const std::string& object, ArmSide expected)
  {
    ArmSide actual;
    geometry_msgs::msg::Pose p;
    if (!robot_->heldObjectTransform(object, actual, p) || actual != expected)
      throw std::runtime_error("Object tracking mismatch: " + object);
    for (int attempt = 0; attempt < 20; ++attempt) {
      if (scene_.getAttachedObjects({object}).count(object)) return transform(p);
      rclcpp::sleep_for(100ms);
    }
    throw std::runtime_error("Object attachment not confirmed: " + object);
  }

  bool plan(Group& group, const Transform& target, Group::Plan& result)
  {
    group.setStartStateToCurrentState();
    group.setPoseTarget(pose(target));
    const auto code = group.plan(result);
    group.clearPoseTargets();
    if (code == moveit::core::MoveItErrorCode::SUCCESS) return true;
    const Eigen::Quaterniond q(target.linear());
    RCLCPP_WARN(node_->get_logger(),
                "SOLDER pose plan failed: group=%s code=%d tcp=(%.4f %.4f %.4f) q=(%.4f %.4f %.4f %.4f)",
                group.getName().c_str(), code.val,
                target.translation().x(), target.translation().y(), target.translation().z(),
                q.x(), q.y(), q.z(), q.w());
    // PICK plans to joint targets. Try the same strategy here when the pose
    // constraint sampler fails, using the complete scene including both tools.
    return planJointTarget(group, target, result, code.val);
  }

  planning_scene::PlanningScenePtr snapshot(Group& group)
  {
    if (!scene_client_->wait_for_service(3s)) throw std::runtime_error("PlanningScene service unavailable");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    using C = moveit_msgs::msg::PlanningSceneComponents;
    request->components.components = C::SCENE_SETTINGS | C::ROBOT_STATE |
        C::ROBOT_STATE_ATTACHED_OBJECTS | C::WORLD_OBJECT_NAMES | C::WORLD_OBJECT_GEOMETRY |
        C::OCTOMAP | C::TRANSFORMS | C::ALLOWED_COLLISION_MATRIX | C::LINK_PADDING_AND_SCALING;
    auto future = scene_client_->async_send_request(request);
    if (future.wait_for(3s) != std::future_status::ready)
      throw std::runtime_error("PlanningScene snapshot timed out");
    auto result = std::make_shared<planning_scene::PlanningScene>(group.getRobotModel());
    if (!result->setPlanningSceneMsg(future.get()->scene))
      throw std::runtime_error("Cannot load PlanningScene snapshot");
    return result;
  }

  void logContacts(const planning_scene::PlanningScenePtr& scene,
                   moveit::core::RobotState& state, const char* label)
  {
    collision_detection::CollisionRequest request;
    request.contacts = true;
    request.max_contacts = 12;
    collision_detection::CollisionResult result;
    scene->checkCollision(request, result, state);
    for (const auto& contact : result.contacts)
      RCLCPP_WARN(node_->get_logger(), "SOLDER %s collision: %s <-> %s", label,
                  contact.first.first.c_str(), contact.first.second.c_str());
  }

  bool planJointTarget(Group& group, const Transform& target, Group::Plan& result, int pose_error)
  {
    auto scene = snapshot(group);
    const auto* joints = group.getRobotModel()->getJointModelGroup(group.getName());
    if (!joints) throw std::runtime_error("Missing arm joint group");
    moveit::core::RobotState start(scene->getCurrentState());
    start.update();
    const bool bounds_ok = start.satisfiesBounds(joints);
    const bool start_colliding = scene->isStateColliding(start, "", false);
    if (!bounds_ok || start_colliding) {
      RCLCPP_ERROR(node_->get_logger(), "SOLDER START valid_bounds=%d collision=%d", bounds_ok, start_colliding);
      logContacts(scene, start, "START");
      last_plan_error_ = "Invalid start state; see SOLDER START collision/bounds (pose code=" +
          std::to_string(pose_error) + ")";
      return false;
    }
    int ik_count = 0, valid_count = 0, planned_count = 0;
    int last_code = pose_error;
    bool logged_goal_contacts = false;
    // Only randomize the active arm: the other arm and both attached objects
    // remain in the snapshot throughout IK and full-robot collision checking.
    for (int attempt = 0; attempt < 16 && planned_count < 4; ++attempt) {
      moveit::core::RobotState candidate(start);
      if (attempt) candidate.setToRandomPositions(joints);
      candidate.update();
      if (!candidate.setFromIK(joints, target, group.getEndEffectorLink(), 0.15)) continue;
      ++ik_count;
      candidate.update();
      if (!candidate.satisfiesBounds(joints)) continue;
      if (scene->isStateColliding(candidate, "", false)) {
        if (!logged_goal_contacts) logContacts(scene, candidate, "GOAL");
        logged_goal_contacts = true;
        continue;
      }
      ++valid_count;
      std::vector<double> values;
      candidate.copyJointGroupPositions(joints, values);
      group.setStartStateToCurrentState();
      if (!group.setJointValueTarget(values)) continue;
      ++planned_count;
      const auto code = group.plan(result);
      last_code = code.val;
      if (code == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(node_->get_logger(), "SOLDER joint-target plan succeeded: group=%s attempt=%d",
                    group.getName().c_str(), attempt + 1);
        return true;
      }
    }
    std::ostringstream message;
    message << "group=" << group.getName() << " pose_code=" << pose_error
            << " IK=" << ik_count << "/16 valid_goals=" << valid_count
            << " joint_plans=" << planned_count << " last_code=" << last_code;
    last_plan_error_ = message.str();
    RCLCPP_ERROR(node_->get_logger(), "SOLDER PLAN DIAGNOSTIC: %s", last_plan_error_.c_str());
    return false;
  }

  Transform positionComponent(Group& group, const Transform& target,
                               const Transform& hand_to_component,
                               const Eigen::Vector3d& normal, int component)
  {
    const Transform contact = target * hand_to_component.inverse();
    RCLCPP_INFO(node_->get_logger(), "SOLDER component_%d target centre=(%.4f %.4f %.4f)",
                component, target.translation().x(), target.translation().y(), target.translation().z());
    // A raised board can make the 6 cm preplace pose harder to reach. Test
    // shorter vertical approaches too, without altering the component pose.
    double previous_height = -1.0;
    for (double height : {clearance_, 0.04, 0.02}) {
      if (height > clearance_ + 1e-6 || std::abs(height - previous_height) < 1e-6) continue;
      previous_height = height;
      Transform above = target;
      above.translation() += normal * height;
      Group::Plan transfer, descend;
      RCLCPP_INFO(node_->get_logger(), "SOLDER preplace clearance=%.3f", height);
      if (!plan(group, above * hand_to_component.inverse(), transfer)) continue;
      moveit::core::RobotState start(group.getRobotModel());
      start.setToDefaultValues();
      moveit::core::robotStateMsgToRobotState(transfer.start_state_, start);
      robot_trajectory::RobotTrajectory path(group.getRobotModel(), group.getName());
      path.setRobotTrajectoryMsg(start, transfer.trajectory_);
      if (!path.getWayPointCount() || !planCartesian(group, contact, path.getLastWayPoint(), descend)) {
        last_plan_error_ = "Preplace planned but Cartesian descent incomplete";
        continue;
      }
      // Both segments must succeed in planning before moving the holder.
      run(group, transfer);
      status("LOWER_COMPONENT " + std::to_string(component));
      run(group, descend);
      return above;
    }
    throw std::runtime_error("Component transfer failed: " + last_plan_error_);
  }

  void run(Group& group, const Group::Plan& plan)
  {
    if (!rclcpp::ok() || group.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
      throw std::runtime_error("Motion execution failed; no automatic retry");
  }

  void move(Group& group, const Transform& target)
  {
    Group::Plan result;
    if (!plan(group, target, result)) throw std::runtime_error("No collision-free transfer plan: " + last_plan_error_);
    run(group, result);
  }

  void moveJointTarget(Group& group, const std::vector<double>& target, const std::string& label)
  {
    group.setStartStateToCurrentState();
    group.clearPoseTargets();
    if (!group.setJointValueTarget(target))
      throw std::runtime_error("Cannot set ready joint target for " + label);
    Group::Plan result;
    const auto code = group.plan(result);
    group.clearPoseTargets();
    if (code != moveit::core::MoveItErrorCode::SUCCESS)
      throw std::runtime_error("No collision-free ready posture for " + label +
                               " code=" + std::to_string(code.val));
    run(group, result);
  }

  void moveNamedTarget(Group& group, const std::string& target, const std::string& label)
  {
    group.setStartStateToCurrentState();
    group.clearPoseTargets();
    if (!group.setNamedTarget(target))
      throw std::runtime_error("Cannot set named target " + target + " for " + label);
    Group::Plan result;
    const auto code = group.plan(result);
    group.clearPoseTargets();
    if (code != moveit::core::MoveItErrorCode::SUCCESS)
      throw std::runtime_error("No collision-free named target " + target + " for " + label +
                               " code=" + std::to_string(code.val));
    run(group, result);
  }

  // Opt in only for fake-hardware tests. The default preserves original timing.
  static std::string weldTestProfile()
  {
    const char* mode = std::getenv("UR3E_SIM_PROFILE");
    const std::string value = mode ? mode : "baseline";
    if (value != "baseline" && value != "fine" && value != "slow")
      throw std::invalid_argument("UR3E_SIM_PROFILE: expected baseline, fine or slow");
    return value;
  }

  // The Cartesian service may resample the path. Keep its feasibility check,
  // then solve each line station explicitly before the final joint retiming.
  static std::size_t weldIntervals(double length, double limit)
  {
    // Leave 10 um for IK residuals, including when length is a multiple of limit.
    return static_cast<std::size_t>(std::ceil(length / (limit - 1e-5)));
  }

  bool appendLine(Group& group, const planning_scene::PlanningScenePtr& scene,
                  const Transform& first, const Transform& last, double limit,
                  robot_trajectory::RobotTrajectory& path)
  {
    const auto* joints=group.getRobotModel()->getJointModelGroup(group.getName());
    const auto link=group.getEndEffectorLink();
    const Eigen::Vector3d delta=last.translation()-first.translation();
    if (!scene || !joints || link.empty() || !delta.allFinite() || delta.norm()<1e-9 ||
        !first.linear().isApprox(last.linear(),1e-8)) return false;
    const auto intervals=weldIntervals(delta.norm(),limit);
    for (std::size_t i=1;i<=intervals;++i) {
      Transform goal=first;
      goal.translation()+=delta*(static_cast<double>(i)/intervals);
      const auto& prev=path.getLastWayPoint();
      moveit::core::RobotState next(prev);
      if (!next.setFromIK(joints,goal,link,0.05)) return false;
      next.update();
      if (!next.satisfiesBounds(joints) || scene->isStateColliding(next,"",false)) return false;
      // Reject IK branch changes and check between adjacent solutions.
      double jump=0;
      for (const auto& name:joints->getVariableNames())
        jump=std::max(jump,std::abs(next.getVariablePosition(name)-prev.getVariablePosition(name)));
      if (!std::isfinite(jump) || jump>0.25) return false;
      moveit::core::RobotState mid(prev);
      const int checks=std::max(2,static_cast<int>(std::ceil(jump/0.01)));
      for (int k=1;k<checks;++k) {
        prev.interpolate(next,static_cast<double>(k)/checks,mid);
        mid.update();
        if (!mid.satisfiesBounds(joints) || scene->isStateColliding(mid,"",false)) return false;
      }
      path.addSuffixWayPoint(next,0.0);
    }
    return true;
  }

  bool planCartesian(Group& group, const std::vector<Transform>& targets,
                     const moveit::core::RobotState& start, Group::Plan& result,
                     bool log_incomplete = true, std::size_t* seam_start_index = nullptr,
                     double cartesian_step = 0.002,
                     const planning_scene::PlanningScenePtr& scene = {},
                     const Transform* tool = nullptr, double* max_gap = nullptr)
  {
    if (targets.empty()) return false;
    if (seam_start_index) {
      if (targets.size()<2) return false;
      // Plan descent to the FIRST contact separately from the weld waypoints,
      // preserving their exact semantic boundary. Each leg checks collisions.
      // Straight seams stop at contact. Both legs still use one controller goal.
      Group::Plan descent, weld;
      if (!planCartesian(group, std::vector<Transform>{targets.front()}, start, descent, log_incomplete))
        return false;
      robot_trajectory::RobotTrajectory down(group.getRobotModel(), group.getName());
      down.setRobotTrajectoryMsg(start, descent.trajectory_);
      if (down.getWayPointCount()<2) return false;
      const std::vector<Transform> weld_targets(targets.begin()+1, targets.end());
      const std::string profile = weldTestProfile();
      const bool line = targets.size() == 2;
      const bool slow = line && profile == "slow";
      const double step = line && profile != "baseline" ? 0.0005 : (line ? 0.001 : 0.002);
      if (!planCartesian(group, weld_targets, down.getLastWayPoint(), weld,
                         log_incomplete, nullptr, step))
        return false;
      robot_trajectory::RobotTrajectory seam(group.getRobotModel(), group.getName());
      seam.setRobotTrajectoryMsg(down.getLastWayPoint(), weld.trajectory_);
      if (seam.getWayPointCount()<2) return false;
      robot_trajectory::RobotTrajectory combined(group.getRobotModel(), group.getName());
      const std::size_t boundary=down.getWayPointCount()-1;
      trajectory_processing::IterativeParabolicTimeParameterization timing;
      if (line) {
        // The descent already has its own timing. Do not carry its terminal
        // derivatives into the IK stations or blend the corner during retiming.
        if (!tool) return false;
        auto contact_msg = descent.trajectory_;
        auto& contact_points = contact_msg.joint_trajectory.points;
        if (contact_points.size() != boundary + 1) return false;
        const auto joint_count = contact_msg.joint_trajectory.joint_names.size();
        if (!joint_count) return false;
        contact_points.back().velocities.assign(joint_count, 0.0);
        contact_points.back().accelerations.assign(joint_count, 0.0);
        combined.setRobotTrajectoryMsg(start, contact_msg);
        robot_trajectory::RobotTrajectory horizontal(group.getRobotModel(), group.getName());
        horizontal.addSuffixWayPoint(combined.getLastWayPoint(), 0.0);
        if (!appendLine(group, scene, targets.front(), targets.back(), step, horizontal))
          return false;
        if (!timing.computeTimeStamps(horizontal, slow ? 0.05 : 0.10, slow ? 0.025 : 0.10))
          return false;
        for (std::size_t i=1; i<horizontal.getWayPointCount(); ++i) {
          const double dt = horizontal.getWayPointDurationFromPrevious(i);
          if (!std::isfinite(dt) || dt <= 0.0) return false;
          combined.addSuffixWayPoint(horizontal.getWayPoint(i), dt);
        }
      } else {
        for (std::size_t i=0;i<down.getWayPointCount();++i)
          combined.addSuffixWayPoint(down.getWayPoint(i),0.0);
        for (std::size_t i=1;i<seam.getWayPointCount();++i)
          combined.addSuffixWayPoint(seam.getWayPoint(i),0.0);
        if (!timing.computeTimeStamps(combined, 0.10, 0.10)) return false;
      }
      moveit::core::robotStateToRobotStateMsg(start,result.start_state_);
      combined.getRobotTrajectoryMsg(result.trajectory_);
      if (line) {
        auto& jt = result.trajectory_.joint_trajectory;
        if (boundary >= jt.points.size()) return false;
        jt.points[boundary].velocities.assign(jt.joint_names.size(), 0.0);
        jt.points[boundary].accelerations.assign(jt.joint_names.size(), 0.0);
      }
      std::vector<double> times;
      for (const auto& waypoint:result.trajectory_.joint_trajectory.points)
        times.push_back(waypoint.time_from_start.sec + 1e-9*waypoint.time_from_start.nanosec);
      try { (void)seam_error::weldWindowFromIndex(times,boundary); }
      catch (const std::invalid_argument&) { return false; }
      if (line) {
        // Verify the actual serialized joint positions using the solder tip offset.
        robot_trajectory::RobotTrajectory sent(group.getRobotModel(),group.getName());
        sent.setRobotTrajectoryMsg(start,result.trajectory_);
        const Transform a=targets.front()*(*tool), b=targets.back()*(*tool);
        const auto n=weldIntervals((targets.back().translation()-targets.front().translation()).norm(),step);
        if (!n || sent.getWayPointCount()!=boundary+1+n) return false;
        Eigen::Vector3d previous=Eigen::Vector3d::Zero();
        double largest=0;
        for (std::size_t i=0;i<=n;++i) {
          moveit::core::RobotState state(sent.getWayPoint(boundary+i));
          state.update();
          const Transform tcp=state.getGlobalLinkTransform(group.getEndEffectorLink())*(*tool);
          const Eigen::Vector3d expected=a.translation()+
              (b.translation()-a.translation())*(static_cast<double>(i)/n);
          if (!tcp.matrix().allFinite() || (tcp.translation()-expected).norm()>0.00005)
            return false;
          if (i) largest=std::max(largest,(tcp.translation()-previous).norm());
          previous=tcp.translation();
        }
        if (largest>step+1e-10) return false;
        if (max_gap) *max_gap=largest;
      }
      *seam_start_index=boundary;
      return true;
    }
    group.setStartState(start);
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.reserve(targets.size());
    for (const auto& target : targets) waypoints.push_back(pose(target));
    moveit_msgs::msg::RobotTrajectory message;
    const double fraction = group.computeCartesianPath(waypoints, cartesian_step, 1.5, message, true);
    if (!std::isfinite(fraction) || fraction < 0.999 || message.joint_trajectory.points.empty()) {
      if (log_incomplete)
        RCLCPP_WARN(node_->get_logger(), "SOLDER Cartesian plan incomplete: group=%s fraction=%.4f",
                    group.getName().c_str(), fraction);
      return false;
    }
    robot_trajectory::RobotTrajectory trajectory(group.getRobotModel(), group.getName());
    trajectory.setRobotTrajectoryMsg(start, message);
    trajectory_processing::IterativeParabolicTimeParameterization timing;
    if (!timing.computeTimeStamps(trajectory, 0.10, 0.10)) return false;
    moveit::core::robotStateToRobotStateMsg(start, result.start_state_);
    trajectory.getRobotTrajectoryMsg(result.trajectory_);
    return true;
  }

  bool planCartesian(Group& group, const Transform& target,
                     const moveit::core::RobotState& start, Group::Plan& result,
                     bool log_incomplete = true)
  {
    return planCartesian(group, std::vector<Transform>{target}, start, result, log_incomplete);
  }

  bool tryCartesian(Group& group, const Transform& target, double& fraction)
  {
    auto start = group.getCurrentState(3.0);
    if (!start) throw std::runtime_error("Missing current robot state");
    // Use a diff start state, retaining attached objects from the server scene.
    group.setStartStateToCurrentState();
    moveit_msgs::msg::RobotTrajectory message;
    fraction = group.computeCartesianPath({pose(target)}, 0.002, 1.5, message, true);
    if (!std::isfinite(fraction) || fraction < 0.999 || message.joint_trajectory.points.empty())
      return false;
    robot_trajectory::RobotTrajectory trajectory(group.getRobotModel(), group.getName());
    trajectory.setRobotTrajectoryMsg(*start, message);
    trajectory_processing::IterativeParabolicTimeParameterization timing;
    if (!timing.computeTimeStamps(trajectory, 0.10, 0.10))
      return false;
    Group::Plan result;
    trajectory.getRobotTrajectoryMsg(result.trajectory_);
    run(group, result);
    return true;
  }

  void cartesian(Group& group, const Transform& target)
  {
    double fraction = 0.0;
    if (!tryCartesian(group, target, fraction)) {
      throw std::runtime_error("Incomplete Cartesian contact/retreat path; fraction=" +
                               std::to_string(fraction) + "; refusing partial execution");
    }
  }

  void cartesianOrPlan(Group& group, const Transform& target, const std::string& label)
  {
    double fraction = 0.0;
    if (tryCartesian(group, target, fraction)) return;
    RCLCPP_WARN(node_->get_logger(),
                "SOLDER %s Cartesian incomplete (fraction=%.4f); trying position-only park plan",
                label.c_str(), fraction);
    // The holder has released the component, so its wrist orientation is no
    // longer constrained by the grasp. The exact inherited grasp quaternion
    // may have no IK at the park position; plan to the same clear position
    // while allowing MoveIt to choose a reachable orientation.
    group.setStartStateToCurrentState();
    group.clearPoseTargets();
    group.setPositionTarget(target.translation().x(), target.translation().y(),
                            target.translation().z(), group.getEndEffectorLink());
    Group::Plan result;
    const auto code = group.plan(result);
    group.clearPoseTargets();
    if (code != moveit::core::MoveItErrorCode::SUCCESS) {
      throw std::runtime_error("No reachable position-only park plan: group=" + group.getName() +
                               " code=" + std::to_string(code.val));
    }
    RCLCPP_INFO(node_->get_logger(), "SOLDER %s position-only park plan succeeded", label.c_str());
    run(group, result);
  }

  struct PadSearchStats
  {
    int poses = 0, ik = 0, collision_free = 0, transfers = 0, descents = 0;
  };

  struct PadPlanCandidate
  {
    Transform above;
    Transform contact;
    Group::Plan transfer;
    Group::Plan descent;
    double max_weld_gap=0;
    std::size_t seam_start_index = 0;
    Eigen::Vector3d direction = Eigen::Vector3d::Zero();
    double clearance = 0.0;
    double tilt_deg = 0.0;
    int roll_deg = 0;
    double tcp_length = 0.0;
    double joint_length = 0.0;
    double duration = 0.0;
    double smoothness = 0.0;
    std::string planner;
    double score = 0.0;
  };

  struct PlannerTrial
  {
    std::string pipeline;
    std::string planner_id;
    bool pose_goal = false;
  };

  static PlannerTrial parsePlannerTrial(const std::string& value)
  {
    const auto separator = value.find(':');
    if (separator == std::string::npos || separator == 0)
      throw std::runtime_error("Invalid solder.planner_trials entry: " + value +
                               " (expected pipeline:planner_id)");
    PlannerTrial trial;
    trial.pipeline = value.substr(0, separator);
    trial.planner_id = value.substr(separator + 1);
    trial.pose_goal = trial.pipeline == "pilz_industrial_motion_planner" &&
                      trial.planner_id == "LIN";
    return trial;
  }

  void refreshPlannerCatalog(Group& group)
  {
    available_planners_.clear();
    available_pipeline_plugins_.clear();
    planner_catalog_available_ = false;
    std::vector<moveit_msgs::msg::PlannerInterfaceDescription> descriptions;
    if (!group.getInterfaceDescriptions(descriptions)) {
      RCLCPP_WARN(node_->get_logger(),
                  "SOLDER could not query loaded planner pipelines; configured trials will be attempted as-is");
      return;
    }
    planner_catalog_available_ = true;
    planner_trials_.clear();
    for (const auto& description : descriptions) {
      const std::set<std::string> ids(description.planner_ids.begin(), description.planner_ids.end());
      available_planners_[description.pipeline_id] = ids;
      available_pipeline_plugins_[description.pipeline_id] = description.name;
      RCLCPP_INFO(node_->get_logger(), "SOLDER loaded pipeline=%s plugin=%s planners=%zu",
                  description.pipeline_id.c_str(), description.name.c_str(), ids.size());

      std::string plugin = description.name;
      std::transform(plugin.begin(), plugin.end(), plugin.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (planner_trials_.empty() && plugin.find("ompl") != std::string::npos) {
        std::string selected_id;
        // Prefer the conventional name, but accept custom planner config IDs
        // that still identify the RRTConnect algorithm.
        for (const auto& id : description.planner_ids) {
          if (id == "RRTConnectkConfigDefault") {
            selected_id = id;
            break;
          }
          std::string lowered = id;
          std::transform(lowered.begin(), lowered.end(), lowered.begin(),
                         [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
          if (selected_id.empty() && lowered.find("rrtconnect") != std::string::npos)
            selected_id = id;
        }

        // An empty planner ID delegates to the default planner configured for
        // this pipeline when no RRTConnect-specific ID is advertised.
        planner_trials_.push_back(description.pipeline_id + ":" + selected_id);
        RCLCPP_INFO(node_->get_logger(), "SOLDER selected planner trial=%s:%s",
                    description.pipeline_id.c_str(),
                    selected_id.empty() ? "<pipeline default>" : selected_id.c_str());
      }
    }
    if (planner_trials_.empty())
      RCLCPP_WARN(node_->get_logger(),
                  "SOLDER planner catalog has no OMPL pipeline; only direct Cartesian transfer will be tried");
  }

  std::string resolvePipelineId(const std::string& requested) const
  {
    if (available_planners_.count(requested)) return requested;

    std::string alias = requested;
    std::transform(alias.begin(), alias.end(), alias.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    for (const auto& entry : available_pipeline_plugins_) {
      std::string plugin = entry.second;
      std::transform(plugin.begin(), plugin.end(), plugin.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (plugin.find(alias) != std::string::npos) return entry.first;
    }
    return requested;
  }

  bool plannerTrialAvailable(const PlannerTrial& trial) const
  {
    if (!planner_catalog_available_) return true;
    const auto pipeline = available_planners_.find(resolvePipelineId(trial.pipeline));
    if (pipeline == available_planners_.end()) return false;
    return trial.planner_id.empty() || pipeline->second.count(trial.planner_id) != 0;
  }

  static double trajectoryDuration(const Group::Plan& plan)
  {
    const auto& points = plan.trajectory_.joint_trajectory.points;
    if (points.empty()) return std::numeric_limits<double>::infinity();
    const auto& t = points.back().time_from_start;
    return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
  }

  static double trajectoryJointLength(const Group::Plan& plan)
  {
    const auto& points = plan.trajectory_.joint_trajectory.points;
    if (points.empty()) return std::numeric_limits<double>::infinity();

    double length = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
      if (points[i].positions.size() != points[i - 1].positions.size())
        return std::numeric_limits<double>::infinity();
      for (std::size_t j = 0; j < points[i].positions.size(); ++j)
        length += std::abs(points[i].positions[j] - points[i - 1].positions[j]);
    }
    return length;
  }

  static double trajectoryTcpLength(const Group::Plan& plan,
                                    const moveit::core::RobotModelConstPtr& model,
                                    const std::string& group_name,
                                    const std::string& end_effector)
  {
    if (plan.trajectory_.joint_trajectory.points.empty() || end_effector.empty())
      return std::numeric_limits<double>::infinity();

    moveit::core::RobotState start(model);
    moveit::core::robotStateMsgToRobotState(plan.start_state_, start);
    robot_trajectory::RobotTrajectory trajectory(model, group_name);
    trajectory.setRobotTrajectoryMsg(start, plan.trajectory_);
    if (trajectory.getWayPointCount() < 2)
      return 0.0;

    Eigen::Vector3d previous =
        trajectory.getWayPoint(0).getGlobalLinkTransform(end_effector).translation();
    double length = 0.0;
    for (std::size_t i = 1; i < trajectory.getWayPointCount(); ++i) {
      const Eigen::Vector3d current =
          trajectory.getWayPoint(i).getGlobalLinkTransform(end_effector).translation();
      length += (current - previous).norm();
      previous = current;
    }
    return length;
  }

  static double trajectorySmoothness(const Group::Plan& plan)
  {
    const auto& points = plan.trajectory_.joint_trajectory.points;
    if (points.size() < 3) return 0.0;

    const auto seconds = [](const auto& time) {
      return static_cast<double>(time.sec) + static_cast<double>(time.nanosec) * 1e-9;
    };
    double smoothness = 0.0;
    double previous_dt = 0.0;
    std::vector<double> previous_velocity;
    for (std::size_t i = 1; i < points.size(); ++i) {
      if (points[i].positions.size() != points[i - 1].positions.size())
        return std::numeric_limits<double>::infinity();

      const double dt = seconds(points[i].time_from_start) -
                        seconds(points[i - 1].time_from_start);
      if (!std::isfinite(dt) || dt <= 1e-9)
        return std::numeric_limits<double>::infinity();

      std::vector<double> velocity(points[i].positions.size());
      for (std::size_t j = 0; j < velocity.size(); ++j)
        velocity[j] = (points[i].positions[j] - points[i - 1].positions[j]) / dt;

      if (!previous_velocity.empty()) {
        const double interval = 0.5 * (previous_dt + dt);
        if (interval <= 1e-9)
          return std::numeric_limits<double>::infinity();
        for (std::size_t j = 0; j < velocity.size(); ++j) {
          const double acceleration = (velocity[j] - previous_velocity[j]) / interval;
          smoothness += acceleration * acceleration * interval;
        }
      }
      previous_velocity = std::move(velocity);
      previous_dt = dt;
    }
    return smoothness;
  }

  static std::string objective()
  {
    const char* env = std::getenv("UR3E_OBJECTIVE");
    std::string mode = env ? env : "TCP";
    if (const char* path = std::getenv("UR3E_OBJECTIVE_FILE")) {
      std::ifstream input(path);
      if (!(input >> mode)) throw std::runtime_error("Cannot read UR3E_OBJECTIVE_FILE");
    }
    if (mode != "A70" && mode != "BALANCED" && mode != "TCP" && mode != "CUSTOM")
      throw std::invalid_argument("UR3E_OBJECTIVE: expected A70, BALANCED, TCP or CUSTOM");
    return mode;
  }

  static std::array<double,4> weightsFor(const std::string& mode)
  {
    if (mode == "TCP") return {1.,0.,0.,0.};
    if (mode == "A70") return {.1,.1,.1,.7};
    if (mode == "BALANCED") return {.25,.25,.25,.25};
    const char* raw = std::getenv("UR3E_CUSTOM_WEIGHTS");
    std::istringstream input(raw ? raw : "");
    std::array<double,4> w{};
    double sum = 0.;
    for (auto& value : w) {
      if (!(input >> value) || !std::isfinite(value) || value < 0.)
        throw std::invalid_argument("Invalid UR3E_CUSTOM_WEIGHTS");
      sum += value;
    }
    std::string extra;
    if ((input >> extra) || std::abs(sum - 1.) > 1e-9)
      throw std::invalid_argument("Expected four normalized weights");
    return w;
  }

  static void scoreCandidates(std::vector<PadPlanCandidate>& candidates, const std::array<double,4>& w)
  {
    if (candidates.empty()) return;

    const auto range_for = [&](auto metric) {
      double minimum = std::numeric_limits<double>::infinity();
      double maximum = -std::numeric_limits<double>::infinity();
      for (const auto& candidate : candidates) {
        const double value = metric(candidate);
        minimum = std::min(minimum, value);
        maximum = std::max(maximum, value);
      }
      return std::pair<double, double>{minimum, maximum};
    };
    const auto normalized = [](double value, const std::pair<double, double>& range) {
      const double span = range.second - range.first;
      return span > 1e-9 ? (value - range.first) / span : 0.0;
    };

    const auto tcp_length_range = range_for([](const auto& c) { return c.tcp_length; });
    const auto joint_length_range = range_for([](const auto& c) { return c.joint_length; });
    const auto duration_range = range_for([](const auto& c) { return c.duration; });
    const auto smoothness_range = range_for([](const auto& c) { return c.smoothness; });

    for (auto& candidate : candidates) {
      // Rank all feasible candidates using the weighted normalized objective.
      // Lower scores indicate a preferred trade-off among the path metrics.
      candidate.score =
          w[0] * normalized(candidate.tcp_length, tcp_length_range) +
          w[1] * normalized(candidate.joint_length, joint_length_range) + 
          w[2] * normalized(candidate.duration, duration_range) +
          w[3] * normalized(candidate.smoothness, smoothness_range);
      
    } 
  } 
 
  void planPadApproach(Group& group, const planning_scene::PlanningScenePtr& scene,
                       const Transform& above, const std::vector<Transform>& contact_path,
                       const Transform& hand_to_tip,
                       std::vector<PadPlanCandidate>& candidates,
                       PadSearchStats& stats, const Eigen::Vector3d& direction,
                       double tilt_deg, int roll_deg, double clearance,
                       bool rrt_transfer_only)
  {
    // Bound calls across the enabled planner portfolio and retain feasible
    // alternatives instead of stopping at the first plan.
    constexpr int max_transfer_plans = 72;
    if (stats.transfers >= max_transfer_plans) return;
    ++stats.poses;
    const auto* joints = group.getRobotModel()->getJointModelGroup(group.getName());
    if (!joints) throw std::runtime_error("Missing solder arm joint group");
    const std::size_t candidates_before = candidates.size();
    for (int attempt = 0; attempt < 3 &&
         stats.transfers < max_transfer_plans &&
         candidates.size() == candidates_before; ++attempt) {
      moveit::core::RobotState candidate(scene->getCurrentState());
      if (attempt) candidate.setToRandomPositions(joints);
      candidate.update();
      if (!candidate.setFromIK(joints, above, group.getEndEffectorLink(), 0.05)) continue;
      ++stats.ik;
      candidate.update();
      if (!candidate.satisfiesBounds(joints)) continue;
      if (scene->isStateColliding(candidate, "", false)) {
        if (stats.ik == 1) logContacts(scene, candidate, "PAD APPROACH");
        continue; 
      }
      ++stats.collision_free;
 
      // Check the complete descent and solder stroke with the iron attached.
      Group::Plan contact_plan;
      std::size_t checked_boundary=0;
      if (!planCartesian(group, contact_path, candidate, contact_plan, true, &checked_boundary,
                         0.002, scene, &hand_to_tip)) continue;
      ++stats.descents;

      const auto recordCandidate = [&](Group::Plan&& approach_plan,
                                       const std::string& planner_name) {
        // Recheck the descent from the actual end state of this planner's route.
        moveit::core::RobotState start(scene->getCurrentState());
        moveit::core::robotStateMsgToRobotState(approach_plan.start_state_, start);
        robot_trajectory::RobotTrajectory transfer(group.getRobotModel(), group.getName());
        transfer.setRobotTrajectoryMsg(start, approach_plan.trajectory_);
        if (!transfer.getWayPointCount()) return false;
        Group::Plan verified_contact;
        double verified_gap=0;
        std::size_t seam_start_index=0;
        if (!planCartesian(group, contact_path, transfer.getLastWayPoint(), verified_contact, true, &seam_start_index,
                           0.002, scene, &hand_to_tip, &verified_gap))
          return false;

        PadPlanCandidate option;
        option.above = above;
        option.contact = contact_path.front();
        option.transfer = std::move(approach_plan);
        option.descent = std::move(verified_contact);
        option.seam_start_index = seam_start_index;
        option.max_weld_gap=verified_gap;
        option.direction = direction;
        option.clearance = clearance;
        option.tilt_deg = tilt_deg;
        option.roll_deg = roll_deg;
        option.planner = planner_name;
        const auto model = group.getRobotModel();
        const std::string end_effector = group.getEndEffectorLink();
        option.tcp_length =
            trajectoryTcpLength(option.transfer, model, group.getName(), end_effector) +
            trajectoryTcpLength(option.descent, model, group.getName(), end_effector);
        option.joint_length =
            trajectoryJointLength(option.transfer) + trajectoryJointLength(option.descent);
        option.duration =
            trajectoryDuration(option.transfer) + trajectoryDuration(option.descent);
        option.smoothness =
            trajectorySmoothness(option.transfer) + trajectorySmoothness(option.descent);
        if (!std::isfinite(option.tcp_length) || !std::isfinite(option.joint_length) ||
            !std::isfinite(option.duration) || !std::isfinite(option.smoothness)) {
          RCLCPP_WARN(node_->get_logger(),
                      "SOLDER PAD discarded %s plan with invalid trajectory metrics",
                      planner_name.c_str());
          return false;
        }
        RCLCPP_INFO(node_->get_logger(), "SOLDER PAD feasible planner=%s tcp_length=%.3f",
                    planner_name.c_str(), option.tcp_length);
        candidates.push_back(std::move(option));
        return true;
      };

      if (!rrt_transfer_only) {
        // For ordinary approaches, include a collision-checked straight Cartesian transfer.
        ++stats.transfers;
        Group::Plan direct_plan;
        moveit::core::RobotState current(scene->getCurrentState());
        if (planCartesian(group, above, current, direct_plan, false))
          recordCandidate(std::move(direct_plan), "CARTESIAN_DIRECT");
      }

      // Also ask each configured MoveIt pipeline for an alternative. This
      // portfolio lets the TCP-length ranking compare real planner outputs.
      std::vector<double> values;
      candidate.copyJointGroupPositions(joints, values);
      const std::string original_pipeline = group.getPlanningPipelineId();
      const std::string original_planner = group.getPlannerId();
      const double original_planning_time = group.getPlanningTime();
      for (const auto& raw_trial : planner_trials_) {
        if (stats.transfers >= max_transfer_plans) break;
        const PlannerTrial trial = parsePlannerTrial(raw_trial);
        if (rrt_transfer_only) {
          std::string planner_id_lower = trial.planner_id;
          std::transform(planner_id_lower.begin(), planner_id_lower.end(), planner_id_lower.begin(),
                         [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
          if (planner_id_lower.find("rrtconnect") == std::string::npos) {
            RCLCPP_WARN(node_->get_logger(),
                        "SOLDER PAD 2 requires RRTConnect; skipping planner=%s",
                        raw_trial.c_str());
            continue;
          }
        }
        const std::string planner_name = trial.pipeline + ":" +
            (trial.planner_id.empty() ? std::string("default") : trial.planner_id);
        if (!plannerTrialAvailable(trial)) {
          if (warned_unavailable_planners_.insert(planner_name).second)
            RCLCPP_WARN(node_->get_logger(),
                        "SOLDER planner trial skipped because it is not loaded/configured: %s",
                        planner_name.c_str());
          continue;
        }
        const std::string resolved_pipeline = resolvePipelineId(trial.pipeline);
        if (resolved_pipeline != trial.pipeline) {
          const auto plugin = available_pipeline_plugins_.find(resolved_pipeline);
          RCLCPP_INFO(node_->get_logger(),
                      "SOLDER planner alias resolved: %s -> %s (plugin=%s)",
                      trial.pipeline.c_str(), resolved_pipeline.c_str(),
                      plugin == available_pipeline_plugins_.end() ? "unknown" : plugin->second.c_str());
        }
        const std::string resolved_planner_name = resolved_pipeline + ":" +
            (trial.planner_id.empty() ? std::string("default") : trial.planner_id);
        group.clearPoseTargets();
        group.setStartStateToCurrentState();
        group.setPlanningPipelineId(resolved_pipeline);
        group.setPlannerId(trial.planner_id);

        const bool target_set = trial.pose_goal
                                    ? group.setPoseTarget(pose(above))
                                    : group.setJointValueTarget(values);
        if (!target_set) {
          RCLCPP_WARN(node_->get_logger(),
                      "SOLDER cannot set goal for pipeline=%s planner=%s",
                      trial.pipeline.c_str(), trial.planner_id.c_str());
          group.clearPoseTargets();
          group.setPlanningPipelineId(original_pipeline);
          group.setPlannerId(original_planner);
          continue;
        }

        Group::Plan planner_plan;
        group.setPlanningTime(planner_timeout_seconds_);
        ++stats.transfers;
        const auto code = group.plan(planner_plan);
        group.setPlanningTime(original_planning_time);
        group.clearPoseTargets();
        group.setPlanningPipelineId(original_pipeline);
        group.setPlannerId(original_planner);
        if (code != moveit::core::MoveItErrorCode::SUCCESS) {
          RCLCPP_WARN(node_->get_logger(),
                      "SOLDER planner failed: %s code=%d (pipeline may not be loaded)",
                      resolved_planner_name.c_str(), code.val);
          continue;
        }
        recordCandidate(std::move(planner_plan), resolved_planner_name);
      }
    }
  }

  void solderPad(Group& group, const Transform& board, const Transform& hand_to_tip,
                  int component, std::size_t pad, ArmSide solderer)
  {
    const std::string object_id = "component_" + std::to_string(component);
    const Transform component_pose = worldPose(object_id);
    const auto component_objects = scene_.getObjects({object_id});
    const auto component_it = component_objects.find(object_id);
    if (component_it == component_objects.end() || component_it->second.primitives.size() != 1 ||
        component_it->second.primitives.front().type != shape_msgs::msg::SolidPrimitive::BOX ||
        component_it->second.primitives.front().dimensions.size() != 3)
      throw std::runtime_error("Pad-edge welding requires one box-shaped component: " + object_id);
    const auto& dimensions = component_it->second.primitives.front().dimensions;
    const double component_x = dimensions[shape_msgs::msg::SolidPrimitive::BOX_X];
    const double component_y = dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y];
    const Eigen::Vector3d component_reference = vector(pcb::componentOffset(component - 1));
    const Eigen::Vector3d pad_reference = vector(pcb::padOffset(component - 1, pad));
    Eigen::Vector3d pad_offset = pad_reference - component_reference;
    // Local bottom plane of the placed box, independent of world Z and PCB lift.
    const double box_height = dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z];
    if (!std::isfinite(box_height) || box_height <= 0.0)
      throw std::runtime_error("Invalid box height: " + object_id);
    pad_offset.z() = -0.5 * box_height;

    // The pad offset tells which side of the component contains this pad.
    // The weld stroke follows that side's edge, perpendicular to the offset.
    Eigen::Vector3d edge_axis_local;
    double edge_length = 0.0;
    if (std::abs(pad_offset.x()) >= std::abs(pad_offset.y())) {
      edge_axis_local = Eigen::Vector3d::UnitY();
      edge_length = component_y;
    } else {
      edge_axis_local = Eigen::Vector3d::UnitX();
      edge_length = component_x;
    }
    const double side_offset = std::hypot(pad_offset.x(), pad_offset.y());
    if (!std::isfinite(side_offset) || side_offset < 1e-6 ||
        !std::isfinite(edge_length) || edge_length <= 0.0)
      throw std::runtime_error("Cannot derive rectangular pad edge from PCB geometry");

    // Transform the geometry-relative pad center and edge axis through the
    // component's actual pose after placement. This keeps the stroke aligned
    // if the PCB/component pose changes in the planning scene.
    const Eigen::Vector3d pad_center = component_pose * pad_offset;
    const Eigen::Vector3d half_edge =
        component_pose.linear() * (0.5 * edge_length * edge_axis_local);
    std::vector<Eigen::Vector3d> pad_edge_points{
        pad_center - half_edge,
        pad_center + half_edge};

    // padOffset already includes the 1 mm local gap. Do not shift in world X.
    const double gap = std::abs(pad_offset.x()) - 0.5 * component_x;
    if (std::abs(gap - pcb::edge_gap) > 1e-8 || component_y < component_x)
      throw std::runtime_error("Unexpected rectangular component geometry, restart the PCB scene");

    RCLCPP_INFO(node_->get_logger(),
                "SOLDER PAD EDGE component=%d pad=%zu length=%.4f edge_gap_mm=%.3f tip_z_local_mm=%.3f start=(%.4f %.4f %.4f) end=(%.4f %.4f %.4f)",
                component, pad + 1, edge_length, 1000.0 * gap, 1000.0 * pad_offset.z(),
                pad_edge_points.front().x(), pad_edge_points.front().y(), pad_edge_points.front().z(),
                pad_edge_points.back().x(), pad_edge_points.back().y(), pad_edge_points.back().z());
    solderPath(group, board, hand_to_tip, component, pad, solderer,
               pad_edge_points, false, Eigen::Vector3d::Zero());
  }

  void solderCircularSeam(Group& group, const Transform& board, const Transform& hand_to_tip,
                          int component, ArmSide solderer)
  {
    const std::string object_id = "component_" + std::to_string(component);
    const auto objects = scene_.getObjects({object_id});
    const auto object = objects.find(object_id);
    if (object == objects.end() || object->second.header.frame_id != "world" ||
        object->second.primitives.size() != 1 || object->second.primitive_poses.size() != 1 ||
        object->second.primitives.front().type != shape_msgs::msg::SolidPrimitive::CYLINDER)
      throw std::runtime_error("Circular seam needs one world-frame cylinder: " + object_id);

    // Use the object's world pose as the cylinder centre, matching the pose
    // used for component placement. Treating primitive_poses.front() as the
    // world centre placed the seam below the PCB in the previous run (z=-0.007 m).
    const Transform cylinder = worldPose(object_id);
    const Eigen::Vector3d board_normal = board.linear().col(2).normalized();
    Eigen::Vector3d cylinder_axis = cylinder.linear().col(2).normalized();
    if (std::abs(cylinder_axis.dot(board_normal)) < 0.98)
      throw std::runtime_error("Circular component axis is not perpendicular to the PCB");
    if (cylinder_axis.dot(board_normal) < 0.0) cylinder_axis = -cylinder_axis;

    // Trace the round foot where it meets the PCB. The cylinder's collision
    // model supplies the centre and radius, so this follows the scene geometry.
    const double radius = object->second.primitives.front().dimensions.at(
        shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS);
    constexpr double seam_radial_offset = 0.002;  // 2 mm outside the cylinder surface
    const double path_radius = radius + seam_radial_offset;
    const Eigen::Vector3d seam_center =
        cylinder.translation() - cylinder_axis * (pcb::cylinder_height / 2.0);
    RCLCPP_INFO(node_->get_logger(),
                "SOLDER CIRCULAR GEOMETRY component_center=(%.4f %.4f %.4f) axis=(%.3f %.3f %.3f) radius=%.4f path_radius=%.4f radial_offset=%.4f seam_center=(%.4f %.4f %.4f)",
                cylinder.translation().x(), cylinder.translation().y(), cylinder.translation().z(),
                cylinder_axis.x(), cylinder_axis.y(), cylinder_axis.z(), radius, path_radius,
                seam_radial_offset,
                seam_center.x(), seam_center.y(), seam_center.z());
    Eigen::Vector3d u = board.linear().col(0);
    u -= board_normal * u.dot(board_normal);
    u.normalize();
    const Eigen::Vector3d v = board_normal.cross(u).normalized();

    constexpr int samples = 48;
    std::vector<Eigen::Vector3d> seam_points;
    seam_points.reserve(samples + 1);
    for (int i = 0; i <= samples; ++i) {
      const double angle = 2.0 * M_PI * static_cast<double>(i) / samples;
      seam_points.push_back(seam_center + path_radius * (std::cos(angle) * u + std::sin(angle) * v));
    }
    solderPath(group, board, hand_to_tip, component, 0, solderer,
               seam_points, true, seam_center);
  }

  void solderPath(Group& group, const Transform& board, const Transform& hand_to_tip,
                  int component, std::size_t pad, ArmSide solderer,
                  const std::vector<Eigen::Vector3d>& requested_points,
                  bool circular_seam, const Eigen::Vector3d& seam_center)
  {
    if (requested_points.empty()) throw std::runtime_error("Empty solder contact path");
    std::vector<Eigen::Vector3d> contact_points = requested_points;
    const Eigen::Vector3d normal = board.linear().col(2).normalized();
    GraspContacts seam_contacts(node_);
    if (circular_seam) {
      // Permit only the solder iron to touch the intended seam and PCB while
      // planning/executing this visual weld stroke. The saved ACM is restored.
      seam_contacts.allow("component_" + std::to_string(component), {"solder_tool"});
      seam_contacts.allow("pcb", {"solder_tool"});
    }

    status(circular_seam
               ? "SEARCH_CIRCULAR_SEAM " + std::to_string(component)
               : "SEARCH_PAD " + std::to_string(component) + ":" + std::to_string(pad + 1));
    auto scene = snapshot(group);
    moveit::core::RobotState start(scene->getCurrentState());
    start.update();
    if (!start.satisfiesBounds() || scene->isStateColliding(start, "", false)) {
      logContacts(scene, start, circular_seam ? "SEAM START" : "PAD START");
      throw std::runtime_error("Invalid start state at solder path search");
    }
    const std::string base_link = prefix(solderer) + "base_link";
    if (!group.getRobotModel()->getLinkModel(base_link))
      throw std::runtime_error("Missing solder arm base link: " + base_link);

    Eigen::Vector3d preferred;
    if (circular_seam) {
      preferred = start.getGlobalLinkTransform(base_link).translation() - seam_center;
      preferred -= normal * preferred.dot(normal);
      if (preferred.norm() < 1e-6) preferred = board.linear().col(0);
      preferred.normalize();

      // Start on the side facing the soldering arm; the remaining samples form
      // one complete closed circumference.
      Eigen::Vector3d first_radial = contact_points.front() - seam_center;
      first_radial -= normal * first_radial.dot(normal);
      first_radial.normalize();
      const double phase = std::atan2(normal.dot(first_radial.cross(preferred)),
                                      first_radial.dot(preferred));
      const Eigen::Matrix3d rotate =
          Eigen::AngleAxisd(phase, normal).toRotationMatrix();
      for (auto& point : contact_points)
        point = seam_center + rotate * (point - seam_center);
    } else {
      const double sign = pad == 0 ? 1.0 : -1.0;
      preferred = board.linear().transpose() *
          (contact_points.front() - start.getGlobalLinkTransform(base_link).translation());
      preferred.z() = 0.0;
      preferred.x() = sign * std::abs(preferred.x());
      if (preferred.norm() < 1e-6) preferred = Eigen::Vector3d(sign, 0, 0);
      preferred.normalize();
    }

    const Eigen::Vector3d tip_position = contact_points.front();
    RCLCPP_INFO(node_->get_logger(),
                "SOLDER %s TARGET component=%d path_points=%zu start_world=(%.4f %.4f %.4f)",
                circular_seam ? "CIRCULAR_SEAM" : "PAD", component,
                contact_points.size(), tip_position.x(), tip_position.y(), tip_position.z());

    std::vector<Eigen::Vector3d> directions;
    if (circular_seam) {
      directions.push_back(board.linear().transpose() * preferred);
    } else {
      directions.push_back(preferred);
      // Search all sides of the pad. Restricting X by pad index can exclude
      // the only reachable IK branch for the opposite pad.
      for (double azimuth_deg : {-180.0, -135.0, -90.0, -45.0,
                                  0.0, 45.0, 90.0, 135.0}) {
        const double a = azimuth_deg * M_PI / 180.0;
        const Eigen::Vector3d direction(std::cos(a), std::sin(a), 0);
        if ((direction - preferred).norm() > 1e-6) directions.push_back(direction);
      }
      std::stable_sort(directions.begin(), directions.end(), [&](const auto& a, const auto& b) {
        return a.dot(preferred) > b.dot(preferred);
      });
    }

    const bool rrt_transfer_only = !circular_seam && pad == 1;
    if (rrt_transfer_only) {
      RCLCPP_INFO(node_->get_logger(),
                  "SOLDER PAD 2 transfer requires RRTConnect; Cartesian transfer disabled");
    }

    std::vector<double> heights;
    for (double height : {0.02, std::min(clearance_, 0.04), clearance_}) {
      const bool duplicate = std::any_of(heights.begin(), heights.end(), [&](double existing) {
        return std::abs(existing - height) < 1e-6;
      });
      if (!duplicate) heights.push_back(height);
    }

    std::vector<PadPlanCandidate> candidates;
    PadSearchStats stats;
    constexpr int max_transfer_plans = 72;
    constexpr int max_pose_candidates = 269;
    const int max_poses_per_height =
        std::max(1, (max_pose_candidates + static_cast<int>(heights.size()) - 1) /
                        static_cast<int>(heights.size()));
    const int max_transfers_per_height =
        std::max(1, (max_transfer_plans + static_cast<int>(heights.size()) - 1) /
                        static_cast<int>(heights.size()));
    // Interleave tilt and roll values so the bounded search samples multiple
    // orientations before spending its pose budget on one orientation family.
    const std::array<std::pair<double, int>, 12> orientations{{
        {60.0, 0}, {45.0, 0}, {30.0, 0},
        {60.0, 90}, {45.0, 90}, {30.0, 90},
        {60.0, 180}, {45.0, 180}, {30.0, 180},
        {60.0, 270}, {45.0, 270}, {30.0, 270}}};

    for (double height : heights) {
      if (stats.transfers >= max_transfer_plans || stats.poses >= max_pose_candidates) break;
      const int transfers_at_height = stats.transfers;
      const int poses_at_height = stats.poses;
      for (const auto& orientation : orientations) {
        if (stats.transfers - transfers_at_height >= max_transfers_per_height ||
            stats.transfers >= max_transfer_plans ||
            stats.poses - poses_at_height >= max_poses_per_height ||
            stats.poses >= max_pose_candidates)
          break;
        const double tilt_deg = orientation.first;
        const int roll_deg = orientation.second;
        for (const auto& direction : directions) {
          if (stats.transfers - transfers_at_height >= max_transfers_per_height ||
              stats.transfers >= max_transfer_plans ||
              stats.poses - poses_at_height >= max_poses_per_height ||
              stats.poses >= max_pose_candidates)
            break;
          const double angle = tilt_deg * M_PI / 180.0;
          std::vector<Transform> contact_path;
          contact_path.reserve(contact_points.size());
          for (const auto& point : contact_points) {
            Eigen::Vector3d horizontal;
            if (circular_seam) {
              // The iron handle stays outside the round body; its tip axis
              // points from that outer side into the joint line.
              horizontal = seam_center - point;
              horizontal -= normal * horizontal.dot(normal);
              if (horizontal.norm() < 1e-9) continue;
              horizontal.normalize();
            } else {
              horizontal = (board.linear() * direction).normalized();
            }
            const Eigen::Vector3d across = normal.cross(horizontal).normalized();
            const Eigen::Vector3d axis =
                horizontal * std::sin(angle) - normal * std::cos(angle);
            Transform tip = Transform::Identity();
            tip.linear().col(0) = axis;
            tip.linear().col(1) = across;
            tip.linear().col(2) = axis.cross(across);
            tip.translation() = point;
            tip.linear() = tip.linear() *
                Eigen::AngleAxisd(roll_deg * M_PI / 180.0, Eigen::Vector3d::UnitX()).toRotationMatrix();
            contact_path.push_back(tip * hand_to_tip.inverse());
          }
          if (contact_path.size() != contact_points.size()) continue;
          Transform above = contact_path.front();
          above.translation() += normal * height;
          planPadApproach(group, scene, above, contact_path, hand_to_tip, candidates, stats,
                          direction, tilt_deg, roll_deg, height,
                          rrt_transfer_only);
        }
      }
    }

    RCLCPP_INFO(node_->get_logger(),
                "SOLDER PAD SEARCH poses=%d IK=%d collision_free=%d descents=%d route_attempts=%d candidates=%zu",
                stats.poses, stats.ik, stats.collision_free, stats.descents,
                stats.transfers, candidates.size());
    if (candidates.empty())
      throw std::runtime_error("No complete solder approach/contact plan; see SOLDER PAD SEARCH");

    const auto trial_mode = objective();
    const auto trial_weights = weightsFor(trial_mode);
    scoreCandidates(candidates, trial_weights);
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const auto& a, const auto& b) {
                       if (a.score != b.score) return a.score < b.score;
                       return a.tcp_length < b.tcp_length;
                     });
    const std::size_t report_count = candidates.size();
    for (std::size_t i = 0; i < report_count; ++i) {
      const auto& option = candidates[i];
      RCLCPP_INFO(node_->get_logger(),
                  "SOLDER PAD OPTION rank=%zu score=%.4f tcp_length=%.3f joint_length=%.3f duration=%.3f smoothness=%.3f planner=%s tilt=%.0f roll=%d clearance=%.3f direction=(%.3f %.3f)",
                  i + 1, option.score, option.tcp_length, option.joint_length, option.duration,
                  option.smoothness, option.planner.c_str(),
                  option.tilt_deg, option.roll_deg,
                  option.clearance, option.direction.x(), option.direction.y());
    }

    const auto& best = candidates.front();
    const Transform above = best.above;
    RCLCPP_INFO(node_->get_logger(),
                "TRIAL_PLAN mode=%s component=%d pad=%zu tcp_m=%.12g joint_rad=%.12g duration_s=%.12g smoothness=%.12g score=%.12g",
                trial_mode.c_str(), component, pad + 1, best.tcp_length, best.joint_length,
                best.duration, best.smoothness, best.score);
    publishSelectedPath(group, best, component, pad, circular_seam);
    RCLCPP_INFO(node_->get_logger(),
                "SOLDER %s SELECTED planner=%s tcp_length=%.3f score=%.4f tilt=%.0f roll=%d clearance=%.3f",
                circular_seam ? "CIRCULAR_SEAM" : "PAD",
                best.planner.c_str(), best.tcp_length, best.score,
                best.tilt_deg, best.roll_deg, best.clearance);
    status(circular_seam
               ? "APPROACH_CIRCULAR_SEAM " + std::to_string(component)
               : "APPROACH_PAD " + std::to_string(component) + ":" + std::to_string(pad + 1));
    run(group, best.transfer);
    if (!circular_seam) {
      const auto mode = weldTestProfile();
      const auto count = best.descent.trajectory_.joint_trajectory.points.size();
      RCLCPP_INFO(node_->get_logger(),
                  "UR3E_AB profile=%s pad=%zu weld_knots=%zu boundary=%zu max_tcp_step_mm=%.6f limit_mm=%.3f z_stop=1",
                  mode.c_str(), static_cast<std::size_t>(pad + 1),
                  count > best.seam_start_index ? count - best.seam_start_index : 0u,
                  static_cast<std::size_t>(best.seam_start_index),
                  best.max_weld_gap*1000,mode=="baseline" ? 1.0 : 0.5);
    }
    // Reference is the intended seam (including the configured shift), not
    // the TCP marker or the points returned by the planner. Controller actual
    // feedback is transformed through FK and the measured tool attachment.
    seam_error::Reference reference;
    reference.circular = circular_seam;
    reference.start = {contact_points.front().x(), contact_points.front().y(), contact_points.front().z()};
    reference.end = {contact_points.back().x(), contact_points.back().y(), contact_points.back().z()};
    reference.center = {seam_center.x(), seam_center.y(), seam_center.z()};
    reference.normal = {normal.x(), normal.y(), normal.z()};
    reference.radius = circular_seam ? (contact_points.front() - seam_center).norm() : 0.0;
    error_monitor_->start(group, best.descent, hand_to_tip, reference,
                          component, circular_seam ? 0 : static_cast<int>(pad + 1), best.seam_start_index);
    try {
      run(group, best.descent);
    } catch (...) {
      error_monitor_->finish(false); // Keep failed/partial execution labelled.
      throw;
    }
    error_monitor_->finish(true); // Before dwell and retreat, which are excluded.
    status(circular_seam
               ? "DWELL_CIRCULAR_SEAM " + std::to_string(component)
               : "DWELL_PAD " + std::to_string(component) + ":" + std::to_string(pad + 1));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(dwell_);
    while (std::chrono::steady_clock::now() < deadline) {
      if (!rclcpp::ok()) throw std::runtime_error("Solder dwell interrupted");
      rclcpp::sleep_for(50ms);
    }
    cartesian(group, above);
    seam_contacts.restore();
    if (circular_seam) markSeam(component, contact_points);
    else markPad(component, pad, contact_points.front());
  }

  visualization_msgs::msg::Marker planPathMarker(
      Group& group, const Group::Plan& plan, const std::string& marker_ns, int marker_id,
      float r, float g, float b, float alpha, double width)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "world";
    marker.header.stamp = node_->now();
    marker.ns = marker_ns;
    marker.id = marker_id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = width;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = alpha;

    const auto model = group.getRobotModel();
    moveit::core::RobotState start(model);
    moveit::core::robotStateMsgToRobotState(plan.start_state_, start);
    robot_trajectory::RobotTrajectory trajectory(model, group.getName());
    trajectory.setRobotTrajectoryMsg(start, plan.trajectory_);
    const std::string& tcp_link = group.getEndEffectorLink();
    for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i) {
      const Eigen::Vector3d position =
          trajectory.getWayPoint(i).getGlobalLinkTransform(tcp_link).translation();
      geometry_msgs::msg::Point point;
      point.x = position.x();
      point.y = position.y();
      point.z = position.z();
      marker.points.push_back(point);
    }
    return marker;
  }

  void publishAllMarkers()
  {
    visualization_msgs::msg::MarkerArray output = marks_;
    output.markers.insert(output.markers.end(), path_marks_.markers.begin(), path_marks_.markers.end());
    marker_pub_->publish(output);
  }

  void publishSelectedPath(Group& group, const PadPlanCandidate& selected,
                           int component, std::size_t pad, bool circular_seam)
  {
    const std::string key = "c" + std::to_string(component) +
        (circular_seam ? "_seam" : "_pad" + std::to_string(pad + 1));
    const std::string transfer_ns = "solder_selected_" + key + "_transfer";
    const std::string stroke_ns = "solder_selected_" + key + "_stroke";
    const std::set<std::string> replaced_namespaces{transfer_ns, stroke_ns};

    // Replace the previous display for this pad. Keep completed weld markers
    // and selected paths belonging to other pads visible in RViz.
    visualization_msgs::msg::MarkerArray deletions;
    std::vector<visualization_msgs::msg::Marker> retained;
    for (const auto& old_marker : path_marks_.markers) {
      if (replaced_namespaces.count(old_marker.ns)) {
        auto deletion = old_marker;
        deletion.action = visualization_msgs::msg::Marker::DELETE;
        deletions.markers.push_back(std::move(deletion));
      } else {
        retained.push_back(old_marker);
      }
    }
    path_marks_.markers = std::move(retained);

    // Show only the selected trajectory. Green is the free-space transfer;
    // orange is the descent and complete solder stroke.
    path_marks_.markers.push_back(planPathMarker(group, selected.transfer, transfer_ns,
        0, 0.05f, 0.82f, 0.28f, 1.0f, 0.005));
    path_marks_.markers.push_back(planPathMarker(group, selected.descent, stroke_ns,
        0, 1.0f, 0.38f, 0.04f, 1.0f, 0.005));

    visualization_msgs::msg::MarkerArray output = marks_;
    output.markers.insert(output.markers.end(), deletions.markers.begin(), deletions.markers.end());
    output.markers.insert(output.markers.end(), path_marks_.markers.begin(), path_marks_.markers.end());
    marker_pub_->publish(output);
  }

  void markPad(int component, std::size_t pad, const Eigen::Vector3d& at)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "world"; m.header.stamp = node_->now();
    m.ns = "soldered_pads"; m.id = 2 * (component - 1) + static_cast<int>(pad);
    m.type = visualization_msgs::msg::Marker::SPHERE; m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.pose.position.x = at.x(); m.pose.position.y = at.y(); m.pose.position.z = at.z();
    m.scale.x = 0.004; m.scale.y = 0.004; m.scale.z = 0.001;
    m.color.r = 0.1f; m.color.g = 1.0f; m.color.b = 0.2f; m.color.a = 1.0f;
    // Publish the full set so late RViz subscribers see every completed pad.
    marks_.markers.push_back(m);
    publishAllMarkers();
  }

  void markSeam(int component, const std::vector<Eigen::Vector3d>& points)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = node_->now();
    m.ns = "soldered_seams";
    m.id = component;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.003;
    m.color.r = 1.0f;
    m.color.g = 0.55f;
    m.color.b = 0.05f;
    m.color.a = 1.0f;
    for (const auto& point : points) {
      geometry_msgs::msg::Point marker_point;
      marker_point.x = point.x();
      marker_point.y = point.y();
      marker_point.z = point.z();
      m.points.push_back(marker_point);
    }
    marks_.markers.push_back(std::move(m));
    publishAllMarkers();
  }

  void status(const std::string& text)
  {
    std_msgs::msg::String msg; msg.data = text; status_pub_->publish(msg);
    RCLCPP_INFO(node_->get_logger(), "SOLDER %s", text.c_str());
  }

  bool reset_incomplete_ = false;
  bool reset_baseline_ready_ = false;
  moveit_msgs::msg::PlanningScene reset_scene_;
  std::vector<ResetTarget> reset_targets_;
  struct PendingResetGoal
  {
    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr client;
    std::shared_future<rclcpp_action::ClientGoalHandle<control_msgs::action::FollowJointTrajectory>::SharedPtr> acceptance;
  };
  std::vector<PendingResetGoal> reset_pending_goals_;
  std::unique_ptr<SolderErrorMonitor> error_monitor_;
  std::shared_ptr<DualArmInterface> robot_;
  rclcpp::Node::SharedPtr node_;
  Scene scene_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  std::string last_plan_error_;
  std::vector<std::string> planner_trials_;
  std::map<std::string, std::set<std::string>> available_planners_;
  std::map<std::string, std::string> available_pipeline_plugins_;
  std::set<std::string> warned_unavailable_planners_;
  bool planner_catalog_available_ = false;
  double planner_timeout_seconds_ = 2.0;
  double dwell_ = 1.5, clearance_ = 0.06;
  std::set<int> completed_;
  visualization_msgs::msg::MarkerArray marks_;
  visualization_msgs::msg::MarkerArray path_marks_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

SolderTask::SolderTask(std::shared_ptr<DualArmInterface> robot)
  : TaskBase(robot), impl_(std::make_unique<Impl>(std::move(robot))) {}
SolderTask::~SolderTask() = default;
bool SolderTask::execute(int component) { return impl_->execute(component); }
bool SolderTask::reset() { return impl_->reset(); }
}  // namespace ur_onrobot_mtc