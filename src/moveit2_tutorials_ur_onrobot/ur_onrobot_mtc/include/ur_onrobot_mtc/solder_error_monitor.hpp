#pragma once
#include "ur_onrobot_mtc/seam_error_geometry.hpp"
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <Eigen/Geometry>
#include <memory>

namespace ur_onrobot_mtc
{
// Observes actual controller feedback. Never sends a robot command.
class SolderErrorMonitor
{
public:
  explicit SolderErrorMonitor(rclcpp::Node::SharedPtr node);
  ~SolderErrorMonitor();
  void start(moveit::planning_interface::MoveGroupInterface& group,
             const moveit::planning_interface::MoveGroupInterface::Plan& descent_and_seam,
             const Eigen::Isometry3d& hand_to_tip,
             const seam_error::Reference& reference, int component, int pad,
             std::size_t seam_start_index);
  void finish(bool execution_succeeded);
private:
  class Impl;
  std::shared_ptr<Impl> impl_;
};
} // namespace ur_onrobot_mtc
