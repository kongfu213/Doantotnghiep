#include <rclcpp/rclcpp.hpp>
#include "ur_onrobot_mtc/pcb_geometry.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using namespace std::chrono_literals;

namespace ur_onrobot_mtc
{

class PcbSceneNode : public rclcpp::Node
{
public:
  PcbSceneNode()
  : Node("setup_pcb_scene")
  {
    show_tool_overlay_ = declare_parameter<bool>("show_tool_overlay", true);
    prepare_table_ = declare_parameter<bool>("prepare_table", false);
    frame_id_ = declare_parameter<std::string>("frame_id", "world");
    table_top_ = declare_parameter<double>("table_top", -0.003);
    pcb_x_ = declare_parameter<double>("pcb_x", 0.0);
    pcb_y_ = declare_parameter<double>("pcb_y", 0.0);

    // Raise PCB above the table for a more reachable soldering workspace.
    pcb_lift_ = declare_parameter<double>("pcb_lift", 0.10);

    rclcpp::QoS marker_qos(1);
    marker_qos.reliable().transient_local();
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/pcb_scene_markers", marker_qos);

    spawn_timer_ = create_wall_timer(750ms, [this]() {
      spawn_timer_->cancel();
      spawnScene();
    });
  }

private:
  static geometry_msgs::msg::Pose makePose(double x, double y, double z)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.w = 1.0;
    return pose;
  }

  static geometry_msgs::msg::Point makePoint(double x, double y, double z)
  {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    p.z = z;
    return p;
  }

  static geometry_msgs::msg::Pose makeVerticalToolPose(double x, double y, double z)
  {
    // Rotate the primitive's local +X axis onto the vertical Z axis.
    // The box dimensions remain length/width/height, while its long axis is Z.
    auto pose = makePose(x, y, z);
    pose.orientation.w = 0.7071067811865476;
    pose.orientation.y = 0.7071067811865476;
    return pose;
  }

  moveit_msgs::msg::CollisionObject makeBox(
      const std::string& id,
      double sx, double sy, double sz,
      double x, double y, double z) const
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = frame_id_;
    object.id = id;

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions = {sx, sy, sz};

    object.primitives.push_back(primitive);
    object.pose = makePose(x, y, z);
    object.primitive_poses.push_back(makePose(0.0, 0.0, 0.0));
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    return object;
  }

  moveit_msgs::msg::CollisionObject makeSolderTool(
      const std::string& id,
      double handle_x,
      double y) const
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = frame_id_;
    object.id = id;
    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    auto add_box = [&](double sx, double sy, double sz,
                       double x, double py, double z) {
      shape_msgs::msg::SolidPrimitive primitive;
      primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
      primitive.dimensions = {sx, sy, sz};
      object.primitives.push_back(primitive);
      object.primitive_poses.push_back(makeVerticalToolPose(x, py, z));
    };

    // Tool stands vertically: handle above, tip down along -Z.
    constexpr double handle_len = pcb::handle_length;
    constexpr double handle_w = pcb::handle_width;
    constexpr double handle_h = pcb::handle_height;
    constexpr double shaft_len = pcb::shaft_length;
    constexpr double shaft_w = pcb::shaft_width;
    constexpr double shaft_h = pcb::shaft_width;
    constexpr double tip_len = pcb::tip_length;
    constexpr double tip_w = pcb::tip_width;
    constexpr double tip_h = pcb::tip_width;

    const double shaft_z = -(0.5 * handle_len + 0.5 * shaft_len);
    const double tip_z = -(0.5 * handle_len + shaft_len + 0.5 * tip_len);

    // Keep the tip just above the table while the handle is upright.
    const double tool_center_z = table_top_ + pcb::tip_from_handle + pcb::placement_clearance;

    // Object frame is the handle centre: PICK and tip targeting use this pose.
    object.pose = makePose(handle_x, y, tool_center_z);
    add_box(handle_len, handle_w, handle_h, 0.0, 0.0, 0.0);
    add_box(shaft_len, shaft_w, shaft_h,
            0.0, 0.0, shaft_z);
    add_box(tip_len, tip_w, tip_h,
            0.0, 0.0, tip_z);

    return object;
  }

  visualization_msgs::msg::Marker makeCubeMarker(
      int id,
      const std::string& ns,
      double x, double y, double z,
      double sx, double sy, double sz,
      float r, float g, float b, float a = 1.0f) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id_;
    marker.header.stamp = now();
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = makePose(x, y, z);
    marker.scale.x = sx;
    marker.scale.y = sy;
    marker.scale.z = sz;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
    marker.lifetime = rclcpp::Duration::from_seconds(0.0);
    return marker;
  }

  visualization_msgs::msg::Marker makeCylinderMarker(
      int id,
      const std::string& ns,
      double x, double y, double z,
      double diameter, double height,
      float r, float g, float b, float a = 1.0f) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id_;
    marker.header.stamp = now();
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = makePose(x, y, z);
    marker.scale.x = diameter;
    marker.scale.y = diameter;
    marker.scale.z = height;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
    marker.lifetime = rclcpp::Duration::from_seconds(0.0);
    return marker;
  }

  visualization_msgs::msg::Marker makeLineStripMarker(
      int id,
      const std::string& ns,
      const std::vector<geometry_msgs::msg::Point>& points,
      double width,
      float r, float g, float b, float a = 1.0f) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id_;
    marker.header.stamp = now();
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = width;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
    marker.points = points;
    marker.lifetime = rclcpp::Duration::from_seconds(0.0);
    return marker;
  }

  visualization_msgs::msg::Marker makeTextMarker(
      int id,
      const std::string& ns,
      const std::string& text,
      double x, double y, double z,
      double text_height,
      float r, float g, float b, float a = 1.0f) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id_;
    marker.header.stamp = now();
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = makePose(x, y, z);
    marker.scale.z = text_height;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
    marker.text = text;
    marker.lifetime = rclcpp::Duration::from_seconds(0.0);
    return marker;
  }

  void spawnScene()
  {
    // ---------------- Physical collision geometry ----------------
    // V3: slightly larger PCB, smaller components, only 3 components.
    constexpr double pcb_sx = pcb::board_x;   // 220 mm
    constexpr double pcb_sy = pcb::board_y;   // 150 mm
    constexpr double pcb_sz = pcb::board_z;   // 5 mm

    constexpr double component_sx = pcb::component_x;  // 18 mm
    constexpr double component_sy = pcb::component_y;  // 33 mm
    constexpr double component_sz = pcb::component_z;  // 21 mm

    // Raise the complete PCB work surface.
    const double pcb_base_z = table_top_ + pcb_lift_;
    const double pcb_center_z = pcb_base_z + 0.5 * pcb_sz;
    const double pcb_top_z = pcb_base_z + pcb_sz;

    // Source components remain on the table.
    const double component_source_z =
        table_top_ + 0.5 * component_sz + pcb::placement_clearance;

    const double cylinder_source_z = table_top_ + 0.5 * pcb::cylinder_height + pcb::placement_clearance;

    // Placement target follows the lifted PCB.
    const double component_target_z =
        pcb_top_z + 0.5 * component_sz + pcb::placement_clearance;

    std::vector<moveit_msgs::msg::CollisionObject> objects;
    objects.reserve(10);
    if (!planning_scene_interface_.getAttachedObjects().empty()) {
      RCLCPP_ERROR(get_logger(), "Refusing to respawn PCB while an object is attached");
      return;
    }
    if (prepare_table_) {
      objects.push_back(makeBox("table", 1.0, 1.0, 0.10,
                               0.0, 0.0, table_top_ - 0.05));
      const auto known = planning_scene_interface_.getKnownObjectNames();
      for (const auto* id : {"stack_A", "stack_B", "stack_C", "stack_D"}) {
        if (std::find(known.begin(), known.end(), id) == known.end()) continue;
        moveit_msgs::msg::CollisionObject old;
        old.header.frame_id = frame_id_; old.id = id;
        old.operation = moveit_msgs::msg::CollisionObject::REMOVE;
        objects.push_back(old);
      }
    }

    // Keep collision fast and stable: PCB remains one flat collision box.
    objects.push_back(makeBox(
        "pcb",
        pcb_sx, pcb_sy, pcb_sz,
        pcb_x_, pcb_y_, pcb_center_z));

    // Three smaller components wait on the +X side.
    constexpr double source_x = 0.245;
    const std::array<double, 3> source_y = {-0.055, 0.000, 0.055};

    for (std::size_t i = 0; i < source_y.size(); ++i) {
      const std::string id = "component_" + std::to_string(i + 1);

      if (i == 2) {
        // Component 3 is a short cylinder with a circular face.
        moveit_msgs::msg::CollisionObject cylinder;
        cylinder.header.frame_id = frame_id_;
        cylinder.id = id;

        shape_msgs::msg::SolidPrimitive primitive;
        primitive.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
        primitive.dimensions.clear();
        primitive.dimensions.push_back(pcb::cylinder_height);
        primitive.dimensions.push_back(pcb::cylinder_diameter / 2.0);

        cylinder.primitives.push_back(primitive);
        cylinder.pose = makePose(
            source_x, source_y[i], cylinder_source_z);
        cylinder.primitive_poses.push_back(makePose(0.0, 0.0, 0.0));
        cylinder.operation = moveit_msgs::msg::CollisionObject::ADD;
        objects.push_back(cylinder);
      } else {
        // Components 1 and 2 remain rectangular boxes.
        objects.push_back(makeBox(
            id,
            component_sx, component_sy, component_sz,
            source_x, source_y[i], component_source_z));
      }
    }

    // Soldering iron lies on the table on the -X side, ready for the solder arm.
    constexpr double solder_handle_x = -0.255;
    constexpr double solder_y = -0.090;
    objects.push_back(makeSolderTool("solder_tool", solder_handle_x, solder_y));

    if (!planning_scene_interface_.applyCollisionObjects(objects)) {
      if (++failed_attempts_ < 8) {
        RCLCPP_WARN(get_logger(), "PCB scene apply failed (%d/8), retrying", failed_attempts_);
        spawn_timer_->reset();
      } else {
        RCLCPP_ERROR(get_logger(), "Failed to apply PCB scene collision objects after 8 attempts");
      }
      return;
    }

    // Apply the component colours to the actual MoveIt collision objects too.
    // This lets RViz's MoveIt PlanningScene display show the colours without
    // relying only on the separate MarkerArray overlay below.
    moveit_msgs::msg::PlanningScene color_scene;
    color_scene.is_diff = true;
    for (const auto& [id, rgb] : std::array<std::pair<std::string, std::array<float, 3>>, 3>{{
           {"component_1", {0.0f, 0.45f, 0.95f}},
           {"component_2", {0.0f, 0.45f, 0.95f}},
           {"component_3", {0.95f, 0.05f, 0.05f}}}}) {
      moveit_msgs::msg::ObjectColor color;
      color.id = id;
      color.color.r = rgb[0];
      color.color.g = rgb[1];
      color.color.b = rgb[2];
      color.color.a = 1.0f;
      color_scene.object_colors.push_back(color);
    }
    if (!planning_scene_interface_.applyPlanningScene(color_scene)) {
      RCLCPP_WARN(get_logger(), "Failed to apply component colours to MoveIt planning scene");
    }

    // ---------------- Visual-only PCB details ----------------
    // Slot centres are target coordinates, not extra collision objects.
    const auto& slots = pcb::slots;




    constexpr double pad_sz = pcb::pad_z;

    // Visual recess around each component position.
    // It is intentionally visual-only so it does not make placement collide with the PCB box.
    constexpr double recess_margin_x = 0.005;
    constexpr double recess_margin_y = 0.005;
    constexpr double recess_plate_h = 0.0006;
    constexpr double recess_lip_h = 0.0014;
    constexpr double recess_lip_w = 0.0020;

    const double visual_z = pcb_top_z + 0.0012;
    const double pad_z = pcb_top_z + pcb::pad_center_above_board;
    const double recess_plate_z = pcb_top_z + 0.00030;
    const double recess_lip_z = pcb_top_z + 0.5 * recess_lip_h;

    visualization_msgs::msg::MarkerArray markers;
    int marker_id = 0;

    // Coloured visual overlays for the source components. These markers are
    // slightly larger than the collision shapes so they remain clearly visible
    // in RViz without changing MoveIt's collision geometry.
    for (std::size_t i = 0; i < source_y.size(); ++i) {
      const int id = marker_id++;
      if (i == 2) {
        visualization_msgs::msg::Marker cylinder;
        cylinder.header.frame_id = frame_id_;
        cylinder.header.stamp = now();
        cylinder.ns = "component_visuals";
        cylinder.id = id;
        cylinder.type = visualization_msgs::msg::Marker::CYLINDER;
        cylinder.action = visualization_msgs::msg::Marker::ADD;
        cylinder.pose = makePose(source_x, source_y[i], cylinder_source_z);
        cylinder.scale.x = pcb::cylinder_diameter + 0.0002;
        cylinder.scale.y = pcb::cylinder_diameter + 0.0002;
        cylinder.scale.z = pcb::cylinder_height + 0.0002;
        cylinder.color.r = 0.95f;
        cylinder.color.g = 0.05f;
        cylinder.color.b = 0.05f;
        cylinder.color.a = 1.0f;
        cylinder.lifetime = rclcpp::Duration::from_seconds(0.0);
        markers.markers.push_back(cylinder);
      } else {
        markers.markers.push_back(makeCubeMarker(
            id, "component_visuals",
            source_x, source_y[i], component_source_z,
            component_sx + 0.0002, component_sy + 0.0002,
            component_sz + 0.0002,
            0.0f, 0.45f, 0.95f));
      }
    }

    // PCB outer silkscreen border.
    {
      const double hx = 0.5 * pcb_sx - 0.005;
      const double hy = 0.5 * pcb_sy - 0.005;
      std::vector<geometry_msgs::msg::Point> border = {
        makePoint(pcb_x_ - hx, pcb_y_ - hy, visual_z),
        makePoint(pcb_x_ + hx, pcb_y_ - hy, visual_z),
        makePoint(pcb_x_ + hx, pcb_y_ + hy, visual_z),
        makePoint(pcb_x_ - hx, pcb_y_ + hy, visual_z),
        makePoint(pcb_x_ - hx, pcb_y_ - hy, visual_z)
      };
      markers.markers.push_back(makeLineStripMarker(
          marker_id++, "pcb_silkscreen", border,
          0.0012, 0.95f, 0.95f, 0.95f));
    }

    // Mounting holes + decorative vias.
    const std::array<std::array<double, 2>, 4> mounting_holes = {{
      {{-0.098, -0.063}},
      {{ 0.098, -0.063}},
      {{ 0.098,  0.063}},
      {{-0.098,  0.063}}
    }};

    for (const auto& h : mounting_holes) {
      markers.markers.push_back(makeCylinderMarker(
          marker_id++, "pcb_holes",
          pcb_x_ + h[0], pcb_y_ + h[1], pad_z,
          0.006, 0.0010,
          0.05f, 0.05f, 0.05f));
    }

    const std::array<std::array<double, 2>, 10> vias = {{
      {{-0.085,  0.000}}, {{-0.045,  0.000}},
      {{ 0.045,  0.000}}, {{ 0.085,  0.000}},
      {{-0.080,  0.025}}, {{-0.080, -0.025}},
      {{ 0.080,  0.025}}, {{ 0.080, -0.025}},
      {{-0.020,  0.055}}, {{ 0.020,  0.055}}
    }};

    for (const auto& v : vias) {
      markers.markers.push_back(makeCylinderMarker(
          marker_id++, "pcb_vias",
          pcb_x_ + v[0], pcb_y_ + v[1], pad_z,
          0.0035, 0.0009,
          0.12f, 0.12f, 0.12f));
    }

    // Copper-ish traces.
    for (std::size_t i = 0; i < slots.size(); ++i) {
      const double slot_x = pcb_x_ + slots[i][0];
      const double slot_y = pcb_y_ + slots[i][1];
      const double pad_dx = i == 2 ? 0.011 : pcb::pad_dx;
      const double pad_left_x = slot_x - pad_dx;
      const double pad_right_x = slot_x + pad_dx;
      const double bend = (slot_y >= pcb_y_) ? 0.012 : -0.012;

      std::vector<geometry_msgs::msg::Point> left_trace = {
        makePoint(pad_left_x, slot_y, visual_z),
        makePoint(pad_left_x - 0.014, slot_y, visual_z),
        makePoint(pad_left_x - 0.014, slot_y + bend, visual_z),
        makePoint(pcb_x_ - 0.095, slot_y + bend, visual_z)
      };
      markers.markers.push_back(makeLineStripMarker(
          marker_id++, "pcb_traces", left_trace,
          0.0017, 0.90f, 0.55f, 0.08f));

      std::vector<geometry_msgs::msg::Point> right_trace = {
        makePoint(pad_right_x, slot_y, visual_z),
        makePoint(pad_right_x + 0.014, slot_y, visual_z),
        makePoint(pad_right_x + 0.014, slot_y - bend, visual_z),
        makePoint(pcb_x_ + 0.095, slot_y - bend, visual_z)
      };
      markers.markers.push_back(makeLineStripMarker(
          marker_id++, "pcb_traces", right_trace,
          0.0017, 0.90f, 0.55f, 0.08f));
    }

    // Pads + recessed-looking slot + footprint + labels.
    for (std::size_t i = 0; i < slots.size(); ++i) {
      const double slot_x = pcb_x_ + slots[i][0];
      const double slot_y = pcb_y_ + slots[i][1];
      const double pad_dx = i == 2 ? 0.011 : pcb::pad_dx;
      const double pad_sx = i == 2 ? 0.006 : pcb::pad_x;
      const double pad_sy = i == 2 ? 0.005 : pcb::pad_y;
      const double footprint_x = i == 2 ? 0.012 : component_sx;
      const double footprint_y = i == 2 ? 0.022 : component_sy;
      const double pocket_sx = footprint_x + 2.0 * recess_margin_x;
      const double pocket_sy = footprint_y + 2.0 * recess_margin_y;

      // Dark centre plate gives a visually recessed area in RViz.
      markers.markers.push_back(makeCubeMarker(
          marker_id++, "pcb_recess",
          slot_x, slot_y, recess_plate_z,
          pocket_sx, pocket_sy, recess_plate_h,
          0.05f, 0.10f, 0.08f));

      // Thin raised lip around the pocket makes the centre easier to identify.
      markers.markers.push_back(makeCubeMarker(
          marker_id++, "pcb_recess_lip",
          slot_x, slot_y + 0.5 * pocket_sy,
          recess_lip_z,
          pocket_sx + 2.0 * recess_lip_w, recess_lip_w, recess_lip_h,
          0.16f, 0.32f, 0.22f));
      markers.markers.push_back(makeCubeMarker(
          marker_id++, "pcb_recess_lip",
          slot_x, slot_y - 0.5 * pocket_sy,
          recess_lip_z,
          pocket_sx + 2.0 * recess_lip_w, recess_lip_w, recess_lip_h,
          0.16f, 0.32f, 0.22f));
      markers.markers.push_back(makeCubeMarker(
          marker_id++, "pcb_recess_lip",
          slot_x + 0.5 * pocket_sx, slot_y,
          recess_lip_z,
          recess_lip_w, pocket_sy, recess_lip_h,
          0.16f, 0.32f, 0.22f));
      markers.markers.push_back(makeCubeMarker(
          marker_id++, "pcb_recess_lip",
          slot_x - 0.5 * pocket_sx, slot_y,
          recess_lip_z,
          recess_lip_w, pocket_sy, recess_lip_h,
          0.16f, 0.32f, 0.22f));

      for (int pad = 0; pad < 2; ++pad) {
        const double sign = (pad == 0) ? -1.0 : 1.0;
        markers.markers.push_back(makeCubeMarker(
            marker_id++, "pcb_pads",
            slot_x + sign * pad_dx, slot_y,
            i == 2 ? pad_z : pcb_top_z + 0.5 * pcb::placement_clearance,
            pad_sx, pad_sy, i == 2 ? pad_sz : pcb::placement_clearance,
            1.0f, 0.65f, 0.05f));
      }

      const double hx = 0.5 * footprint_x + 0.003;
      const double hy = 0.5 * footprint_y + 0.003;
      std::vector<geometry_msgs::msg::Point> footprint = {
        makePoint(slot_x - hx, slot_y - hy, visual_z),
        makePoint(slot_x + hx, slot_y - hy, visual_z),
        makePoint(slot_x + hx, slot_y + hy, visual_z),
        makePoint(slot_x - hx, slot_y + hy, visual_z),
        makePoint(slot_x - hx, slot_y - hy, visual_z)
      };
      markers.markers.push_back(makeLineStripMarker(
          marker_id++, "pcb_footprints", footprint,
          0.0010, 0.95f, 0.95f, 0.95f));

      markers.markers.push_back(makeTextMarker(
          marker_id++, "pcb_slot_labels",
          "U" + std::to_string(i + 1),
          slot_x, slot_y + 0.019, pcb_top_z + 0.004,
          0.008, 0.95f, 0.95f, 0.95f));

      RCLCPP_INFO(
          get_logger(),
          "slot_%zu target=(%.4f %.4f %.4f), pads=(%.4f %.4f)/(%.4f %.4f)",
          i + 1,
          slot_x, slot_y, i == 2 ? pcb_center_z + pcb::componentOffset(i)[2] : component_target_z,
          slot_x - pad_dx, slot_y,
          slot_x + pad_dx, slot_y);
    }

    // Labels for the three source components.
    for (std::size_t i = 0; i < source_y.size(); ++i) {
      markers.markers.push_back(makeTextMarker(
          marker_id++, "component_labels",
          "C" + std::to_string(i + 1),
          source_x, source_y[i] + 0.018, table_top_ + 0.022,
          0.008, 0.95f, 0.95f, 0.95f));
    }

    // Board text.
    markers.markers.push_back(makeTextMarker(
        marker_id++, "pcb_labels", "UR3e DUAL SOLDER DEMO",
        pcb_x_, pcb_y_ - 0.067, pcb_top_z + 0.004,
        0.0075, 0.95f, 0.95f, 0.95f));

    // Orientation marker near +X,+Y corner.
    markers.markers.push_back(makeCubeMarker(
        marker_id++, "pcb_orientation",
        pcb_x_ + 0.097, pcb_y_ + 0.062, pad_z,
        0.006, 0.006, 0.001,
        0.95f, 0.95f, 0.95f));

    if (show_tool_overlay_) {
    // Visual colouring for the upright soldering iron. Collision object remains solder_tool.
    const double tool_center_z = table_top_ + pcb::tip_from_handle + pcb::placement_clearance;
    constexpr double handle_len = pcb::handle_length;
    constexpr double handle_w = pcb::handle_width;
    constexpr double handle_h = pcb::handle_height;
    constexpr double shaft_len = pcb::shaft_length;
    constexpr double shaft_w = pcb::shaft_width;
    constexpr double shaft_h = pcb::shaft_width;
    constexpr double tip_len = pcb::tip_length;
    constexpr double tip_w = pcb::tip_width;
    constexpr double tip_h = pcb::tip_width;
    const double shaft_z = tool_center_z - 0.5 * handle_len - 0.5 * shaft_len;
    const double tip_z = tool_center_z - 0.5 * handle_len - shaft_len - 0.5 * tip_len;

    markers.markers.push_back(makeCubeMarker(
        marker_id++, "solder_tool_visual",
        solder_handle_x, solder_y, tool_center_z,
        handle_h, handle_w, handle_len,
        0.08f, 0.12f, 0.16f));
    markers.markers.push_back(makeCubeMarker(
        marker_id++, "solder_tool_visual",
        solder_handle_x, solder_y, shaft_z,
        shaft_h, shaft_w, shaft_len,
        0.55f, 0.55f, 0.58f));
    markers.markers.push_back(makeCubeMarker(
        marker_id++, "solder_tool_visual",
        solder_handle_x, solder_y, tip_z,
        tip_h, tip_w, tip_len,
        0.28f, 0.28f, 0.30f));
    markers.markers.push_back(makeTextMarker(
        marker_id++, "solder_tool_label", "SOLDER TOOL",
        solder_handle_x, solder_y - 0.025, table_top_ + 0.015,
        0.008, 0.95f, 0.95f, 0.95f));

    }
    // Clear stale decorative markers from an earlier static-scene run.
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.insert(markers.markers.begin(), clear);
    marker_pub_->publish(markers);

    RCLCPP_INFO(get_logger(), "==========================================");
    RCLCPP_INFO(get_logger(), " PCB SOLDER SCENE V3 READY");
    RCLCPP_INFO(get_logger(), " PCB: 220 x 150 x 5 mm");
    RCLCPP_INFO(get_logger(), " PCB lift above table: %.3f m", pcb_lift_);
    RCLCPP_INFO(get_logger(), " PCB bottom Z: %.4f m", pcb_base_z);
    RCLCPP_INFO(get_logger(), " PCB top Z: %.4f m", pcb_top_z);
    RCLCPP_INFO(get_logger(), " Components 1-2: BOX 12 x 22 x 14 mm (sea blue)");
    RCLCPP_INFO(get_logger(), " Component 3: CYLINDER diameter 22 mm x height 14 mm (red)");
    RCLCPP_INFO(get_logger(), " Collision: PCB + 3 movable components + solder_tool");
    RCLCPP_INFO(get_logger(), " Visual: recessed-looking slots, pads, traces, vias, labels");
    RCLCPP_INFO(get_logger(), " Marker topic: /pcb_scene_markers");
    RCLCPP_INFO(get_logger(), " Mapping: component_1..3 -> slot_1..3");
    RCLCPP_INFO(get_logger(), "==========================================");
  }

  int failed_attempts_{0};
  bool show_tool_overlay_{true};
  bool prepare_table_{false};
  std::string frame_id_;
  double table_top_{-0.003};
  double pcb_x_{0.0};
  double pcb_y_{0.0};
  double pcb_lift_{0.10};

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr spawn_timer_;
};

}  // namespace ur_onrobot_mtc

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ur_onrobot_mtc::PcbSceneNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}