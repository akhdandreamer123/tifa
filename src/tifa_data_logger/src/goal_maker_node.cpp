// goal_marker_node.cpp
// ============================================================
// TIFA Goal Marker Publisher (C++) — map: TEL-U_COFFEE_FIX
// Publish MarkerArray (latched) untuk visualisasi di Foxglove.
//
// Per goal: 3 marker
//   1. CYLINDER  — posisi goal
//   2. TEXT      — label nama
//   3. ARROW     — orientasi yaw (verifikasi arah hadap robot di goal)
//
// Topic : /goal_markers  (visualization_msgs/MarkerArray, TRANSIENT_LOCAL)
// Frame : map
//
// Run   : ros2 run tifa_goal_markers goal_marker_node
// ============================================================

#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

struct GoalPoint
{
  std::string name;
  double x;
  double y;
  double yaw;
  bool is_special;  // Home/Charging → warna beda
};

class GoalMarkerNode : public rclcpp::Node
{
public:
  GoalMarkerNode()
  : Node("goal_marker_node")
  {
    // ── Koordinat map TEL-U_COFFEE_FIX (6/16/2026) ──────────
    goals_ = {
      {"Charging",  0.00,  0.00,  0.00, true},
      {"Home",      0.00,  0.00,  0.00, true},
      {"Table_1",   0.90, -0.62, -0.61, false},
      {"Table_2",  -0.17, -2.97, -2.24, false},
      {"Table_3",  -0.00, -3.28, -1.13, false},
      {"Table_4",   1.87, -3.21,  0.53, false},
      {"Table_5",   2.30, -3.99, -1.74, false},
      {"Table_6",   3.80, -4.49,  0.43, false},
      {"Table_7",   3.54, -4.85, -1.46, false},
      {"Table_8",   5.56, -5.55,  0.90, false},
      {"Table_9",   5.39, -6.43, -1.74, false},
      {"Table_10",  6.21, -7.48, -1.23, false},
      {"Table_11",  6.32, -6.48, -0.66, false},
      {"Table_12",  7.58, -5.50,  0.49, false},
    };

    // Latched supaya Foxglove yang connect belakangan tetap dapat
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
    pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/goal_markers", qos);

    publish_markers();
    RCLCPP_INFO(get_logger(),
      "%zu goal markers published (latched) — frame: map",
      goals_.size());
  }

private:
  void publish_markers()
  {
    visualization_msgs::msg::MarkerArray arr;
    const auto stamp = now();
    int id = 0;

    for (const auto & g : goals_) {
      // ── 1. Cylinder posisi ─────────────────────────────────
      visualization_msgs::msg::Marker c;
      c.header.frame_id = "map";
      c.header.stamp = stamp;
      c.ns = "goals";
      c.id = id++;
      c.type = visualization_msgs::msg::Marker::CYLINDER;
      c.action = visualization_msgs::msg::Marker::ADD;
      c.pose.position.x = g.x;
      c.pose.position.y = g.y;
      c.pose.position.z = 0.05;
      c.pose.orientation.w = 1.0;
      c.scale.x = 0.30;
      c.scale.y = 0.30;
      c.scale.z = 0.10;
      if (g.is_special) {          // Home/Charging: hijau
        c.color.r = 0.1f; c.color.g = 0.8f; c.color.b = 0.2f;
      } else {                     // Table: biru
        c.color.r = 0.1f; c.color.g = 0.5f; c.color.b = 1.0f;
      }
      c.color.a = 0.9f;
      arr.markers.push_back(c);

      // ── 2. Label teks ──────────────────────────────────────
      visualization_msgs::msg::Marker t;
      t.header.frame_id = "map";
      t.header.stamp = stamp;
      t.ns = "labels";
      t.id = id++;
      t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      t.action = visualization_msgs::msg::Marker::ADD;
      t.pose.position.x = g.x;
      t.pose.position.y = g.y;
      t.pose.position.z = 0.45;
      t.pose.orientation.w = 1.0;
      t.scale.z = 0.22;            // tinggi teks (m)
      t.color.r = 1.0f; t.color.g = 1.0f; t.color.b = 1.0f;
      t.color.a = 1.0f;
      t.text = g.name;
      arr.markers.push_back(t);

      // ── 3. Arrow yaw (arah hadap robot saat sampai goal) ──
      visualization_msgs::msg::Marker a;
      a.header.frame_id = "map";
      a.header.stamp = stamp;
      a.ns = "yaw";
      a.id = id++;
      a.type = visualization_msgs::msg::Marker::ARROW;
      a.action = visualization_msgs::msg::Marker::ADD;
      a.pose.position.x = g.x;
      a.pose.position.y = g.y;
      a.pose.position.z = 0.10;
      // yaw → quaternion (roll=pitch=0)
      a.pose.orientation.z = std::sin(g.yaw / 2.0);
      a.pose.orientation.w = std::cos(g.yaw / 2.0);
      a.scale.x = 0.35;   // panjang
      a.scale.y = 0.05;   // lebar shaft
      a.scale.z = 0.05;   // tinggi shaft
      a.color.r = 1.0f; a.color.g = 0.6f; a.color.b = 0.0f;
      a.color.a = 0.9f;
      arr.markers.push_back(a);
    }

    pub_->publish(arr);
  }

  std::vector<GoalPoint> goals_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoalMarkerNode>());  // keep-alive: latched
  rclcpp::shutdown();
  return 0;
}