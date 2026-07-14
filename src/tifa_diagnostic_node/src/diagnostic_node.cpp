/**
 * @file diagnostic_node.cpp
 * @brief TIFA Diagnostic Node — monitors robot boot and publishes readiness
 *        status as JSON to /tifa/ws_out.
 *
 * State machine:
 *
 *   INIT ──(grace period elapsed)──► CHECKING ──(all topics OK)──► READY
 *                                          │
 *                                          └──(timeout / topic fail)──► FAILED
 *                                                                          │
 *                                                          (publishes ERROR + restarts service)
 *
 * The node is purely passive: it only subscribes and publishes.
 * It does NOT call any lifecycle services or modify other nodes.
 */

#include "tifa_diagnostic_node/diagnostic_node.hpp"

#include <cstdlib>   // std::system
#include <sstream>
#include <iomanip>

namespace tifa_diagnostic
{

// ─────────────────────────────────────────────────────────────────────────────
// Constructor
// ─────────────────────────────────────────────────────────────────────────────
DiagnosticNode::DiagnosticNode(const rclcpp::NodeOptions & options)
: Node("tifa_diagnostic_node", options)
{
  // Tambah declare parameter
  this->declare_parameter<std::string>("mode", "navigation");
  mode_ = this->get_parameter("mode").as_string();

  RCLCPP_INFO(get_logger(),
    "[TIFA DIAG] Mode: %s", mode_.c_str());

  // Set requirement berdasarkan mode
  if (mode_ == "mapping") {
    require_amcl_ = false;  // AMCL tidak jalan saat mapping
    require_map_  = false;  // Map belum ada, sedang dibangun
    require_odom_ = true;   // Odom tetap diperlukan
    
    RCLCPP_INFO(get_logger(),
      "[TIFA DIAG] Mapping mode: only checking /odometry/filtered");
  } else {
    require_amcl_ = true;
    require_map_  = true;
    require_odom_ = true;
    
    RCLCPP_INFO(get_logger(),
      "[TIFA DIAG] Navigation mode: checking /map + /amcl_pose + /odometry/filtered");
  }
  // ── Declare & get parameters ───────────────────────────────────────────────
  this->declare_parameter<std::string>("robot_id",           "TFRB1");
  this->declare_parameter<std::string>("ui_id",              "TFUI1");
  this->declare_parameter<int>        ("grace_period_sec",   10);
  this->declare_parameter<int>        ("global_timeout_sec", 60);
  this->declare_parameter<double>     ("odom_timeout_sec",   3.0);

  robot_id_           = this->get_parameter("robot_id").as_string();
  ui_id_              = this->get_parameter("ui_id").as_string();
  grace_period_sec_   = this->get_parameter("grace_period_sec").as_int();
  global_timeout_sec_ = this->get_parameter("global_timeout_sec").as_int();
  odom_timeout_sec_   = this->get_parameter("odom_timeout_sec").as_double();

  RCLCPP_INFO(get_logger(),
    "[TIFA DIAG] Starting — robot_id=%s, ui_id=%s, grace=%ds, timeout=%ds",
    robot_id_.c_str(), ui_id_.c_str(), grace_period_sec_, global_timeout_sec_);

  // ── Publisher ──────────────────────────────────────────────────────────────
  ws_out_pub_ = this->create_publisher<std_msgs::msg::String>("/tifa/ws_out", 10);

  // ── Subscribers (QoS: best-effort, keep-last 1 is fine for monitoring) ─────
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", qos,
    [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { onMap(msg); });

  amcl_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/amcl_pose", qos,
    [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) { onAmclPose(msg); });

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered", qos,
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdometry(msg); });

  // ── Record start time ──────────────────────────────────────────────────────
  node_start_time_ = this->now();

  // ── Initialise time trackers to "never" (epoch) ───────────────────────────
  last_amcl_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  last_odom_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

  // ── Evaluation timer — fires every 1 second ────────────────────────────────
  eval_timer_ = this->create_wall_timer(
    std::chrono::seconds(1),
    [this]() { onEvalTimer(); });

  // Publish initial INITIALIZING status
  publishInit("System boot started. Waiting for grace period.");
}

// ─────────────────────────────────────────────────────────────────────────────
// Subscription callbacks  (just record arrival; no logic here)
// ─────────────────────────────────────────────────────────────────────────────

void DiagnosticNode::onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr /*msg*/)
{
  if (!map_received_) {
    RCLCPP_INFO(get_logger(), "[TIFA DIAG] /map received for the first time.");
    map_received_ = true;
  }
}

void DiagnosticNode::onAmclPose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr /*msg*/)
{
  if (!amcl_received_) {
    RCLCPP_INFO(get_logger(), "[TIFA DIAG] /amcl_pose received for the first time.");
    amcl_received_ = true;
  }
  last_amcl_time_ = this->now();
}

void DiagnosticNode::onOdometry(const nav_msgs::msg::Odometry::SharedPtr /*msg*/)
{
  if (!odom_received_) {
    RCLCPP_INFO(get_logger(), "[TIFA DIAG] /odometry/filtered received for the first time.");
    odom_received_ = true;
  }
  last_odom_time_ = this->now();
  odom_stale_cycles_ = 0;  // reset debounce counter on fresh data
}

// ─────────────────────────────────────────────────────────────────────────────
// Main evaluation timer  (runs every 1 s)
// ─────────────────────────────────────────────────────────────────────────────
void DiagnosticNode::onEvalTimer()
{
  const double elapsed = elapsedSec();

  // ── Nothing to do once we have reached a terminal state ───────────────────
  if (state_ == DiagState::READY) {
    // Lightweight monitoring: only check for odom freeze after READY
    // (we stay in READY; no reset is triggered from here)
    if (odom_received_) {
      double odom_age = (this->now() - last_odom_time_).seconds();
      if (odom_age > odom_timeout_sec_) {
        RCLCPP_WARN(get_logger(),
          "[TIFA DIAG] /odometry/filtered stale for %.1f s (monitoring only, no reset).",
          odom_age);
      }
    }
    return;
  }

  if (state_ == DiagState::FAILED) {
    return;  // terminal — nothing more to evaluate
  }

  // ── INIT: wait for grace period ────────────────────────────────────────────
  if (state_ == DiagState::INIT) {
    RCLCPP_INFO(get_logger(),
      "[TIFA DIAG] INIT — elapsed %.1f s / grace %d s", elapsed, grace_period_sec_);
    if (elapsed >= static_cast<double>(grace_period_sec_)) {
      transitionToChecking();
    }
    return;
  }

  // ── CHECKING: evaluate all readiness conditions ────────────────────────────
  // (we are now past the grace period)

  // 1) Global timeout guard
  if (elapsed >= static_cast<double>(global_timeout_sec_)) {
    // Build a descriptive reason from what is still missing
    std::string reason;
    if (!map_received_)   reason += "No /map received. ";
    if (!amcl_received_)  reason += "No /amcl_pose received. ";
    if (!odom_received_)  reason += "No /odometry/filtered received. ";
    if (reason.empty())   reason = "System did not reach READY within timeout.";

    transitionToFailed("Global timeout (" +
      std::to_string(global_timeout_sec_) + " s). " + reason);
    return;
  }

  // 2) Evaluate odom staleness with debounce
  if (odom_received_) {
    double odom_age = (this->now() - last_odom_time_).seconds();
    if (odom_age > odom_timeout_sec_) {
      odom_stale_cycles_++;
      RCLCPP_WARN(get_logger(),
        "[TIFA DIAG] /odometry/filtered stale for %.1f s (debounce %d/%d)",
        odom_age, odom_stale_cycles_, kDebounceFailCycles);
    }
    // Note: odom_stale_cycles_ is reset to 0 in onOdometry()
  }

  // 3) Hard-fail: odom was seen but is now consistently stale
  if (odom_received_ && odom_stale_cycles_ >= kDebounceFailCycles) {
    transitionToFailed(
      "/odometry/filtered stopped updating for >" +
      std::to_string(static_cast<int>(odom_timeout_sec_)) + " s.");
    return;
  }


  // 4) READY check: sesuai mode
  const bool map_ok  = !require_map_  || map_received_;
  const bool amcl_ok = !require_amcl_ || (
    amcl_received_ &&
    ((this->now() - last_amcl_time_).seconds() < 5.0)
  );
  const bool odom_ok = !require_odom_ || (
    odom_received_ && (odom_stale_cycles_ == 0)
  );

  RCLCPP_INFO(get_logger(),
    "[TIFA DIAG] CHECKING (%.1f s) — map:%s  amcl:%s  odom:%s  [mode:%s]",
    elapsed,
    require_map_  ? (map_ok  ? "OK" : "WAIT") : "SKIP",
    require_amcl_ ? (amcl_ok ? "OK" : "WAIT") : "SKIP",
    require_odom_ ? (odom_ok ? "OK" : "WAIT") : "SKIP",
    mode_.c_str());

  if (map_ok && amcl_ok && odom_ok) {
    transitionToReady();
  } else {
    // Republish INITIALIZING so the UI stays updated
    publishInit("Checking system topics… elapsed " +
      std::to_string(static_cast<int>(elapsed)) + " s.");
  }
}

// ─────────────────────────────────────────────────────────────────────────────
// State transitions
// ─────────────────────────────────────────────────────────────────────────────

void DiagnosticNode::transitionToChecking()
{
  RCLCPP_INFO(get_logger(), "[TIFA DIAG] → CHECKING");
  state_ = DiagState::CHECKING;
  publishInit("Grace period elapsed. Checking system readiness.");
}

void DiagnosticNode::transitionToReady()
{
  RCLCPP_INFO(get_logger(), "[TIFA DIAG] → READY");
  state_ = DiagState::READY;
  publishReady();
}

void DiagnosticNode::transitionToFailed(const std::string & reason)
{
  RCLCPP_ERROR(get_logger(), "[TIFA DIAG] → FAILED: %s", reason.c_str());
  state_ = DiagState::FAILED;
  publishError(reason);

  rclcpp::sleep_for(std::chrono::seconds(2));

  // ✅ Restart service sesuai mode
  std::string service_name = (mode_ == "mapping") 
    ? "tifa-mapping.service" 
    : "tifa.service";

  RCLCPP_WARN(get_logger(),
    "[TIFA DIAG] Restarting %s...", service_name.c_str());

  std::string cmd = "sudo /usr/bin/systemctl restart " + service_name;
  int ret = std::system(cmd.c_str());

  if (ret != 0) {
    RCLCPP_ERROR(get_logger(),
      "[TIFA DIAG] Failed to restart %s", service_name.c_str());
  }
}



// ─────────────────────────────────────────────────────────────────────────────
// JSON builders  (hand-rolled to avoid external dependencies)
// ─────────────────────────────────────────────────────────────────────────────

// std::string DiagnosticNode::buildInitJson(const std::string & status,
//                                           const std::string & init_message) const
// {
//   // Determine top-level "code" field
//   const std::string code = (status == "READY") ? "READY" : "INIT";

//   std::ostringstream oss;
//   oss << "{"
//       << "\"code\":\"" << code << "\","
//       << "\"data\":{"
//         << "\"robot_id\":\""    << robot_id_    << "\","
//         << "\"ui_id\":\""       << ui_id_       << "\","
//         << "\"status\":\""      << status       << "\","
//         << "\"init_message\":\"" << init_message << "\""
//       << "}"
//       << "}";
//   return oss.str();
// }

// std::string DiagnosticNode::buildErrorJson(const std::string & error_message) const
// {
//   std::ostringstream oss;
//   oss << "{"
//       << "\"code\":\"ERROR\","
//       << "\"data\":{"
//         << "\"robot_id\":\""     << robot_id_                    << "\","
//         << "\"ui_id\":\""        << ui_id_                       << "\","
//         << "\"error_code\":\""   << "SYSTEM_BOOT_FAIL"           << "\","
//         << "\"error_message\":\"" << error_message               << "\","
//         << "\"severity\":\""     << "CRITICAL"                   << "\""
//       << "}"
//       << "}";
//   return oss.str();
// }

// ─────────────────────────────────────────────────────────────────────────────
// Utility
// ─────────────────────────────────────────────────────────────────────────────

double DiagnosticNode::elapsedSec() const
{
  return (this->now() - node_start_time_).seconds();
}


void DiagnosticNode::publishChecking(
    double elapsed, bool map_ok, bool amcl_ok, bool odom_ok)
{
  // Buat pesan yang informatif tentang apa yang masih ditunggu
  std::string waiting_for;
  if (!map_ok)  waiting_for += "map ";
  if (!amcl_ok) waiting_for += "amcl ";
  if (!odom_ok) waiting_for += "odom ";

  std::ostringstream init_message;
  init_message << "Checking system readiness ("
               << static_cast<int>(elapsed)
               << "s) — waiting for: "
               << (waiting_for.empty() ? "none" : waiting_for);

  std::ostringstream oss;
  oss << "{"
      << "\"code\":\"INIT\","
      << "\"data\":{"
        << "\"robot_id\":\""     << robot_id_            << "\","
        << "\"ui_id\":\""        << ui_id_               << "\","
        << "\"status\":\"INITIALIZING\","
        << "\"init_message\":\"" << init_message.str()   << "\""
      << "}"
      << "}";

  auto msg = std_msgs::msg::String{};
  msg.data = oss.str();
  ws_out_pub_->publish(msg);
}

void DiagnosticNode::publishReady()
{
  std::ostringstream oss;
  oss << "{"
      << "\"code\":\"INIT\","
      << "\"data\":{"
        << "\"robot_id\":\""     << robot_id_                                      << "\","
        << "\"ui_id\":\""        << ui_id_                                         << "\","
        << "\"status\":\"READY\","
        << "\"init_message\":\"" << "All systems operational. Robot is ready."     << "\""
      << "}"
      << "}";

  auto msg = std_msgs::msg::String{};
  msg.data = oss.str();
  ws_out_pub_->publish(msg);

  RCLCPP_INFO(get_logger(), "[TIFA DIAG] READY status published to websocket.");
}


void DiagnosticNode::publishInit(const std::string & message)
{
  std::ostringstream oss;
  oss << "{"
      << "\"code\":\"INIT\","
      << "\"data\":{"
        << "\"robot_id\":\""    << robot_id_ << "\","
        << "\"ui_id\":\""       << ui_id_    << "\","
        << "\"status\":\"INITIALIZING\","
        << "\"init_message\":\"" << message  << "\""
      << "}"
      << "}";

  auto msg = std_msgs::msg::String{};
  msg.data = oss.str();
  ws_out_pub_->publish(msg);
}


void DiagnosticNode::publishError(const std::string & error_message)
{
  std::ostringstream oss;
  oss << "{"
      << "\"code\":\"INIT\","
      << "\"data\":{"
        << "\"robot_id\":\""     << robot_id_     << "\","
        << "\"ui_id\":\""        << ui_id_        << "\","
        << "\"status\":\"FAILED\","
        << "\"init_message\":\"" << error_message << "\""
      << "}"
      << "}";

  auto msg = std_msgs::msg::String{};
  msg.data = oss.str();
  ws_out_pub_->publish(msg);
}


}  // namespace tifa_diagnostic

// ─────────────────────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tifa_diagnostic::DiagnosticNode>());
  rclcpp::shutdown();
  return 0;
}
