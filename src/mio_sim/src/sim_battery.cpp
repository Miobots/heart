// The simulated battery (SIM.H5). Sim only: it stands in for the ADC driver the robot will have, and
// publishes what that driver will publish — sensor_msgs/BatteryState on /battery_state, current
// positive while charging (the docking server's "is charging" test reads exactly that).
//
// It drains with distance travelled and with time, and charges only while the robot stands on the
// dock's contacts. Where the robot is comes from Gazebo itself (/mio_sim/ground_truth, the model's
// pose in the world), not from odometry or AMCL: the contacts are physical, so a robot that
// only believes it is docked does not charge.
//
// `ros2 param set /sim_battery level 21.0` sets the level (percent) for a test. The parameter is
// only an input: the live level is /battery_state's percentage.
#include <algorithm>
#include <cmath>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <yaml-cpp/yaml.h>

using sensor_msgs::msg::BatteryState;

class SimBattery : public rclcpp::Node
{
public:
  SimBattery()
  : Node("sim_battery")
  {
    level_ = declare_parameter("level", 80.0);
    per_metre_ = declare_parameter("drain_per_metre", 0.05);    // % per metre driven
    per_second_ = declare_parameter("drain_per_second", 0.002);  // % per second, always
    charge_per_second_ = declare_parameter("charge_per_second", 0.05);
    // The contact zone is centred on the first dock of docks_file (mio_docking's dock database, the
    // docking server's own), not on the mio_dock model in the .sdf: move the dock in one, move it in
    // the other, or the robot docks where it cannot charge.
    contact_radius_ = declare_parameter("contact_radius", 0.08);  // m from the docked pose
    contact_yaw_ = declare_parameter("contact_yaw_tolerance", 0.35);  // rad
    // 4S Li-ion (HARDWARE.md 11.4): 3.0 V a cell empty, 4.2 V full. Linear in the level: a stand-in.
    empty_v_ = declare_parameter("empty_voltage", 12.0);
    full_v_ = declare_parameter("full_voltage", 16.8);
    charge_current_ = declare_parameter("charge_current", 1.5);  // A, into the pack
    trickle_current_ = declare_parameter("trickle_current", 0.2);  // A, full and still docked
    draw_current_ = declare_parameter("draw_current", 0.8);  // A, out of the pack

    const auto docks_file = declare_parameter("docks_file", std::string());
    load_dock(docks_file);

    params_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & ps) {
      for (const auto & p : ps) {
        const auto & n = p.get_name();
        if (n == "level") {level_ = std::clamp(p.as_double(), 0.0, 100.0);}
        if (n == "drain_per_metre") {per_metre_ = p.as_double();}
        if (n == "drain_per_second") {per_second_ = p.as_double();}
        if (n == "charge_per_second") {charge_per_second_ = p.as_double();}
      }
      rcl_interfaces::msg::SetParametersResult ok;
      ok.successful = true;
      return ok;
    });

    publisher_ = create_publisher<BatteryState>("battery_state", 10);
    pose_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/mio_sim/ground_truth", rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::PoseStamped & msg) {on_pose(msg.pose);});
    // Sim time: the battery runs at the simulation's pace, like everything else in it.
    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(500), [this] {tick();});
  }

private:
  void load_dock(const std::string & file)
  {
    if (file.empty()) {
      RCLCPP_WARN(get_logger(), "no docks_file: this world has no dock, the battery never charges");
      return;
    }
    try {
      // The first dock in the docking server's own database: one source for where the dock is.
      const auto docks = YAML::LoadFile(file)["docks"];
      if (!docks || docks.size() == 0) {throw std::runtime_error("no docks in it");}
      const auto pose = docks.begin()->second["pose"];
      dock_x_ = pose[0].as<double>();
      dock_y_ = pose[1].as<double>();
      dock_yaw_ = pose[2].as<double>();
      has_dock_ = true;
      RCLCPP_INFO(
        get_logger(), "contacts at (%.2f, %.2f, %.2f) within %.2f m", dock_x_, dock_y_, dock_yaw_,
        contact_radius_);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "no dock read from %s (%s): never charges", file.c_str(), e.what());
    }
  }

  void on_pose(const geometry_msgs::msg::Pose & p)
  {
    const double x = p.position.x, y = p.position.y;
    const auto & q = p.orientation;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    if (seen_) {
      const double step = std::hypot(x - x_, y - y_);
      if (step < 0.5) {travelled_ += step;}  // a longer step is a teleport, not driving
    }
    x_ = x, y_ = y, seen_ = true;
    const double off = std::remainder(yaw - dock_yaw_, 2 * M_PI);
    on_contacts_ = has_dock_ && std::hypot(x - dock_x_, y - dock_y_) < contact_radius_ &&
      std::abs(off) < contact_yaw_;
  }

  void tick()
  {
    const auto now = get_clock()->now();
    const double dt = last_.nanoseconds() ? (now - last_).seconds() : 0.0;
    last_ = now;
    if (dt < 0) {return;}  // the simulation was reset
    if (on_contacts_) {
      level_ = std::min(100.0, level_ + charge_per_second_ * dt);
    } else {
      level_ = std::max(0.0, level_ - per_second_ * dt - per_metre_ * travelled_);
    }
    travelled_ = 0.0;

    BatteryState s;
    s.header.stamp = now;
    s.present = true;
    s.percentage = static_cast<float>(level_ / 100.0);
    s.voltage = static_cast<float>(empty_v_ + (full_v_ - empty_v_) * level_ / 100.0);
    s.power_supply_technology = BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
    s.power_supply_health = BatteryState::POWER_SUPPLY_HEALTH_GOOD;
    if (on_contacts_) {
      const bool full = level_ >= 100.0;
      s.current = static_cast<float>(full ? trickle_current_ : charge_current_);
      s.power_supply_status = full ? BatteryState::POWER_SUPPLY_STATUS_FULL :
        BatteryState::POWER_SUPPLY_STATUS_CHARGING;
    } else {
      s.current = static_cast<float>(-draw_current_);
      s.power_supply_status = BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
    }
    s.charge = s.capacity = s.design_capacity = std::nanf("");
    s.temperature = std::nanf("");
    publisher_->publish(s);
  }

  double level_, per_metre_, per_second_, charge_per_second_, contact_radius_, contact_yaw_;
  double empty_v_, full_v_, charge_current_, trickle_current_, draw_current_;
  bool has_dock_ = false, seen_ = false, on_contacts_ = false;
  double dock_x_ = 0, dock_y_ = 0, dock_yaw_ = 0, x_ = 0, y_ = 0, travelled_ = 0;
  rclcpp::Time last_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<BatteryState>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimBattery>());
  rclcpp::shutdown();
  return 0;
}
