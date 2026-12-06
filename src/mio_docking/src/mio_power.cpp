// Docking with a failure ladder, and going home when the battery is low (H6.1/H6.3, SIM.H9).
//
// Nav2's docking server does the driving: the approach, the charging check (current on
// /battery_state) and the first rung of the ladder, its own retries from the staging pose
// (max_retries in nav2_params.yaml). This node adds the rest of the ladder and the decisions:
//
//   1. dock_robot, which retries max_retries times from the staging pose;
//   2. back off ~1.2 m to one side of the dock and dock again from that new angle (`reapproaches`
//      times, alternating sides);
//   3. give up: say so on /mio/say, and report DOCK_FAILED on /diagnostics. It does not retry by
//      itself after that: an endless nudge at the dock reads as a bug, not as engineering.
//
// Low battery (HEART_DECISIONS 26, thresholds are parameters): below `warn_battery` (25 %), not
// charging, it only warns — BATTERY_LOW on /diagnostics. Below `low_battery` (15 %) it cancels
// whatever Nav2 goal it has (a patrol, a "go to the kitchen"), says `low_battery_line` and docks. Cancel, not finish: a
// goal can be long and the margin to reach the dock is what the threshold is for. It does this
// once per discharge — it re-arms when the level is back above `low_battery_clear` or it charges.
// Below `shutdown_battery` (5 %), not charging, it stops: says `shutdown_line`, reports ERROR
// BATTERY_CRITICAL, cancels every Nav2 goal (anyone's, as long as it stays there) and starts no
// docking or undocking. Powering off is the real power board's job, not this node's.
// Not done: HEART_DECISIONS 26's "refuse a new long goal below the margin needed to reach the dock".
//
// It never fights the safety supervisor: while the supervisor reports a fault no docking starts,
// and one in progress is cancelled (the wheels are held anyway). A low-battery return waits for
// the fault to clear.
//
// Interfaces (for the command line now and the gateway later):
//   /mio/dock, /mio/undock          std_srvs/Trigger   start docking (with the ladder) / undocking
//   /mio/dock/state                 std_msgs/String    idle | docking | backing_off | docked |
//                                                      undocking | failed   (latched)
//   /diagnostics                    name "mio_docking": OK, WARN BATTERY_LOW, ERROR DOCK_FAILED |
//                                                      UNDOCK_FAILED | BATTERY_CRITICAL
//   /mio/say                        std_msgs/String    the low-battery, give-up and shutdown lines
#include <cmath>
#include <string>

#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav2_msgs/action/dock_robot.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/undock_robot.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

using DockRobot = nav2_msgs::action::DockRobot;
using UndockRobot = nav2_msgs::action::UndockRobot;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using Trigger = std_srvs::srv::Trigger;
using diagnostic_msgs::msg::DiagnosticStatus;
using sensor_msgs::msg::BatteryState;
using GoalStatus = rclcpp_action::ResultCode;

class MioPower : public rclcpp::Node
{
public:
  MioPower()
  : Node("mio_power")
  {
    // percent; HEART_DECISIONS 26: warn 25, force-dock 15 — configuration, not constants
    warn_ = declare_parameter("warn_battery", 25.0);
    low_ = declare_parameter("low_battery", 15.0);
    clear_ = declare_parameter("low_battery_clear", 30.0);
    shutdown_ = declare_parameter("shutdown_battery", 5.0);
    reapproaches_ = declare_parameter("reapproaches", 1);
    backoff_ = declare_parameter("backoff_distance", 1.2);  // m out from the dock
    side_ = declare_parameter("backoff_side", 0.4);  // m to one side of its axis
    dock_type_ = declare_parameter("dock_type", std::string("mio_dock"));
    low_line_ = declare_parameter("low_battery_line", std::string("Excuse me, I need to charge."));
    give_up_line_ = declare_parameter(
      "give_up_line", std::string("I could not get onto my charger. Please help me, I am next to it."));
    shutdown_line_ = declare_parameter(
      "shutdown_line", std::string("My battery is almost empty. I am stopping here; please put me on my charger."));
    load_dock(declare_parameter("docks_file", std::string()));

    say_ = create_publisher<std_msgs::msg::String>("/mio/say", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>(
      "/mio/dock/state", rclcpp::QoS(1).transient_local());
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    dock_ = rclcpp_action::create_client<DockRobot>(this, "dock_robot");
    undock_ = rclcpp_action::create_client<UndockRobot>(this, "undock_robot");
    nav_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    dock_srv_ = create_service<Trigger>(
      "/mio/dock", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
        gave_up_ = false;
        r->message = start_dock("asked");
        r->success = r->message == "docking";
      });
    undock_srv_ = create_service<Trigger>(
      "/mio/undock", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
        r->message = start_undock();
        r->success = r->message == "undocking";
      });
    battery_ = create_subscription<BatteryState>(
      "battery_state", 10, [this](const BatteryState & b) {on_battery(b);});
    supervisor_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [this](const diagnostic_msgs::msg::DiagnosticArray & a) {
        for (const auto & s : a.status) {
          if (s.name == "mio_safety_supervisor") {on_supervisor(s.level != DiagnosticStatus::OK, s.message);}
        }
      });
    // Whether Nav2 still has a goal: a cancel is answered before the goal has ended, and Nav2
    // refuses the docking server's own drive to the staging pose until it has.
    nav_status_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      "navigate_to_pose/_action/status", rclcpp::QoS(10).transient_local(),
      [this](const action_msgs::msg::GoalStatusArray & a) {
        using action_msgs::msg::GoalStatus;
        nav_busy_ = false;
        for (const auto & g : a.status_list) {
          nav_busy_ |= g.status == GoalStatus::STATUS_ACCEPTED ||
          g.status == GoalStatus::STATUS_EXECUTING || g.status == GoalStatus::STATUS_CANCELING;
          if (critical() && (g.status == GoalStatus::STATUS_ACCEPTED || g.status == GoalStatus::STATUS_EXECUTING)) {
            nav_->async_cancel_all_goals();  // no motion below the shutdown level, whoever asks
          }
        }
      });
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {report();});
    set_state("idle");
  }

private:
  void load_dock(const std::string & file)
  {
    try {
      const auto docks = YAML::LoadFile(file)["docks"];
      if (!docks || docks.size() == 0) {throw std::runtime_error("no docks in it");}
      dock_id_ = docks.begin()->first.as<std::string>();
      const auto pose = docks.begin()->second["pose"];
      dock_x_ = pose[0].as<double>(), dock_y_ = pose[1].as<double>(), dock_yaw_ = pose[2].as<double>();
      RCLCPP_INFO(get_logger(), "dock %s at (%.2f, %.2f, %.2f)", dock_id_.c_str(), dock_x_, dock_y_, dock_yaw_);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "no dock from docks_file '%s' (%s): cannot dock", file.c_str(), e.what());
    }
  }

  bool busy() const {return state_ == "docking" || state_ == "backing_off" || state_ == "undocking";}
  bool critical() const {return level_ >= 0 && level_ < shutdown_ && !charging_;}

  std::string start_dock(const std::string & why)
  {
    if (dock_id_.empty()) {return "no dock in this world";}
    if (busy()) {return "busy: " + state_;}
    if (fault_) {return "the safety supervisor holds the wheels: " + fault_message_;}
    if (critical()) {return "battery critical: not moving";}
    if (!dock_->action_server_is_ready()) {return "docking server not ready";}
    RCLCPP_INFO(get_logger(), "docking (%s)", why.c_str());
    round_ = 0;
    set_state("docking");
    // Whatever Nav2 was doing for anyone else stops first, then the dock is the only goal.
    if (nav_->action_server_is_ready()) {nav_->async_cancel_all_goals();}
    wait_ = 0;
    nav_idle_ = create_wall_timer(std::chrono::milliseconds(200), [this] {
      if (nav_busy_ && ++wait_ < 50) {return;}  // up to 10 s, then the server will say why not
      nav_idle_->cancel();
      send_dock();
    });
    return "docking";
  }

  void send_dock()
  {
    if (state_ != "docking") {return;}  // cancelled meanwhile
    DockRobot::Goal goal;
    goal.use_dock_id = true;
    goal.dock_id = dock_id_;
    goal.navigate_to_staging_pose = true;
    goal.max_staging_time = 120.0;
    rclcpp_action::Client<DockRobot>::SendGoalOptions o;
    // A fault (or anything else) can end the docking while the goal is on its way: then the goal
    // that arrives is cancelled, not kept.
    o.goal_response_callback = [this](auto handle) {
        if (state_ != "docking") {
          if (handle) {dock_->async_cancel_goal(handle);}
          return;
        }
        dock_goal_ = handle;
        if (!handle) {ladder("the docking server refused the goal");}
      };
    o.result_callback = [this](const rclcpp_action::ClientGoalHandle<DockRobot>::WrappedResult & r) {
        if (!dock_goal_ || dock_goal_->get_goal_id() != r.goal_id) {return;}  // one cancelled on arrival
        dock_goal_.reset();
        if (state_ != "docking") {return;}
        if (r.code == GoalStatus::SUCCEEDED && r.result->success) {
          RCLCPP_INFO(get_logger(), "docked and charging (%u retries)", r.result->num_retries);
          set_state("docked");
        } else if (r.code == GoalStatus::CANCELED) {
          set_state("idle");
        } else {
          ladder("error " + std::to_string(r.result->error_code) + ": " + r.result->error_msg);
        }
      };
    dock_->async_send_goal(goal, o);
  }

  // The second and third rungs.
  void ladder(const std::string & why)
  {
    RCLCPP_WARN(get_logger(), "docking failed after the server's retries: %s", why.c_str());
    if (round_ >= reapproaches_) {
      give_up(why);
      return;
    }
    ++round_;
    // Back off along the dock's axis and to one side, alternating, and approach again from there.
    const double s = (round_ % 2 ? 1.0 : -1.0) * side_;
    const double c = std::cos(dock_yaw_), n = std::sin(dock_yaw_);
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = dock_x_ - c * backoff_ - n * s;
    goal.pose.pose.position.y = dock_y_ - n * backoff_ + c * s;
    goal.pose.pose.orientation.z = std::sin(dock_yaw_ / 2);
    goal.pose.pose.orientation.w = std::cos(dock_yaw_ / 2);
    set_state("backing_off");
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;
    o.goal_response_callback = [this](auto handle) {
        if (state_ != "backing_off") {
          if (handle) {nav_->async_cancel_goal(handle);}
          return;
        }
        backoff_goal_ = handle;
        if (!handle) {give_up("could not back off");}
      };
    o.result_callback = [this](const auto & r) {
        if (!backoff_goal_ || backoff_goal_->get_goal_id() != r.goal_id) {return;}
        backoff_goal_.reset();
        if (state_ != "backing_off") {return;}
        if (r.code == GoalStatus::CANCELED) {set_state("idle"); return;}
        // Reached or not, try the dock again from wherever it got to.
        set_state("docking");
        send_dock();
      };
    nav_->async_send_goal(goal, o);
  }

  void give_up(const std::string & why)
  {
    RCLCPP_ERROR(get_logger(), "giving up docking: %s", why.c_str());
    failure_ = why;
    failed_code_ = "DOCK_FAILED";
    gave_up_ = true;
    set_state("failed");
    say(give_up_line_);
    report();
  }

  std::string start_undock()
  {
    if (busy()) {return "busy: " + state_;}
    if (!charging_ && state_ != "docked") {return "not docked";}
    if (fault_) {return "the safety supervisor holds the wheels: " + fault_message_;}
    if (critical()) {return "battery critical: not moving";}
    if (!undock_->action_server_is_ready()) {return "docking server not ready";}
    set_state("undocking");
    UndockRobot::Goal goal;
    goal.dock_type = dock_type_;
    goal.max_undocking_time = 30.0;
    rclcpp_action::Client<UndockRobot>::SendGoalOptions o;
    o.goal_response_callback = [this](auto handle) {
        if (state_ != "undocking") {
          if (handle) {undock_->async_cancel_goal(handle);}
          return;
        }
        undock_goal_ = handle;
        if (!handle) {undock_failed("the docking server refused the goal");}
      };
    o.result_callback = [this](const auto & r) {
        if (!undock_goal_ || undock_goal_->get_goal_id() != r.goal_id) {return;}
        undock_goal_.reset();
        if (state_ != "undocking") {return;}  // cancelled meanwhile
        if (r.code == GoalStatus::SUCCEEDED && r.result->success) {
          set_state("idle");
        } else if (r.code == GoalStatus::CANCELED) {
          set_state("idle");
        } else {
          undock_failed("error " + std::to_string(r.result->error_code) + ": " + r.result->error_msg);
        }
      };
    undock_->async_send_goal(goal, o);
    return "undocking";
  }

  void undock_failed(const std::string & why)
  {
    RCLCPP_WARN(get_logger(), "undocking failed: %s", why.c_str());
    failure_ = why;
    failed_code_ = "UNDOCK_FAILED";
    set_state("failed");
    report();
  }

  void on_battery(const BatteryState & b)
  {
    level_ = b.percentage * 100.0;
    charging_ = b.power_supply_status == BatteryState::POWER_SUPPLY_STATUS_CHARGING ||
      b.power_supply_status == BatteryState::POWER_SUPPLY_STATUS_FULL;
    if (charging_ || level_ > clear_) {
      low_handled_ = false;
      if (charging_) {gave_up_ = false;}
    }
    if (state_ == "docked" && !charging_) {set_state("idle");}  // it has left the contacts
    if (!critical()) {
      if (charging_ || level_ > low_) {shutdown_said_ = false;}
    } else if (!shutdown_said_) {
      shutdown_said_ = true;
      RCLCPP_ERROR(get_logger(), "battery at %.1f%%, under %.0f%%: stopping", level_, shutdown_);
      say(shutdown_line_);
      stop_goals();  // its own docking goals; the Nav2 ones are anyone's:
      if (nav_->action_server_is_ready()) {nav_->async_cancel_all_goals();}
      if (busy()) {set_state("idle");}
      report();
    }
    if (level_ < low_ && !critical() && !charging_ && !low_handled_ && !gave_up_ && !busy() && !fault_) {
      low_handled_ = true;
      RCLCPP_WARN(get_logger(), "battery at %.1f%%, under %.0f%%: going to charge", level_, low_);
      say(low_line_);
      start_dock("low battery");
    }
  }

  void on_supervisor(bool fault, const std::string & message)
  {
    const bool was = fault_;
    fault_ = fault;
    fault_message_ = message;
    if (fault && !was && busy()) {
      RCLCPP_WARN(get_logger(), "safety supervisor fault (%s): docking stopped", message.c_str());
      stop_goals();
      if (state_ != "undocking") {low_handled_ = false;}  // a low-battery return resumes after
      set_state("idle");
    }
  }

  void stop_goals()
  {
    // Forgotten as they are cancelled: their results are then ignored, even if a new goal has started.
    if (dock_goal_) {dock_->async_cancel_goal(dock_goal_);}
    if (backoff_goal_) {nav_->async_cancel_goal(backoff_goal_);}
    if (undock_goal_) {undock_->async_cancel_goal(undock_goal_);}
    dock_goal_.reset(), backoff_goal_.reset(), undock_goal_.reset();
  }

  void report()
  {
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now();
    DiagnosticStatus s;
    s.name = "mio_docking";
    if (critical()) {
      s.level = DiagnosticStatus::ERROR, s.message = "BATTERY_CRITICAL";
    } else if (state_ == "failed") {
      s.level = DiagnosticStatus::ERROR, s.message = failed_code_;
    } else if (level_ >= 0 && level_ < warn_ && !charging_) {
      s.level = DiagnosticStatus::WARN, s.message = "BATTERY_LOW";
    } else {
      s.level = DiagnosticStatus::OK, s.message = "OK";
    }
    s.values.resize(3);
    s.values[0].key = "state", s.values[0].value = state_;
    s.values[1].key = "battery_pct", s.values[1].value = std::to_string(level_);
    s.values[2].key = "last_failure", s.values[2].value = failure_;
    a.status.push_back(s);
    diagnostics_->publish(a);
  }

  void set_state(const std::string & s)
  {
    if (s == state_) {return;}
    state_ = s;
    std_msgs::msg::String m;
    m.data = s;
    state_pub_->publish(m);
  }

  void say(const std::string & line)
  {
    std_msgs::msg::String m;
    m.data = line;
    say_->publish(m);
  }

  double warn_, low_, clear_, shutdown_, backoff_, side_, dock_x_ = 0, dock_y_ = 0, dock_yaw_ = 0, level_ = -1;
  int64_t reapproaches_;
  int round_ = 0, wait_ = 0;
  bool nav_busy_ = false, charging_ = false, low_handled_ = false, gave_up_ = false, fault_ = false,
    shutdown_said_ = false;
  std::string dock_type_, dock_id_, low_line_, give_up_line_, shutdown_line_, state_, failure_,
    failed_code_, fault_message_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr say_, state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp_action::Client<DockRobot>::SharedPtr dock_;
  rclcpp_action::Client<UndockRobot>::SharedPtr undock_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_;
  rclcpp_action::ClientGoalHandle<DockRobot>::SharedPtr dock_goal_;
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr backoff_goal_;
  rclcpp_action::ClientGoalHandle<UndockRobot>::SharedPtr undock_goal_;
  rclcpp::Service<Trigger>::SharedPtr dock_srv_, undock_srv_;
  rclcpp::Subscription<BatteryState>::SharedPtr battery_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr supervisor_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_status_;
  rclcpp::TimerBase::SharedPtr timer_, nav_idle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MioPower>());
  rclcpp::shutdown();
  return 0;
}
