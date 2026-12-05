// Patrol (H9.1): drive a route of named places, one NavigateToPose at a time, and say how far it got.
//
// The places come from the map's regions file, the same one mio_gateway reads
// ({"kitchen": [x, y, yaw], ...}, map frame). The route is the `route` parameter, a list of names;
// `ros2 param set /mio_patrol route "['kitchen', 'gym']"` changes it before a start.
//
// Interfaces:
//   /mio/patrol/start, /mio/patrol/stop   std_srvs/Trigger
//   /mio/patrol/state                     std_msgs/String, latched, one JSON object:
//       {"state":"running","index":2,"of":3,"place":"living room","missed":[]}
//       state: idle | running | done | stopped | preempted | failed; an ended patrol also has a
//       "reason": asked | docking | fault | cancelled | navigation_unavailable
//
// Docking pre-empts a patrol: when /mio/dock/state turns to docking (low battery, or asked), the
// patrol cancels its goal and ends "preempted", reason "docking". So does a safety-supervisor
// fault (reason "fault"): the wheels are held, so the places after it are not "missed".
// A place Nav2 cannot reach (the goal aborted) is skipped and listed in "missed"; the route goes on.
// A goal Nav2 refuses is not a place it cannot reach: it means Nav2 is not taking goals (bt_navigator
// not active yet, or reset), and the patrol ends "failed", reason "navigation_unavailable".
//
// It does not start while bt_navigator is not active (its action server answers, and refuses every
// goal, before then), while the supervisor holds the wheels, or while the robot is docking, docked
// or undocking: undock first (/mio/undock). Refusing is simpler than undocking on its own, and the
// undock has its own failure to report. No schedule here: the scheduler that fires reminders will
// start it.
#include <cmath>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using Trigger = std_srvs::srv::Trigger;
using Handle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

class MioPatrol : public rclcpp::Node
{
public:
  MioPatrol()
  : Node("mio_patrol")
  {
    const auto file = declare_parameter("regions_file", std::string());
    declare_parameter("route", std::vector<std::string>{"kitchen", "dining room", "living room"});
    try {
      std::ifstream in(file);
      const auto regions = nlohmann::json::parse(in);  // named: items() does not keep it alive
      for (const auto & place : regions.items()) {
        const auto & p = place.value();
        places_[place.key()] = {p.at(0).get<double>(), p.at(1).get<double>(), p.at(2).get<double>()};
      }
      RCLCPP_INFO(get_logger(), "%zu places from %s", places_.size(), file.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "no places from regions_file '%s': %s", file.c_str(), e.what());
    }

    nav_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    state_pub_ = create_publisher<std_msgs::msg::String>(
      "/mio/patrol/state", rclcpp::QoS(1).transient_local());
    start_ = create_service<Trigger>(
      "/mio/patrol/start", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
        r->message = start();
        r->success = r->message == "running";
      });
    stop_ = create_service<Trigger>(
      "/mio/patrol/stop", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
        r->success = running_;
        r->message = running_ ? "stopping" : "not patrolling";
        if (running_) {end("stopped", "asked");}
      });
    dock_ = create_subscription<std_msgs::msg::String>(
      "/mio/dock/state", rclcpp::QoS(1).transient_local(), [this](const std_msgs::msg::String & m) {
        dock_state_ = m.data;
        if (running_ && (m.data == "docking" || m.data == "backing_off")) {end("preempted", "docking");}
      });
    supervisor_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [this](const diagnostic_msgs::msg::DiagnosticArray & a) {
        for (const auto & st : a.status) {
          if (st.name != "mio_safety_supervisor") {continue;}
          fault_ = st.level != diagnostic_msgs::msg::DiagnosticStatus::OK;
          if (fault_ && running_) {end("preempted", "fault");}
        }
      });
    // Whether bt_navigator is active, asked every 2 s: the answer is only ever 2 s old, and a goal
    // refused meanwhile ends the patrol as navigation_unavailable anyway.
    nav_state_ = create_client<lifecycle_msgs::srv::GetState>("/bt_navigator/get_state");
    poll_ = create_wall_timer(std::chrono::seconds(2), [this] {
        if (!nav_state_->service_is_ready()) {nav_active_ = false; return;}
        nav_state_->async_send_request(
          std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
          [this](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture f) {
            nav_active_ = f.get()->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
          });
      });
    publish("idle");
  }

private:
  struct Place {double x, y, yaw;};

  std::string start()
  {
    if (running_) {return "already patrolling";}
    if (dock_state_ == "docking" || dock_state_ == "backing_off") {return "docking first";}
    if (dock_state_ == "docked" || dock_state_ == "undocking") {return "on the dock: undock first";}
    if (fault_) {return "the safety supervisor holds the wheels";}
    route_ = get_parameter("route").as_string_array();
    if (route_.empty()) {return "empty route";}
    for (const auto & name : route_) {
      if (!places_.count(name)) {return "no place called '" + name + "'";}
    }
    if (!nav_active_ || !nav_->action_server_is_ready()) {return "navigation_unavailable: Nav2 is not active";}
    running_ = true;
    index_ = 0;
    missed_.clear();
    next();
    return "running";
  }

  void next()
  {
    if (!running_) {return;}
    if (index_ >= route_.size()) {
      running_ = false;
      publish("done");
      return;
    }
    const auto & name = route_[index_];
    const auto & p = places_.at(name);
    publish("running");
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = p.x;
    goal.pose.pose.position.y = p.y;
    goal.pose.pose.orientation.z = std::sin(p.yaw / 2);
    goal.pose.pose.orientation.w = std::cos(p.yaw / 2);
    const auto generation = ++generation_;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;
    o.goal_response_callback = [this, generation](Handle::SharedPtr h) {
        if (generation != generation_) {  // stopped while the goal was on its way
          if (h) {nav_->async_cancel_goal(h);}
          return;
        }
        goal_ = h;
        if (!h) {
          RCLCPP_WARN(get_logger(), "Nav2 refused the goal to %s: navigation unavailable", route_[index_].c_str());
          nav_active_ = false;  // until the next answer says otherwise
          end("failed", "navigation_unavailable");
        }
      };
    o.result_callback = [this, generation](const Handle::WrappedResult & r) {
        if (generation != generation_ || !running_) {return;}
        goal_.reset();
        if (r.code == rclcpp_action::ResultCode::SUCCEEDED) {
          ++index_;
          next();
        } else if (r.code == rclcpp_action::ResultCode::CANCELED) {
          end("preempted", "cancelled");  // by someone else: a stop through us is handled in end()
        } else {
          skip();
        }
      };
    nav_->async_send_goal(goal, o);
  }

  void skip()
  {
    RCLCPP_WARN(get_logger(), "could not reach %s; going on", route_[index_].c_str());
    missed_.push_back(route_[index_++]);
    next();
  }

  void end(const std::string & state, const std::string & reason)
  {
    running_ = false;
    ++generation_;  // whatever is still in flight belongs to the patrol that ended
    if (goal_) {nav_->async_cancel_goal(goal_);}
    goal_.reset();
    publish(state, reason);
  }

  void publish(const std::string & state, const std::string & reason = "")
  {
    nlohmann::json j{{"state", state}, {"of", route_.size()}, {"missed", missed_}};
    if (!reason.empty()) {j["reason"] = reason;}
    if (state == "running") {
      j["index"] = index_ + 1;
      j["place"] = route_[index_];
    }
    std_msgs::msg::String m;
    m.data = j.dump();
    state_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "%s", m.data.c_str());
  }

  std::map<std::string, Place> places_;
  std::vector<std::string> route_, missed_;
  size_t index_ = 0;
  uint64_t generation_ = 0;
  bool running_ = false, fault_ = false, nav_active_ = false;
  std::string dock_state_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_;
  Handle::SharedPtr goal_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Service<Trigger>::SharedPtr start_, stop_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr dock_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr supervisor_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr nav_state_;
  rclcpp::TimerBase::SharedPtr poll_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MioPatrol>());
  rclcpp::shutdown();
  return 0;
}
