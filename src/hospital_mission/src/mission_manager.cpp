#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

class MissionManager : public rclcpp::Node
{
public:
  using Navigate = nav2_msgs::action::NavigateToPose;
  using ComputePath = nav2_msgs::action::ComputePathToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
  using String = std_msgs::msg::String;

  MissionManager() : Node("mission_manager")
  {
    for (const auto & name : declare_parameter("locations", std::vector<std::string>{})) {
      auto pose = declare_parameter(name, std::vector<double>{});
      if (pose.size() != 3 || !std::isfinite(pose[0]) ||
        !std::isfinite(pose[1]) || !std::isfinite(pose[2]))
      {
        throw std::invalid_argument("Expected finite [x, y, yaw] for " + name);
      }
      locations_.emplace(name, pose);
    }
    patrol_ = declare_parameter("patrol_route", std::vector<std::string>{});
    for (const auto & name : patrol_) {
      if (!locations_.count(name)) {
        throw std::invalid_argument("Unknown patrol location: " + name);
      }
    }
    dynamic_ = declare_parameter("dynamic_passage", false);
    detour_enabled_ = declare_parameter("detour_enabled", false);
    confirmation_timeout_ = declare_parameter("confirmation_timeout_s", 18.0);
    blockage_wait_ = declare_parameter("blockage_wait_s", 8.0);
    detour_route_ = declare_parameter("detour_route", std::vector<std::string>{});
    if (dynamic_) {
      planner_ = rclcpp_action::create_client<ComputePath>(this, "compute_path_to_pose");
      plan_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/plan", 10, [this](const nav_msgs::msg::Path & msg) {last_plan_ = msg;});
      person_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "/vision/person_point", 10, [this](const geometry_msgs::msg::PointStamped & msg) {
          person_ = msg;
          if (departure_ && held_ && std::hypot(msg.point.x, msg.point.y) < 0.58 && goal_) {
            departure_ = false;
            cancel_goal();
          }
        });
    }
    status_ = create_publisher<String>("/mission/status", 10);
    region_ = create_publisher<String>("/mission/area", rclcpp::QoS(1).transient_local());
    facility_door_ = declare_parameter("facility_door", false);
    if (facility_door_) {
      cargo_ = create_publisher<String>("/mission/cargo", rclcpp::QoS(1).transient_local());
      cargo_->publish(String().set__data("EMPTY"));
      door_request_ = create_publisher<String>("/facility/door/request", 10);
      door_status_ = create_subscription<String>("/facility/door/status",
        rclcpp::QoS(1).transient_local(), [this](const String & msg) {
          if (!waiting_door_) {
            return;
          }
          if (msg.data == "FAILED") {
            finish("FAILED_DOOR");
          } else if (msg.data == "READY") {
            waiting_door_ = false;
            crossing_door_ = true;
            report("DOOR_CLEAR_SCAN", label());
            send();
          }
        });
    }
    client_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    targets_ = create_subscription<String>("/mission/target", 10,
      [this](const String & msg) {start(msg.data, {msg.data});});
    tasks_ = create_subscription<String>("/mission/task", 10, [this](const String & msg) {
      if (msg.data == "patrol" && !patrol_.empty()) {
        start(msg.data, patrol_);
      } else if (msg.data == "deliver ward_a" || msg.data == "deliver ward_b") {
        start(msg.data, {"supply_area", msg.data.substr(8), "nurse_station"});
      } else if (facility_door_ && msg.data == "door_cross") {
        start(msg.data, detour_route_);
      } else if (dynamic_ && (msg.data == "urgent ward_a" || msg.data == "urgent ward_b")) {
        urgent(msg.data);
      } else {
        report("REJECTED_UNKNOWN", msg.data);
      }
    });
    control_ = create_subscription<String>("/mission/control", 10, [this](const String & msg) {
      if (msg.data == "unload" && cargo_loaded_ && route_.empty() && !held_) {
        load_cargo(false);
        activate_urgent();
        return;
      }
      if (msg.data != "cancel" || user_cancel_) {
        return;
      }
      if (route_.empty()) {
        if (!queued_urgent_.empty()) {
          report("CANCELED_QUEUED", queued_urgent_);
          queued_urgent_.clear();
        }
        return;
      }
      user_cancel_ = true;
      if (goal_) {
        cancel_goal();
      } else if (!sending_ && !checking_path_ && !waiting_stop_) {
        finish("CANCELED");
      }
    });
    if (dynamic_) {
      confirmation_ = create_subscription<String>("/mission/confirm", 10,
        [this](const String & msg) {
          if (handoff_ticket_.empty() || msg.data != handoff_ticket_ || now() >= handoff_deadline_) {
            report("CONFIRMATION_REJECTED", msg.data);
            return;
          }
          report("CONFIRMATION_ACCEPTED", label() + " ticket=" + handoff_ticket_);
          report("DELIVERED", label());
          load_cargo(false);
          leave_handoff(false);
        });
    }
    if (declare_parameter("person_guard", false) || dynamic_) {
      odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry & msg) {
          if (!waiting_stop_) {
            return;
          }
          const auto & twist = msg.twist.twist;
          if (std::abs(twist.linear.x) >= 0.015 || std::abs(twist.angular.z) >= 0.03) {
            quiet_samples_ = 0;
            return;
          }
          if (++quiet_samples_ < 3) {
            return;
          }
          waiting_stop_ = false;
          if (user_cancel_) {
            finish("CANCELED");
            return;
          }
          if (activate_urgent()) {
            return;
          }
          paused_ = true;
          report("PAUSED", label());
          if (dynamic_ && held_) {
            report("WAITING_PASSAGE", label());
          }
          if (!held_) {
            report("RESUMING", label());
            send();
          }
        });
      stop_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
        if (waiting_stop_ && std::chrono::steady_clock::now() > stop_deadline_) {
          finish("FAILED_STOP_UNCONFIRMED");
        }
        if (waiting_door_ && now() >= door_deadline_) {
          finish("FAILED_DOOR_TIMEOUT");
        }
        if (!handoff_ticket_.empty() && now() >= handoff_deadline_) {
          report("HANDOFF_TIMEOUT", label() + " ticket=" + handoff_ticket_);
          leave_handoff(true);
        }
        if (departure_ && held_ && goal_ && (now() - departure_started_).seconds() > 5.) {
          departure_ = false;
          cancel_goal();
        }
        if (dynamic_ && paused_ && held_ && !route_.empty() && !checking_path_ &&
          (!detour_active_ || !departure_) && (now() - hold_started_).seconds() >= blockage_wait_)
        {
          try_detour();
        }
      });
      guard_ = create_subscription<String>("/vision/traffic", rclcpp::QoS(1).transient_local(),
        [this](const String & msg) {
          const bool was_held = held_;
          if (msg.data == "HOLD") {
            held_ = true;
            if (!was_held) {
              hold_started_ = now();
            }
            if (goal_ && !departure_) {
              cancel_goal();
            } else if (!route_.empty() && !sending_ && !waiting_stop_ && !was_held &&
            handoff_ticket_.empty()) {
              report("PAUSED", label());
              paused_ = true;
            }
          } else if (msg.data == "CLEAR" || msg.data == "SLOW") {
            held_ = false;
            departure_ = false;
            if (activate_urgent()) {
              return;
            }
            if (was_held && paused_ && !checking_path_ && !sending_ && !goal_ && !route_.empty() &&
              handoff_ticket_.empty()) {
              report("RESUMING", label());
              send();
            }
          }
        });
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu locations", locations_.size());
  }

private:
  void report(const std::string & state, const std::string & name)
  {
    String msg;
    msg.data = state + " " + name;
    status_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s", msg.data.c_str());
  }

  std::string label() const
  {
    return task_ == route_[step_] ? task_ : task_ + " stage=" +
           std::to_string(step_ + 1) + "/" + std::to_string(route_.size()) + " area=" + route_[step_];
  }

  geometry_msgs::msg::PoseStamped location(const std::string & name)
  {
    const auto & pose = locations_.at(name);
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = now();
    goal.pose.position.x = pose[0];
    goal.pose.position.y = pose[1];
    goal.pose.orientation.z = std::sin(pose[2] / 2);
    goal.pose.orientation.w = std::cos(pose[2] / 2);
    return goal;
  }

  void try_detour()
  {
    if (!detour_enabled_ || detour_route_.size() != 2 || detour_active_ ||
      !planner_->action_server_is_ready() || !have_pose_ || last_plan_.poses.empty() ||
      (now() - rclcpp::Time(person_.header.stamp, get_clock()->get_clock_type())).seconds() > 1.2 ||
      !locations_.count(detour_route_.front()) || !locations_.count(detour_route_.back()))
    {
      finish("BLOCKED");
      return;
    }
    const auto & robot = feedback_pose_.pose;
    const auto & q = robot.orientation;
    const double yaw = std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
    const double px = robot.position.x + person_.point.x*std::cos(yaw) - person_.point.y*std::sin(yaw);
    const double py = robot.position.y + person_.point.x*std::sin(yaw) + person_.point.y*std::cos(yaw);
    const double split = (locations_.at(detour_route_.front())[0] +
      locations_.at(detour_route_.back())[0]) / 2;
    const bool west = robot.position.x < split;
    const auto & target = locations_.at(route_[step_]);
    if ((target[0] < split) == west)
    {
      finish("BLOCKED");
      return;
    }
    bypass_ = detour_route_;
    if (!west) {
      std::reverse(bypass_.begin(), bypass_.end());
    }
    const double separation = std::hypot(robot.position.x - px, robot.position.y - py);
    const double minimum = std::max(0.58, separation - 0.12);
    ComputePath::Goal request;
    request.goal = location(bypass_[0]);
    request.use_start = false;
    rclcpp_action::Client<ComputePath>::SendGoalOptions options;
    options.goal_response_callback = [this](auto handle) {
      if (!handle) {
        checking_path_ = false;
        finish(user_cancel_ ? "CANCELED" : "BLOCKED");
      }
    };
    options.result_callback = [this, px, py, minimum](const auto & result) {
      checking_path_ = false;
      if (user_cancel_) {
        finish("CANCELED");
      } else if (!held_) {
        bypass_.clear();
        report("RESUMING", label());
        send();
      } else if (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
        result.result->path.poses.empty() ||
        std::any_of(result.result->path.poses.begin(), result.result->path.poses.end(),
          [=](const auto & p) {
            return std::hypot(p.pose.position.x - px, p.pose.position.y - py) < minimum;
          }))
      {
        finish("BLOCKED");
      } else {
        detour_active_ = departure_ = true;
        departure_started_ = now();
        bypass_step_ = 0;
        report("DETOUR_STARTED", label());
        send();
      }
    };
    checking_path_ = true;
    report("REPLAN_REQUESTED", label());
    planner_->async_send_goal(request, options);
  }

  void start(const std::string & task, std::vector<std::string> route)
  {
    for (const auto & name : route) {
      if (!locations_.count(name)) {
        report("REJECTED_UNKNOWN", task);
        return;
      }
    }
    if (!route_.empty() || !queued_urgent_.empty() || cargo_loaded_) {
      report("REJECTED_BUSY", task);
      return;
    }
    if (!client_->action_server_is_ready()) {
      report("REJECTED_NAV_UNAVAILABLE", task);
      return;
    }
    if (held_) {
      hold_started_ = now();
    }
    task_ = task;
    last_door_side_.clear();
    route_ = std::move(route);
    step_ = 0;
    if (task_ == "patrol") {
      report("PATROL_STARTED", task_);
    }
    send();
  }

  void load_cargo(bool loaded)
  {
    if (cargo_ && cargo_loaded_ != loaded) {
      cargo_loaded_ = loaded;
      cargo_->publish(String().set__data(loaded ? "LOADED" : "EMPTY"));
      report(loaded ? "CARGO_LOADED" : "CARGO_UNLOADED", task_);
    }
  }

  bool delivery() const
  {
    return task_.rfind("deliver ", 0) == 0 || task_.rfind("urgent ", 0) == 0;
  }

  void begin_handoff()
  {
    handoff_deadline_ = now() + rclcpp::Duration::from_seconds(confirmation_timeout_);
    handoff_ticket_ = std::to_string(now().nanoseconds()) + "-" + std::to_string(++handoff_number_);
    report("AWAITING_CONFIRMATION", label() + " ticket=" + handoff_ticket_);
  }

  void leave_handoff(bool timed_out)
  {
    handoff_ticket_.clear();
    handoff_timed_out_ = timed_out;
    ++step_;
    if (!activate_urgent()) {
      send();
    }
  }

  void urgent(const std::string & task)
  {
    if (!queued_urgent_.empty() || task_.rfind("urgent ", 0) == 0) {
      report("REJECTED_BUSY", task);
      return;
    }
    if (!locations_.count("supply_area") || !locations_.count(task.substr(7)) ||
      !locations_.count("nurse_station"))
    {
      report("REJECTED_UNKNOWN", task);
      return;
    }
    if (route_.empty()) {
      start(task, {"supply_area", task.substr(7), "nurse_station"});
      return;
    }
    queued_urgent_ = task;
    report("URGENT_QUEUED", task);
    if (goal_ && !held_ && !crossing_door_ && !cargo_loaded_) {
      cancel_goal();
    } else {
      activate_urgent();
    }
  }

  bool activate_urgent()
  {
    if (queued_urgent_.empty() || held_ || goal_ || sending_ || waiting_stop_ ||
      checking_path_ || user_cancel_ || waiting_door_ || crossing_door_ || cargo_loaded_)
    {
      return false;
    }
    if (!route_.empty()) {
      report("TASK_SUSPENDED", label());
      suspended_ = Suspended{task_, std::move(route_), step_, handoff_timed_out_};
      route_.clear();
    }
    handoff_ticket_.clear();
    handoff_timed_out_ = false;
    auto next = std::move(queued_urgent_);
    queued_urgent_.clear();
    bypass_.clear();
    detour_active_ = departure_ = have_pose_ = false;
    last_plan_.poses.clear();
    report("URGENT_STARTED", next);
    start(next, {"supply_area", next.substr(7), "nurse_station"});
    return true;
  }

  void finish(const std::string & result)
  {
    report(result, task_);
    if (task_ == "patrol") {
      report("PATROL_FINISHED", result);
    }
    if (waiting_door_ || crossing_door_) {
      door_request_->publish(String().set__data("close"));
    }
    waiting_door_ = crossing_door_ = false;
    last_door_side_.clear();
    handoff_ticket_.clear();
    handoff_timed_out_ = false;
    const bool drop_queue = user_cancel_ || result == "FAILED_STOP_UNCONFIRMED";
    route_.clear();
    task_.clear();
    bypass_.clear();
    detour_active_ = departure_ = have_pose_ = false;
    last_plan_.poses.clear();
    goal_.reset();
    sending_ = cancelling_ = paused_ = user_cancel_ = waiting_stop_ = false;
    region_->publish(String().set__data(""));
    if (drop_queue) {
      if (suspended_) {
        report("CANCELED_SUSPENDED", suspended_->name);
        if (suspended_->name == "patrol") {
          report("PATROL_FINISHED", "CANCELED");
        }
        suspended_.reset();
      }
      if (!queued_urgent_.empty()) {
        report("CANCELED_QUEUED", queued_urgent_);
        queued_urgent_.clear();
      }
      return;
    }
    if (suspended_) {
      task_ = std::move(suspended_->name);
      route_ = std::move(suspended_->route);
      step_ = suspended_->step;
      handoff_timed_out_ = suspended_->handoff_timed_out;
      suspended_.reset();
      report("TASK_RESTORED", label());
      send();
    } else {
      activate_urgent();
    }
  }

  void cancel_goal()
  {
    if (cancelling_) {
      return;
    }
    cancelling_ = true;
    report(user_cancel_ ? "CANCEL_REQUESTED" :
      (!held_ && !queued_urgent_.empty() ? "PREEMPTING" : "PAUSING"), label());
    client_->async_cancel_goal(goal_, [this](auto response) {
      if (response->goals_canceling.empty() && goal_) {
        report("CANCEL_NOT_ACCEPTED", label());
      }
    });
  }

  void send()
  {
    region_->publish(String().set__data(route_[step_]));
    if (held_ && !departure_) {
      paused_ = true;
      report("PAUSED", label());
      return;
    }
    paused_ = false;
    Navigate::Goal goal;
    const std::string destination = detour_active_ ? bypass_[bypass_step_] : route_[step_];
    const bool door_waypoint = destination == "north_west" || destination == "north_east";
    const bool crossing = facility_door_ && door_waypoint && !last_door_side_.empty() &&
      destination != last_door_side_;
    if (crossing && !crossing_door_) {
      if (!waiting_door_) {
        waiting_door_ = true;
        door_deadline_ = now() + rclcpp::Duration::from_seconds(14.);
        report("DOOR_REQUESTED", label());
        door_request_->publish(String().set__data("open"));
      }
      return;
    }
    goal.pose = location(destination);
    if (facility_door_ && door_waypoint) {
      const bool face_west = crossing ? destination == "north_west" : destination == "north_east";
      goal.pose.pose.orientation.z = face_west ? 1. : 0.;
      goal.pose.pose.orientation.w = face_west ? 0. : 1.;
    }
    if (detour_active_) {
      report("DETOUR_WAYPOINT", destination);
    }
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    if (dynamic_) {
      options.feedback_callback = [this](auto, const auto feedback) {
        feedback_pose_ = feedback->current_pose;
        have_pose_ = feedback_pose_.header.frame_id == "map";
      };
    }
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
      sending_ = false;
      if (!handle) {
        finish(user_cancel_ ? "CANCELED" : "REJECTED_BY_NAV2");
        return;
      }
      goal_ = handle;
      report("ACTIVE", label());
      if ((held_ && !departure_) || user_cancel_ || (!queued_urgent_.empty() && !crossing_door_ && !cargo_loaded_)) {
        cancel_goal();
      }
    };
    options.result_callback = [this, destination, door_waypoint](const GoalHandle::WrappedResult & result) {
      const bool requested = cancelling_;
      goal_.reset();
      cancelling_ = false;
      if (user_cancel_ && (!dynamic_ || result.code != rclcpp_action::ResultCode::CANCELED)) {
        finish("CANCELED");
      } else if (result.code == rclcpp_action::ResultCode::CANCELED && requested) {
        waiting_stop_ = true;
        quiet_samples_ = 0;
        stop_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(8);
      } else if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        if (facility_door_) {
          last_door_side_ = door_waypoint ? destination : "";
          if (crossing_door_) {
            crossing_door_ = false;
            report("DOOR_PASSED", label());
            door_request_->publish(String().set__data("close"));
          }
        }
        if (detour_active_) {
          report("DETOUR_REACHED", bypass_[bypass_step_]);
          departure_ = false;
          if (++bypass_step_ == bypass_.size()) {
            detour_active_ = false;
            report("DETOUR_COMPLETED", label());
          }
          if (!activate_urgent()) {
            send();
          }
          return;
        }
        if (task_ != route_[step_]) {
          report("ARRIVED", label());
          if (delivery() && step_ == 0) {
            load_cargo(true);
          }
          if (delivery() && step_ == 1) {
            if (dynamic_) {
              if (!activate_urgent()) {
                begin_handoff();
              }
              return;
            }
            report("DELIVERED", label());
          }
        }
        if (++step_ == route_.size()) {
          if (cargo_loaded_) {
            report("CARGO_RETURNED", task_);
            load_cargo(false);
          }
          finish(handoff_timed_out_ ? "FAILED_HANDOFF_TIMEOUT" : "SUCCEEDED");
        } else if (!activate_urgent()) {
          send();
        }
      } else {
        if (task_ != route_[step_]) {
          report("STAGE_FAILED", label());
        }
        switch (result.code) {
          case rclcpp_action::ResultCode::ABORTED: finish("ABORTED"); break;
          case rclcpp_action::ResultCode::CANCELED: finish("CANCELED"); break;
          default: finish("FAILED_UNKNOWN_RESULT"); break;
        }
      }
    };
    sending_ = true;
    report("SENT", label());
    try {
      client_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      finish("FAILED_SEND");
    }
  }

  struct Suspended
  {
    std::string name;
    std::vector<std::string> route;
    std::size_t step;
    bool handoff_timed_out;
  };
  std::optional<Suspended> suspended_;
  std::string queued_urgent_, handoff_ticket_;
  bool handoff_timed_out_{false};
  double confirmation_timeout_{18.0};
  unsigned handoff_number_{0};
  rclcpp::Time handoff_deadline_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<String>::SharedPtr confirmation_;
  bool cargo_loaded_{false};
  rclcpp::Publisher<String>::SharedPtr cargo_;
  bool facility_door_{false}, waiting_door_{false}, crossing_door_{false};
  std::string last_door_side_;
  rclcpp::Time door_deadline_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<String>::SharedPtr door_request_;
  rclcpp::Subscription<String>::SharedPtr door_status_;
  bool dynamic_{false}, detour_enabled_{false}, checking_path_{false};
  bool detour_active_{false}, departure_{false}, have_pose_{false};
  double blockage_wait_{8.0};
  std::size_t bypass_step_{0};
  std::vector<std::string> detour_route_, bypass_;
  rclcpp::Time hold_started_{0, 0, RCL_ROS_TIME}, departure_started_{0, 0, RCL_ROS_TIME};
  geometry_msgs::msg::PoseStamped feedback_pose_;
  geometry_msgs::msg::PointStamped person_;
  nav_msgs::msg::Path last_plan_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr person_sub_;
  rclcpp_action::Client<ComputePath>::SharedPtr planner_;
  bool held_{false}, paused_{false}, sending_{false}, cancelling_{false}, user_cancel_{false};
  bool waiting_stop_{false};
  unsigned quiet_samples_{0};
  std::chrono::steady_clock::time_point stop_deadline_;
  rclcpp::TimerBase::SharedPtr stop_timer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  std::size_t step_{0};
  std::string task_;
  std::vector<std::string> route_, patrol_;
  std::map<std::string, std::vector<double>> locations_;
  rclcpp::Publisher<String>::SharedPtr status_, region_;
  rclcpp::Subscription<String>::SharedPtr targets_, tasks_, control_, guard_;
  rclcpp_action::Client<Navigate>::SharedPtr client_;
  GoalHandle::SharedPtr goal_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionManager>());
  rclcpp::shutdown();
  return 0;
}
