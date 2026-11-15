#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

class MissionManager : public rclcpp::Node
{
public:
  using Navigate = nav2_msgs::action::NavigateToPose;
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
    status_ = create_publisher<String>("/mission/status", 10);
    region_ = create_publisher<String>("/mission/area", rclcpp::QoS(1).transient_local());
    client_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    targets_ = create_subscription<String>("/mission/target", 10,
      [this](const String & msg) {start(msg.data, {msg.data});});
    tasks_ = create_subscription<String>("/mission/task", 10, [this](const String & msg) {
      if (msg.data == "patrol" && !patrol_.empty()) {
        start(msg.data, patrol_);
      } else if (msg.data == "deliver ward_a" || msg.data == "deliver ward_b") {
        start(msg.data, {"supply_area", msg.data.substr(8), "nurse_station"});
      } else {
        report("REJECTED_UNKNOWN", msg.data);
      }
    });
    control_ = create_subscription<String>("/mission/control", 10, [this](const String & msg) {
      if (msg.data != "cancel" || route_.empty() || user_cancel_) {
        return;
      }
      user_cancel_ = true;
      if (goal_) {
        cancel_goal();
      } else if (!sending_) {
        finish("CANCELED");
      }
    });
    if (declare_parameter("person_guard", false)) {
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
          paused_ = true;
          report("PAUSED", label());
          if (!held_) {
            report("RESUMING", label());
            send();
          }
        });
      stop_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
        if (waiting_stop_ && std::chrono::steady_clock::now() > stop_deadline_) {
          finish("FAILED_STOP_UNCONFIRMED");
        }
      });
      guard_ = create_subscription<String>("/vision/traffic", rclcpp::QoS(1).transient_local(),
        [this](const String & msg) {
          const bool was_held = held_;
          if (msg.data == "HOLD") {
            held_ = true;
            if (goal_) {
              cancel_goal();
            } else if (!route_.empty() && !sending_ && !waiting_stop_ && !was_held) {
              report("PAUSED", label());
              paused_ = true;
            }
          } else if (msg.data == "CLEAR" || msg.data == "SLOW") {
            held_ = false;
            if (was_held && paused_ && !sending_ && !goal_ && !route_.empty()) {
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

  void start(const std::string & task, std::vector<std::string> route)
  {
    for (const auto & name : route) {
      if (!locations_.count(name)) {
        report("REJECTED_UNKNOWN", task);
        return;
      }
    }
    if (!route_.empty()) {
      report("REJECTED_BUSY", task);
      return;
    }
    if (!client_->action_server_is_ready()) {
      report("REJECTED_NAV_UNAVAILABLE", task);
      return;
    }
    task_ = task;
    route_ = std::move(route);
    step_ = 0;
    if (task_ == "patrol") {
      report("PATROL_STARTED", task_);
    }
    send();
  }

  void finish(const std::string & result)
  {
    report(result, task_);
    if (task_ == "patrol") {
      report("PATROL_FINISHED", result);
    }
    route_.clear();
    goal_.reset();
    sending_ = cancelling_ = paused_ = user_cancel_ = waiting_stop_ = false;
    region_->publish(String().set__data(""));
  }

  void cancel_goal()
  {
    if (cancelling_) {
      return;
    }
    cancelling_ = true;
    report(user_cancel_ ? "CANCEL_REQUESTED" : "PAUSING", label());
    client_->async_cancel_goal(goal_, [this](auto response) {
      if (response->goals_canceling.empty() && goal_) {
        report("CANCEL_NOT_ACCEPTED", label());
      }
    });
  }

  void send()
  {
    region_->publish(String().set__data(route_[step_]));
    if (held_) {
      paused_ = true;
      report("PAUSED", label());
      return;
    }
    paused_ = false;
    const auto & pose = locations_.at(route_[step_]);
    Navigate::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = pose[0];
    goal.pose.pose.position.y = pose[1];
    goal.pose.pose.orientation.z = std::sin(pose[2] / 2);
    goal.pose.pose.orientation.w = std::cos(pose[2] / 2);
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
      sending_ = false;
      if (!handle) {
        finish(user_cancel_ ? "CANCELED" : "REJECTED_BY_NAV2");
        return;
      }
      goal_ = handle;
      report("ACTIVE", label());
      if (held_ || user_cancel_) {
        cancel_goal();
      }
    };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
      const bool requested = cancelling_;
      goal_.reset();
      cancelling_ = false;
      if (user_cancel_) {
        finish("CANCELED");
      } else if (result.code == rclcpp_action::ResultCode::CANCELED && requested) {
        waiting_stop_ = true;
        quiet_samples_ = 0;
        stop_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(8);
      } else if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        if (task_ != route_[step_]) {
          report("ARRIVED", label());
          if (task_.rfind("deliver ", 0) == 0 && step_ == 1) {
            report("DELIVERED", label());
          }
        }
        if (++step_ == route_.size()) {
          finish("SUCCEEDED");
        } else {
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
