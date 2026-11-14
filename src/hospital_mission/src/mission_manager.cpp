#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

class MissionManager : public rclcpp::Node
{
public:
  using Navigate = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;

  MissionManager() : Node("mission_manager")
  {
    const auto names = declare_parameter<std::vector<std::string>>("locations", {});
    for (const auto & name : names) {
      auto pose = declare_parameter<std::vector<double>>(name, {});
      if (pose.size() != 3 || !std::isfinite(pose[0]) ||
        !std::isfinite(pose[1]) || !std::isfinite(pose[2]))
      {
        throw std::invalid_argument("Expected finite [x, y, yaw] for " + name);
      }
      locations_.emplace(name, pose);
    }
    status_ = create_publisher<std_msgs::msg::String>("/mission/status", 10);
    client_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    targets_ = create_subscription<std_msgs::msg::String>(
      "/mission/target", 10,
      [this](const std_msgs::msg::String & msg) {navigate(msg.data);});
    RCLCPP_INFO(get_logger(), "Loaded %zu locations", locations_.size());
  }

private:
  void report(const std::string & state, const std::string & name)
  {
    std_msgs::msg::String msg;
    msg.data = state + " " + name;
    status_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s", msg.data.c_str());
  }

  void navigate(const std::string & name)
  {
    const auto it = locations_.find(name);
    if (it == locations_.end()) {
      report("REJECTED_UNKNOWN", name);
      return;
    }
    if (busy_) {
      report("REJECTED_BUSY", name);
      return;
    }
    if (!client_->action_server_is_ready()) {
      report("REJECTED_NAV_UNAVAILABLE", name);
      return;
    }

    Navigate::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = it->second[0];
    goal.pose.pose.position.y = it->second[1];
    goal.pose.pose.orientation.z = std::sin(it->second[2] / 2.0);
    goal.pose.pose.orientation.w = std::cos(it->second[2] / 2.0);

    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this, name](GoalHandle::SharedPtr handle) {
      if (handle) {
        report("ACTIVE", name);
      } else {
        busy_ = false;
        report("REJECTED_BY_NAV2", name);
      }
    };
    options.result_callback = [this, name](const GoalHandle::WrappedResult & result) {
      busy_ = false;
      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED: report("SUCCEEDED", name); break;
        case rclcpp_action::ResultCode::ABORTED: report("ABORTED", name); break;
        case rclcpp_action::ResultCode::CANCELED: report("CANCELED", name); break;
        default: report("FAILED_UNKNOWN_RESULT", name); break;
      }
    };
    busy_ = true;
    report("SENT", name);
    try {
      client_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
      busy_ = false;
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      report("FAILED_SEND", name);
    }
  }

  bool busy_{false};
  std::map<std::string, std::vector<double>> locations_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr targets_;
  rclcpp_action::Client<Navigate>::SharedPtr client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionManager>());
  rclcpp::shutdown();
  return 0;
}
