#include <algorithm>
#include <array>
#include <limits>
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
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/compute_path_through_poses.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

class MissionManager : public rclcpp::Node
{
public:
  using Navigate = nav2_msgs::action::NavigateToPose;
  using Through = nav2_msgs::action::ComputePathThroughPoses;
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
    route_selection_ = declare_parameter("route_selection", false);
    memory_enabled_ = declare_parameter("traffic_memory", true);
    memory_tau_ = declare_parameter("memory_decay_s", 110.0);
    if (route_selection_) {
      policy_ = declare_parameter<std::string>("recheck_policy", "A");
      if (policy_ != "A") {
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
          "/map", rclcpp::QoS(1).transient_local(),
          [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {map_ = map;});
      }
      through_ = rclcpp_action::create_client<Through>(this, "compute_path_through_poses");
      tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
      route_status_ = create_publisher<String>("/traffic/decision", rclcpp::QoS(6).transient_local());
      incidents_ = create_publisher<String>("/patrol/anomaly", rclcpp::QoS(1).transient_local());
      memory_status_ = create_publisher<String>("/traffic/memory", rclcpp::QoS(1).transient_local());
      clearance_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::LaserScan & scan) {
          observe_clearance(scan);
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
            if (route_selection_ && task_ == "patrol") {
              auto & m = memory_[1];
              m.x = 0.;
              m.y = 2.75;
              m.seen = now();
              m.blocked = true;
              record_incident(1, "facility_failed");
            }
            fail_door("FAILED_DOOR");
          } else if (msg.data == "READY") {
            if (route_selection_ && detour_active_) {
              verify_open_door();
            } else {
              enter_open_door();
            }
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
          if (held_ && !detour_active_ && task_.rfind("recheck ", 0) == 0) {
            begin_recheck_observation();
            return;
          }
          if (dynamic_ && held_) {
            if (route_selection_) {
              remember_person();
            }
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
        if (recheck_observing_ && now() >= recheck_until_) {
          complete_recheck("INSUFFICIENT");
        }
        if (waiting_door_ && !checking_path_ && now() >= door_deadline_) {
          fail_door("FAILED_DOOR_TIMEOUT");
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
          if (route_selection_) {
            if (!remember_person()) {
              finish("NO_ROUTE_INFORMATION");
            } else if (!choose_route(true)) {
              finish("BLOCKED");
            }
          } else {
            try_detour();
          }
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
            handoff_ticket_.empty() && !recheck_observing_) {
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
    const auto & pose = name == "@view" ? viewpoint_ : locations_.at(name);
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = now();
    goal.pose.position.x = pose[0];
    goal.pose.position.y = pose[1];
    goal.pose.orientation.z = std::sin(pose[2] / 2);
    goal.pose.orientation.w = std::cos(pose[2] / 2);
    return goal;
  }

  static double heading(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
  }

  void traffic_notice(const rclcpp::Publisher<String>::SharedPtr & publisher,
    const std::string & message)
  {
    publisher->publish(String().set__data(message));
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
  }

  bool remember_person()
  {
    if (!have_pose_ || (now() - rclcpp::Time(person_.header.stamp, RCL_ROS_TIME)).seconds() > 1.2) {
      return false;
    }
    const auto & pose = feedback_pose_.pose;
    const double yaw = heading(pose.orientation);
    const double x = pose.position.x + person_.point.x*std::cos(yaw) - person_.point.y*std::sin(yaw);
    const double y = pose.position.y + person_.point.x*std::sin(yaw) + person_.point.y*std::cos(yaw);
    const auto lane = y > 1.6 ? 1u : 0u;
    auto & m = memory_[lane];
    // A second HOLD during the same bypass can project the pedestrian onto a wall.
    // Keep the original incident until the blockage clears or a new leg encounters one.
    const bool same_hold = policy_ != "A" && m.blocked && m.incident && m.person && detour_active_ &&
      task_ == "patrol" && m.event_step == step_ && std::hypot(x-m.event_x, y-m.event_y) >= .66;
    if (!m.blocked) {
      ++m.count;
    }
    if (same_hold) {
      RCLCPP_INFO(get_logger(), "Preserved %s during bypass, projected=(%.3f,%.3f)",
        incident_label("DETECTED", lane).c_str(), x, y);
    } else {
      m.x = x;
      m.y = y;
    }
    m.blocked = true;
    m.clear = 0;
    m.seen = now();
    m.wait = std::max(0.0, (now() - hold_started_).seconds());
    traffic_notice(memory_status_, std::string(lane ? "north" : "main") +
      " BLOCKED person observations=" + std::to_string(m.count) +
      " t=" + std::to_string(m.seen.seconds()) + " wait=" + std::to_string(m.wait));
    if (task_ == "patrol") {
      record_incident(lane, "person_lidar_hold");
    }
    return true;
  }

  void record_incident(unsigned index, const std::string & basis)
  {
    auto & m = memory_[index];
    const bool person = basis == "person_lidar_hold";
    if (m.incident && m.person == person && std::hypot(m.x-m.event_x, m.y-m.event_y) < .66) {
      return;
    }
    m.incident = true;
    m.person = person;
    m.event_step = step_;
    m.event_x = m.x;
    m.event_y = m.y;
    m.origin_x = feedback_pose_.pose.position.x;
    m.origin_y = feedback_pose_.pose.position.y;
    m.departed = m.logged_hit = false;
    m.fresh = 0;
    m.incident_at = now();
    traffic_notice(incidents_, incident_label("DETECTED", index) + " basis=" + basis +
      " x=" + std::to_string(m.x) + " y=" + std::to_string(m.y));
  }

  std::string incident_label(const std::string & state, unsigned index) const
  {
    return state + (index ? " north" : " main") + " t=" +
      std::to_string(memory_[index].incident_at.seconds());
  }

  void begin_recheck_observation()
  {
    paused_ = false;
    recheck_observing_ = true;
    recheck_start_ = now();
    recheck_until_ = recheck_start_ + rclcpp::Duration::from_seconds(5.);
    recheck_matches_ = 0;
    memory_[recheck_lane_].clear = 0;
    traffic_notice(incidents_, incident_label("RECHECK_OBSERVING", recheck_lane_));
  }

  void complete_recheck(const std::string & state)
  {
    traffic_notice(incidents_, incident_label(state, recheck_lane_));
    recheck_observing_ = false;
    finish(state == "INSUFFICIENT" ? "RECHECK_INSUFFICIENT" : "RECHECK_FINISHED");
  }

  bool pending(unsigned i) const
  {
    return policy_ != "A" && memory_[i].incident && memory_[i].person;
  }

  void observe_clearance(const sensor_msgs::msg::LaserScan & scan)
  {
    if (policy_ != "A") {
      lidar_limit_ = scan.range_max - .55;
    }
    if (!memory_[0].blocked && !memory_[1].blocked && !recheck_observing_ &&
      !pending(0) && !pending(1)) {
      return;
    }
    const auto time = rclcpp::Time(scan.header.stamp);
    if ((now() - time).seconds() > .7) {
      return;
    }
    geometry_msgs::msg::Transform pose;
    try {
      const auto transform = tf_->lookupTransform("map", scan.header.frame_id, tf2::TimePointZero);
      if (std::abs((time - rclcpp::Time(transform.header.stamp)).seconds()) > .4) {
        return;
      }
      pose = transform.transform;
    } catch (const tf2::TransformException &) {
      return;
    }
    for (unsigned i = 0; i < memory_.size(); ++i) {
      auto & m = memory_[i];
      const bool recheck = recheck_observing_ && i == recheck_lane_;
      const bool enroute = pending(i) && !task_.empty() && task_.rfind("recheck ", 0) != 0;
      if ((!m.blocked && !recheck && !enroute) || time <= m.last_scan || (time - m.seen).seconds() < 1.5 ||
        (recheck && time < recheck_start_))
      {
        continue;
      }
      if ((time - m.last_scan).seconds() > .7) {
        m.clear = m.fresh = 0;
        if (recheck) {recheck_matches_ = 0;}
      }
      m.last_scan = time;
      if (enroute && std::hypot(pose.translation.x-m.origin_x, pose.translation.y-m.origin_y) >= .8) {
        m.departed = true;
      }
      const double dx = (enroute ? m.event_x : m.x) - pose.translation.x;
      const double dy = (enroute ? m.event_y : m.y) - pose.translation.y;
      const double distance = std::hypot(dx, dy);
      if (distance < .6 || distance > scan.range_max - .55) {
        m.clear = m.fresh = 0;
        if (recheck) {recheck_matches_ = 0;}
        continue;
      }
      const double angle = std::atan2(dy, dx) - heading(pose.rotation);
      const double spread = std::atan2(.22, distance);
      unsigned clear = 0, observed = 0, matches = 0;
      for (std::size_t j = 0; j < scan.ranges.size(); ++j) {
        const double delta = scan.angle_min + j*scan.angle_increment - angle;
        if (std::abs(std::atan2(std::sin(delta), std::cos(delta))) > spread) {
          continue;
        }
        ++observed;
        const auto sample = scan.ranges[j];
        if (!std::isnan(sample) && sample > distance + .4) {
          ++clear;
        }
        if (std::isfinite(sample) && std::abs(sample - distance) < .25) {
          ++matches;
        }
      }
      if (recheck) {
        recheck_matches_ = matches >= 3 ? recheck_matches_ + 1 : 0;
        if (recheck_matches_ >= 4) {
          m.blocked = true;
          m.seen = time;
          complete_recheck("PERSISTS");
          return;
        }
      }
      const bool free = observed >= 5 && clear == observed;
      if (enroute && m.departed) {
        m.fresh = free ? m.fresh + 1 : 0;
        if (m.fresh || (observed >= 5 && matches >= 3 && !m.logged_hit)) {
          RCLCPP_INFO(get_logger(), "VIEW %s stamp=%.3f xy=%.3f,%.3f rays=%u/%u hit=%u streak=%u",
            incident_label("SCAN", i).c_str(), time.seconds(), pose.translation.x,
            pose.translation.y, clear, observed, matches, m.fresh);
          if (matches >= 3) {m.logged_hit = true;}
        }
        if (m.fresh == 4) {
          m.incident = false;
          resolved_ = true;
          traffic_notice(incidents_, incident_label("CLEARED", i) +
            " enroute stamp=" + std::to_string(time.seconds()) + " task=" + task_);
        }
      }
      m.clear = free ? m.clear + 1 : 0;
      if (m.clear >= 4 && (m.blocked || recheck)) {
        m.blocked = false;
        traffic_notice(memory_status_, std::string(i ? "north" : "main") + " CLEARED scan");
        if (recheck) {
          complete_recheck("CLEARED");
          return;
        }
      }
    }
  }

  bool choose_route(bool reactive)
  {
    if (!through_->action_server_is_ready() || !detour_enabled_) {
      return false;
    }
    geometry_msgs::msg::Transform pose;
    try {
      const auto tf = tf_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
      if ((now() - rclcpp::Time(tf.header.stamp)).seconds() > .7) {
        return false;
      }
      pose = tf.transform;
    } catch (const tf2::TransformException &) {
      return false;
    }
    const auto & target = locations_.at(route_[step_]);
    if (std::abs(target[0]) < 1.4 || std::abs(pose.translation.x) < .7 ||
      (target[0] < 0.) == (pose.translation.x < 0.))
    {
      return false;
    }
    route_decided_ = true;
    checking_path_ = true;
    choice_west_ = pose.translation.x < 0.;
    reactive_choice_ = reactive;
    lengths_.fill(0.);
    views_.fill(false);
    windows_.fill(0.);
    robust_.fill(0.);
    choices_.fill(std::numeric_limits<double>::infinity());
    request_candidate(0);
    return true;
  }

  std::vector<std::string> candidate(unsigned index) const
  {
    std::vector<std::string> result = index == 0 ?
      std::vector<std::string>{"main_west", "main_east"} : detour_route_;
    if (!choice_west_) {
      std::reverse(result.begin(), result.end());
    }
    return result;
  }

  static double path_length(const nav_msgs::msg::Path & path)
  {
    double length = 0.;
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i-1].pose.position;
      const auto & b = path.poses[i].pose.position;
      length += std::hypot(a.x-b.x, a.y-b.y);
    }
    return length;
  }

  void fail_door(const std::string & reason)
  {
    if (!route_selection_ || !detour_active_ || task_ == "door_cross" || held_) {
      finish(reason);
      return;
    }
    door_request_->publish(String().set__data("close"));
    waiting_door_ = false;
    detour_active_ = false;
    last_door_side_.clear();
    door_failure_ = reason;
    report("DOOR_REPLAN", label());
    if (!choose_route(false)) {
      finish(reason);
    }
  }

  void enter_open_door()
  {
    waiting_door_ = false;
    crossing_door_ = true;
    saw_door_crossing_ = false;
    report("DOOR_CLEAR_SCAN", label());
    send();
  }

  void verify_open_door()
  {
    if (checking_path_) {
      return;
    }
    checking_path_ = true;
    Through::Goal request;
    request.goals = {location(bypass_[bypass_step_]), location(route_[step_])};
    rclcpp_action::Client<Through>::SendGoalOptions options;
    options.goal_response_callback = [this](auto handle) {
      if (!handle) {
        checking_path_ = false;
        if (user_cancel_) {
          finish("CANCELED");
        } else {
          fail_door("FAILED_DOOR_ROUTE");
        }
      }
    };
    options.result_callback = [this](const auto & result) {
      checking_path_ = false;
      if (!waiting_door_) {
        return;
      }
      if (user_cancel_) {
        finish("CANCELED");
        return;
      }
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED &&
        std::any_of(result.result->path.poses.begin(), result.result->path.poses.end(),
          [](const auto & pose) {
            const auto & p = pose.pose.position;
            return std::abs(p.x) < .18 && std::abs(p.y - 2.75) < .42;
          }))
      {
        enter_open_door();
      } else {
        fail_door("FAILED_DOOR_ROUTE");
      }
    };
    through_->async_send_goal(request, options);
  }

  void estimate_door_candidate(bool approach, double first_length)
  {
    const auto gates = candidate(1);
    Through::Goal request;
    request.goals = {location(approach ? gates.front() : route_[step_])};
    if (!approach) {
      request.start = location(gates.back());
      request.use_start = true;
    }
    rclcpp_action::Client<Through>::SendGoalOptions options;
    options.goal_response_callback = [this](auto handle) {
      if (!handle) {
        select_candidate();
      }
    };
    options.result_callback = [this, approach, first_length](const auto & result) {
      if (user_cancel_ || result.code != rclcpp_action::ResultCode::SUCCEEDED ||
        result.result->path.poses.empty())
      {
        select_candidate();
        return;
      }
      const double length = path_length(result.result->path);
      for (const auto & pose : result.result->path.poses) {
        const auto & point = pose.pose.position;
        if (std::abs(point.x) > .1 && (point.x < 0.) != (approach == choice_west_)) {
          select_candidate();
          return;
        }
        if (reactive_choice_ && approach) {
          for (const auto & m : memory_) {
            if (m.blocked && std::hypot(point.x-m.x, point.y-m.y) < .66) {
              select_candidate();
              return;
            }
          }
        }
      }
      windows_[1] = std::max(windows_[1], observation_window(result.result->path));
      views_[1] = windows_[1] >= .26;
      if (policy_ == "D") {
        robust_[1] = std::max(robust_[1], observation_window(result.result->path,true));
      }
      if (approach) {
        estimate_door_candidate(false, length);
      } else {
        const double gate_length = std::abs(
          locations_.at(detour_route_.front())[0] - locations_.at(detour_route_.back())[0]);
        const double total = first_length + gate_length + length;
        const double penalty = memory_cost(1);
        tail_[1] = length;
        lengths_[1] = total;
        choices_[1] = total / .26 + penalty + 4.;
        traffic_notice(route_status_, "north length=" + std::to_string(total) +
          " memory=" + std::to_string(penalty) + " score=" + std::to_string(choices_[1]) +
          " conditional_on_door");
        select_candidate();
      }
    };
    through_->async_send_goal(request, options);
  }

  double memory_cost(unsigned index) const
  {
    const auto & m = memory_[index];
    return memory_enabled_ && m.blocked ?
      (18. + 5.*m.count + m.wait) * std::exp(-(now()-m.seen).seconds()/memory_tau_) : 0.;
  }

  void request_candidate(unsigned index)
  {
    if (index == 1 && facility_door_) {
      estimate_door_candidate(true, 0.);
      return;
    }
    Through::Goal request;
    for (const auto & name : candidate(index)) {
      request.goals.push_back(location(name));
    }
    request.goals.push_back(location(route_[step_]));
    request.use_start = false;
    rclcpp_action::Client<Through>::SendGoalOptions options;
    options.goal_response_callback = [this, index](auto handle) {
      if (!handle) {
        score_candidate(index, nav_msgs::msg::Path{});
      }
    };
    options.result_callback = [this, index](const auto & result) {
      score_candidate(index, result.code == rclcpp_action::ResultCode::SUCCEEDED ?
        result.result->path : nav_msgs::msg::Path{});
    };
    through_->async_send_goal(request, options);
  }

  // Hospital map is axis-aligned. Check the centre and both edges of the scan sector.
  bool free_cell(double x, double y) const
  {
    const auto & g = map_->info;
    const int u = std::floor((x-g.origin.position.x)/g.resolution);
    const int v = std::floor((y-g.origin.position.y)/g.resolution);
    return u >= 0 && v >= 0 && u < int(g.width) && v < int(g.height) &&
           map_->data[v*g.width+u] == 0;
  }

  bool visible(double x, double y, unsigned lane) const
  {
    const auto & m = memory_[lane];
    const double dx = m.event_x-x, dy = m.event_y-y, d = std::hypot(dx, dy);
    if (d < .6 || d > lidar_limit_) {return false;}
    for (double r = 0.; r <= d+.4; r += map_->info.resolution*.5) {
      for (double edge : {-.22, 0., .22}) {
        if (!free_cell(x+r*(dx-edge*dy/d)/d, y+r*(dy+edge*dx/d)/d)) {return false;}
      }
    }
    return true;
  }

  unsigned margin_hits(double x, double y, unsigned lane) const
  {
    unsigned hits = 0;
    for (unsigned k = 0; k < 12; ++k) {
      const double theta = k*std::acos(-1.)/6.;
      hits += visible(x+.35*std::cos(theta),y+.35*std::sin(theta),lane);
    }
    return hits;
  }

  double observation_window(const nav_msgs::msg::Path & path, bool margin = false) const
  {
    if (!map_ || reactive_choice_ || (!pending(0) && !pending(1))) {return 0.;}
    const unsigned lane = pending(0) ? 0 : 1;
    double run = 0., longest = 0.;
    bool previous = false;
    for (size_t j = 0; j < path.poses.size(); ++j) {
      const auto & p = path.poses[j].pose.position;
      const bool seen = visible(p.x, p.y, lane) &&
        (!margin || margin_hits(p.x,p.y,lane) >= 10);
      if (seen && previous) {
        const auto & a = path.poses[j-1].pose.position;
        run += std::hypot(p.x-a.x, p.y-a.y);
        longest = std::max(longest, run);
      } else {
        run = 0.;
      }
      previous = seen;
    }
    return longest;
  }

  // Keep the crossing and its door protocol intact. Only replace the last leg.
  bool plan_view(unsigned best)
  {
    const auto gates = candidate(best);
    const auto & a = locations_.at(gates.back());
    const auto & b = locations_.at(route_[step_]);
    const unsigned lane = pending(0) ? 0 : 1;
    const auto stamp = memory_[lane].incident_at;
    const double budget = std::min(.10*lengths_[best], .026*choices_[best]);
    double min_cost = std::numeric_limits<double>::infinity();
    unsigned count = 0, occluded = 0, out_of_range = 0;
    // Sample near the final planned segment. Prefer margin over centimetres saved.
    for (double x = std::min(a[0],b[0])-1.; x <= std::max(a[0],b[0])+1.; x += .10) {
      for (double y = std::min(a[1],b[1])-1.; y <= std::max(a[1],b[1])+1.; y += .10) {
        const double before = std::hypot(x-a[0],y-a[1]), after = std::hypot(x-b[0],y-b[1]);
        const double extra = before+after-tail_[best];
        if (before < .45 || after < .45 || extra > budget || x*a[0] <= 0) {continue;}
        const auto & m = memory_[lane];
        if (std::hypot(x-m.event_x,y-m.event_y) > lidar_limit_) {++out_of_range; continue;}
        if (!visible(x,y,lane)) {++occluded; continue;}
        const unsigned hits = margin_hits(x,y,lane);
        if (hits < 11) {continue;}
        bool open = true;
        for (int u = -7; u <= 7 && open; ++u) {
          for (int v = -7; v <= 7; ++v) {
            if (u*u+v*v <= 49 && !free_cell(x+.05*u,y+.05*v)) {open = false; break;}
          }
        }
        if (!open) {continue;}
        const double cost = extra + .20*(12-hits);
        ++count;
        RCLCPP_INFO(get_logger(), "VIEWPOINT x=%.3f y=%.3f visible=%u/12 extra=%.3f rank=%.3f",
          x,y,hits,extra,cost);
        if (cost < min_cost) {
          min_cost = cost;
          viewpoint_ = {x,y,0.};
        }
      }
    }
    RCLCPP_INFO(get_logger(), "LOCAL candidates=%u tail=%.3f budget=%.3f outside=%u occluded_or_near=%u",
      count,tail_[best],budget,out_of_range,occluded);
    if (!count) {return false;}
    Through::Goal request;
    request.start = location(gates.back());
    request.use_start = true;
    request.goals = {location("@view"), location(route_[step_])};
    checking_path_ = true;
    rclcpp_action::Client<Through>::SendGoalOptions options;
    options.goal_response_callback = [this,best](auto handle) {
      if (!handle) {execute_route(best,false);}
    };
    options.result_callback = [this,best,lane,stamp](const auto & result) {
      if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
        execute_route(best,false);
        return;
      }
      const auto & path = result.result->path;
      const double delta = path_length(path)-tail_[best];
      const double window = observation_window(path);
      const double reliable = observation_window(path,true);
      const double length = lengths_[best]+delta, cost = choices_[best]+delta/.26;
      const bool same_side = std::all_of(path.poses.begin(),path.poses.end(),
        [this](const auto & p) {return p.pose.position.x*viewpoint_[0] > 0.;});
      const bool accept = pending(lane) && memory_[lane].incident_at == stamp &&
        !held_ && queued_urgent_.empty() && same_side && window >= .52 && reliable >= .26 &&
        length <= 1.10*lengths_[best] && cost <= 1.10*choices_[best];
      traffic_notice(route_status_, "LOCAL x=" + std::to_string(viewpoint_[0]) +
        " y=" + std::to_string(viewpoint_[1]) + " window=" + std::to_string(window) +
        " robust=" + std::to_string(reliable) +
        " length=" + std::to_string(length) + " score=" + std::to_string(cost) +
        " extra=" + std::to_string(delta) + (accept ? " accepted" : " rejected"));
      execute_route(best,accept);
    };
    through_->async_send_goal(request,options);
    return true;
  }

  void score_candidate(unsigned index, const nav_msgs::msg::Path & path)
  {
    const double length = path_length(path);
    bool crossed = false;
    bool valid = !path.poses.empty();
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i-1].pose.position;
      const auto & b = path.poses[i].pose.position;
      if ((a.x < 0.) != (b.x < 0.)) {
        crossed = true;
        valid = valid && ((b.y > 2.1) == (index == 1));
      }
      if (reactive_choice_) {
        for (const auto & m : memory_) {
          if (m.blocked && (now()-m.seen).seconds() < 2.5 && std::hypot(b.x-m.x,b.y-m.y) < .66) {
            valid = false;
          }
        }
      }
    }
    const double penalty = memory_cost(index);
    if (valid && crossed && !(reactive_choice_ && index == 0)) {
      lengths_[index] = length;
      windows_[index] = observation_window(path);
      views_[index] = windows_[index] >= .26;
      if (policy_ == "D" && !reactive_choice_ && (pending(0) || pending(1))) {
        robust_[index] = observation_window(path,true);
        const auto & gate = locations_.at(candidate(index).back());
        double nearest = std::numeric_limits<double>::infinity(), remaining = 0.;
        for (size_t i = path.poses.size()-1; i > 0; --i) {
          const auto & p = path.poses[i].pose.position;
          const auto & prev = path.poses[i-1].pose.position;
          const double d = std::hypot(p.x-gate[0],p.y-gate[1]);
          if (d < nearest) {nearest = d; tail_[index] = remaining;}
          remaining += std::hypot(p.x-prev.x,p.y-prev.y);
        }
      }
      choices_[index] = length / .26 + penalty;
    }
    traffic_notice(route_status_, std::string(index ? "north" : "main") +
      " length=" + std::to_string(length) + " memory=" + std::to_string(penalty) +
      " score=" + std::to_string(choices_[index]));
    if (user_cancel_) {
      checking_path_ = false;
      finish("CANCELED");
    } else if (index == 0 && door_failure_.empty()) {
      request_candidate(1);
    } else {
      select_candidate();
    }
  }

  void select_candidate()
  {
    checking_path_ = false;
    if (user_cancel_) {
      finish("CANCELED");
      return;
    }
    unsigned best = choices_[0] <= choices_[1] ? 0u : 1u;
    if (!std::isfinite(choices_[best])) {
      finish(door_failure_.empty() ?
        (reactive_choice_ ? "BLOCKED" : "NO_CANDIDATE_PATH") : door_failure_);
      return;
    }
    const bool can_observe = !reactive_choice_ && task_.rfind("urgent ", 0) != 0 &&
      task_.rfind("recheck ", 0) != 0 && queued_urgent_.empty() && !held_ &&
      (pending(0) || pending(1));
    if (can_observe && std::isfinite(choices_[1-best]))
    {
      const unsigned base = best, other = 1-base;
      if ((policy_ == "C" || policy_ == "D") && !views_[base] && views_[other] &&
        lengths_[other] <= 1.10*lengths_[base] && choices_[other] <= 1.10*choices_[base])
      {
        best = other;
      }
      traffic_notice(route_status_, "OBSERVE policy=" + policy_ +
        " map=" + std::to_string(bool(map_)) + " range=" + std::to_string(lidar_limit_) +
        " main=" + std::to_string(views_[0]) + " north=" + std::to_string(views_[1]) +
        " main_m=" + std::to_string(windows_[0]) + " north_m=" + std::to_string(windows_[1]) +
        " base=" + std::to_string(base) + " chosen=" + std::to_string(best) +
        " extra_m=" + std::to_string(lengths_[best]-lengths_[base]));
    }
    if (policy_ == "D" && can_observe && map_ &&
      best == (choices_[0] <= choices_[1] ? 0u : 1u))
    {
      traffic_notice(route_status_, "LOCAL base_window=" + std::to_string(windows_[best]) +
        " robust=" + std::to_string(robust_[best]));
      if (robust_[best] < .26 && plan_view(best)) {return;}
    }
    execute_route(best,false);
  }

  void execute_route(unsigned best, bool local)
  {
    checking_path_ = false;
    if (user_cancel_) {finish("CANCELED"); return;}
    if (policy_ == "D" && !reactive_choice_ && activate_urgent()) {return;}
    bypass_ = candidate(best);
    if (local) {bypass_.push_back("@view");}
    bypass_step_ = 0;
    detour_active_ = true;
    departure_ = reactive_choice_ && held_;
    departure_started_ = now();
    traffic_notice(route_status_, std::string("SELECTED ") + (best ? "north" : "main") +
      (local ? " local_view" : reactive_choice_ ? " due_to_hold" :
      (choices_[best] > choices_[1-best] ? " observation_window" : " lowest_feasible_cost")));
    send();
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
    route_decided_ = false;
    door_failure_.clear();
    last_door_side_.clear();
    route_ = std::move(route);
    step_ = 0;
    if (task_ == "patrol") {
      for (auto & m : memory_) {
        m.incident = false;
      }
      resolved_ = false;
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
    route_decided_ = false;
    door_failure_.clear();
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
      checking_path_ || user_cancel_ || waiting_door_ || crossing_door_ || cargo_loaded_ || recheck_observing_)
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
    const bool schedule_recheck = route_selection_ && task_ == "patrol" && result == "SUCCEEDED";
    if (task_ == "patrol") {
      report("PATROL_FINISHED", result);
    }
    if (task_.rfind("recheck ", 0) == 0 && result != "RECHECK_FINISHED" &&
      result != "RECHECK_INSUFFICIENT")
    {
      traffic_notice(incidents_, incident_label("INSUFFICIENT", recheck_lane_) + " navigation=" + result);
    }
    recheck_observing_ = false;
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
      route_decided_ = false;
      door_failure_.clear();
      handoff_timed_out_ = suspended_->handoff_timed_out;
      suspended_.reset();
      report("TASK_RESTORED", label());
      send();
    } else if (!activate_urgent() && schedule_recheck) {
      for (unsigned i = 0; i < memory_.size(); ++i) {
        if (memory_[i].incident) {
          recheck_lane_ = i;
          const std::string name = i ? "north_west" :
            (memory_[i].x < 0. ? "inspect_main_west" : "inspect_main_east");
          traffic_notice(incidents_, incident_label("RECHECK_SCHEDULED", i) + " view=" + name);
          start(i ? "recheck north" : "recheck main", {name});
          return;
        }
      }
      if (resolved_) {report("RECHECK_SKIPPED", "patrol");}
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
    if (route_selection_ && !route_decided_ && task_ != "door_cross" && choose_route(false)) {
      return;
    }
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
    if (route_selection_ && detour_active_ && (!facility_door_ || !door_waypoint)) {
      const auto & from = destination == "@view" ? viewpoint_ : locations_.at(destination);
      const auto & next = bypass_step_ + 1 < bypass_.size() ? bypass_[bypass_step_ + 1] : route_[step_];
      const auto & to = next == "@view" ? viewpoint_ : locations_.at(next);
      const double yaw = std::atan2(to[1] - from[1], to[0] - from[0]);
      goal.pose.pose.orientation.z = std::sin(yaw / 2);
      goal.pose.pose.orientation.w = std::cos(yaw / 2);
    }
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
        const auto & point = feedback_pose_.pose.position;
        if (crossing_door_ && have_pose_ && std::abs(point.x) < .32 &&
          std::abs(point.y - 2.75) < .40)
        {
          saw_door_crossing_ = true;
        }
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
      const bool preempt_now = !queued_urgent_.empty() && !held_ && !departure_ &&
        !crossing_door_ && !cargo_loaded_;
      if ((held_ && !departure_) || user_cancel_ || preempt_now) {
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
        if (!detour_active_ && task_.rfind("recheck ", 0) == 0) {
          begin_recheck_observation();
          return;
        }
        if (facility_door_) {
          last_door_side_ = door_waypoint ? destination : "";
          if (crossing_door_) {
            crossing_door_ = false;
            report(saw_door_crossing_ ? "DOOR_PASSED" : "DOOR_BYPASSED", label());
            door_request_->publish(String().set__data("close"));
            if (!saw_door_crossing_ && task_ == "door_cross") {
              finish("FAILED_DOOR_NOT_CROSSED");
              return;
            }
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
        route_decided_ = false;
        door_failure_.clear();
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
  struct TrafficMemory
  {
    bool blocked{false}, incident{false}, person{}, departed{}, logged_hit{};
    double origin_x{}, origin_y{}, event_x{}, event_y{};
    std::size_t event_step{};
    unsigned fresh{};
    rclcpp::Time last_scan{0, 0, RCL_ROS_TIME};
    rclcpp::Time incident_at{0, 0, RCL_ROS_TIME};
    double x{}, y{}, wait{};
    unsigned count{}, clear{};
    rclcpp::Time seen{0, 0, RCL_ROS_TIME};
  };
  std::array<double, 2> windows_{}, robust_{}, tail_{};
  std::vector<double> viewpoint_;
  std::array<double, 2> lengths_{};
  std::array<bool, 2> views_{};
  bool resolved_{false};
  std::string policy_;
  double lidar_limit_{};
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  bool recheck_observing_{false};
  unsigned recheck_lane_{0}, recheck_matches_{0};
  rclcpp::Time recheck_start_{0, 0, RCL_ROS_TIME}, recheck_until_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<String>::SharedPtr incidents_;
  std::array<TrafficMemory, 2> memory_;
  std::array<double, 2> choices_;
  bool route_selection_{false}, memory_enabled_{true}, route_decided_{false};
  bool choice_west_{true}, reactive_choice_{false};
  double memory_tau_{110.};
  rclcpp_action::Client<Through>::SharedPtr through_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<String>::SharedPtr route_status_, memory_status_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr clearance_scan_;
  bool cargo_loaded_{false};
  rclcpp::Publisher<String>::SharedPtr cargo_;
  bool facility_door_{false}, waiting_door_{false}, crossing_door_{false}, saw_door_crossing_{false};
  std::string last_door_side_, door_failure_;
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
