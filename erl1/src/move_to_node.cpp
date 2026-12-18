#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include <memory>
#include <chrono>
#include <string>
#include <algorithm>
#include <cstdint>
#include <cmath>

using namespace std::chrono_literals;

class MoveAction : public plansys2::ActionExecutorClient
{
public:
  MoveAction()
  : plansys2::ActionExecutorClient("move"), progress_(0.0), goal_sent_(false)
  {
    odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&MoveAction::odom_callback, this, std::placeholders::_1)
    );

    nav2_node_ = rclcpp::Node::make_shared("move_action_nav2_client");
    nav2_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      nav2_node_, "navigate_to_pose"
    );
  }

  // rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  // on_activate(const rclcpp_lifecycle::State & previous_state) override
  // {
  //   ++goal_seq_;
  //   goal_sent_ = false;
  //   nav_finished_ = false;
  //   nav_succeeded_ = false;
  //   progress_ = 0.0;
  //   return ActionExecutorClient::on_activate(previous_state);
  // }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  // called when move_to ends, fails or is cancelled
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    if (nav2_client_->action_server_is_ready()) {
      nav2_client_->async_cancel_all_goals();
    }
    goal_sent_ = false;
    return ActionExecutorClient::on_deactivate(previous_state);
  }

private:
  void do_work() override
  {
    auto args = get_arguments();
    if (args.size() < 3) {
      RCLCPP_ERROR(
        get_logger(), "Not enough arguments (%zu): %s %s",
        args.size(),
        args.size() > 0 ? args[0].c_str() : "none",
        args.size() > 1 ? args[1].c_str() : "none");
      finish(false, 0.0, "Insufficient arguments");
      return;
    }

    std::string wp_to_navigate = args[2];

    double goal_x, goal_y;
    if (wp_to_navigate == "start") {
      goal_x = 0.0;
      goal_y = -2.0;
    } else if (wp_to_navigate == "a") {
      goal_x = -6.0;
      goal_y = -6.0;
    } else if (wp_to_navigate == "b") {
      goal_x = 6.0;
      goal_y = 6.0;
    } else if (wp_to_navigate == "c") {
      goal_x = 6.0;
      goal_y = -6.0;
    } else if (wp_to_navigate == "d") {
      goal_x = -6.0;
      goal_y = 6.0;
    } else {
      RCLCPP_ERROR(get_logger(), "Unknown waypoint: %s", wp_to_navigate.c_str());
      finish(false, 0.0, "Unknown waypoint");
      return;
    }
    // SLAM map starts at the spawn point (0, -2)
    goal_y += 2.0;

    if (!goal_sent_) {
      if (!nav2_client_->wait_for_action_server(1s)) {
        RCLCPP_WARN(get_logger(), "NavigateToPose server not ready");
        return;
      }

      geometry_msgs::msg::PoseStamped goal_pose;
      goal_pose.header.frame_id = "map";
      goal_pose.pose.position.x = goal_x;
      goal_pose.pose.position.y = goal_y;
      goal_pose.pose.orientation.w = 1.0;

      auto goal_msg = nav2_msgs::action::NavigateToPose::Goal();
      goal_msg.pose = goal_pose;

      uint64_t seq = ++goal_seq_;  // <-- save ticket number for this specific goal
      nav_finished_  = false; 
      nav_succeeded_ = false;
      progress_      = 0.0;
      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions send_goal_options;
      send_goal_options.result_callback =
        [this, wp_to_navigate, seq](const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result)
        {
          if (seq != goal_seq_) {
            return;  // <-- drop stale callback from an earlier waypoint
          }
          nav_finished_ = true;
          if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            nav_succeeded_ = true;
          } else {
            nav_succeeded_ = false;
            RCLCPP_ERROR(get_logger(), "Navigation failed: %s", wp_to_navigate.c_str());
          }
        };


      send_goal_options.goal_response_callback =
      [this](const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr & handle)
      {
        if (!handle) {
          RCLCPP_WARN(get_logger(), "Goal rejected, retrying");
          goal_sent_ = false;   // send it again on the next cycle
        }
      };

      nav2_client_->async_send_goal(goal_msg, send_goal_options);
      goal_sent_ = true;

      start_x_ = current_x_;
      start_y_ = current_y_;
    }

    rclcpp::spin_some(nav2_node_);

    if (nav_finished_) {
      goal_sent_ = false;
      if (nav_succeeded_) {
        progress_ = 1.0;
        send_feedback(progress_, "Reached " + wp_to_navigate);
        RCLCPP_INFO(get_logger(), "Reached waypoint: %s", wp_to_navigate.c_str());
        finish(true, 1.0, "Move completed");
      } else {
        finish(false, progress_, "Move failed");
      }
      return;
    }

    // Feedback
    double total_dist = std::hypot(goal_x - start_x_, goal_y - start_y_);
    double rem_dist   = std::hypot(goal_x - current_x_, goal_y - current_y_);
    progress_ = total_dist > 0.0 ? 1.0 - std::min(rem_dist / total_dist, 1.0) : 1.0;

    send_feedback(progress_, "Moving to " + wp_to_navigate);

    if (rem_dist < 0.6) {
      if (nav2_client_->action_server_is_ready()) {
        nav2_client_->async_cancel_all_goals();
      }
      goal_sent_ = false;
      progress_ = 1.0;
      send_feedback(progress_, "Moving to " + wp_to_navigate);
      RCLCPP_INFO(get_logger(), "Reached waypoint: %s", wp_to_navigate.c_str());
      finish(true, 1.0, "Move completed");    // End of the action
    }
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;
  }

  float progress_;
  bool goal_sent_;
  bool nav_finished_ = false;
  bool nav_succeeded_ = false;
  uint64_t goal_seq_ = 0;
  double start_x_ = 0.0, start_y_ = 0.0;
  double current_x_ = 0.0, current_y_ = 0.0;

  rclcpp::Node::SharedPtr nav2_node_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav2_client_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "move_to"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  // node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);  //Active from Plan2sys

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}