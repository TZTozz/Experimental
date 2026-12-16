#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "lifecycle_msgs/msg/transition.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

class MoveAction : public plansys2::ActionExecutorClient
{
public:
  MoveAction()
  : plansys2::ActionExecutorClient("move_to"),
    progress_(0.0),
    goal_sent_(false),
    nav_finished_(false),
    nav_succeeded_(false),
    initial_dist_(-1.0)
  {
    nav2_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    progress_ = 0.0;
    goal_sent_ = false;
    nav_finished_ = false;
    nav_succeeded_ = false;
    initial_dist_ = -1.0;
    return plansys2::ActionExecutorClient::on_activate(previous_state);
  }

private:
  void do_work() override
  {
    auto args = get_arguments();
    if (args.size() < 3) {
      RCLCPP_ERROR(get_logger(), "Not enough arguments (%zu)", args.size());
      finish(false, 0.0, "Insufficient arguments");
      return;
    }

    std::string wp_to_navigate = args[2];
    double goal_x = 0.0, goal_y = 0.0;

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

    if (!goal_sent_) {
      if (!nav2_client_->wait_for_action_server(1s)) {
        RCLCPP_WARN(get_logger(), "NavigateToPose server not ready");
        return;
      }

      geometry_msgs::msg::PoseStamped goal_pose;
      goal_pose.header.frame_id = "map";
      goal_pose.header.stamp = this->now();
      goal_pose.pose.position.x = goal_x;
      goal_pose.pose.position.y = goal_y;
      goal_pose.pose.orientation.w = 1.0;

      auto goal_msg = NavigateToPose::Goal();
      goal_msg.pose = goal_pose;

      rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
      options.feedback_callback =
        [this, wp_to_navigate](
          GoalHandleNav::SharedPtr,
          const std::shared_ptr<const NavigateToPose::Feedback> feedback)
        {
          double rem = feedback->distance_remaining;
          if (initial_dist_ < 0.0 && rem > 0.0) {
            initial_dist_ = rem;
          }
          if (initial_dist_ > 0.0) {
            progress_ = std::clamp(1.0 - (rem / initial_dist_), 0.0, 0.99);
          }
          send_feedback(progress_, "Moving to " + wp_to_navigate);
        };

      options.result_callback =
        [this, wp_to_navigate](const GoalHandleNav::WrappedResult & result)
        {
          nav_finished_ = true;
          nav_succeeded_ = (result.code == rclcpp_action::ResultCode::SUCCEEDED);
          if (!nav_succeeded_) {
            RCLCPP_ERROR(get_logger(), "Navigation failed to %s", wp_to_navigate.c_str());
          }
        };

      nav2_client_->async_send_goal(goal_msg, options);
      goal_sent_ = true;
      return;
    }

    if (nav_finished_) {
      if (nav_succeeded_) {
        RCLCPP_INFO(get_logger(), "Reached waypoint: %s", wp_to_navigate.c_str());
        finish(true, 1.0, "Move completed");
      } else {
        finish(false, progress_, "Move failed");
      }
    }
  }

  float progress_;
  bool goal_sent_;
  bool nav_finished_;
  bool nav_succeeded_;
  double initial_dist_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "move_to"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}