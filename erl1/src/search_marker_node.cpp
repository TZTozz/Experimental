#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "aruco_opencv_msgs/msg/aruco_detection.hpp"

using namespace std::chrono_literals;

class SearchMarkerAction : public plansys2::ActionExecutorClient
{
public:
  SearchMarkerAction()
  : plansys2::ActionExecutorClient("search_marker"),
    marker_found_(false),
    is_active_(false),
    progress_(0.0)
  {
    this->set_parameter(rclcpp::Parameter("rate", 2.0));

    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    aruco_sub_ = this->create_subscription<aruco_opencv_msgs::msg::ArucoDetection>(
      "/aruco_detections",
      rclcpp::SensorDataQoS(),
      std::bind(&SearchMarkerAction::aruco_callback, this, std::placeholders::_1));
  }

  // Discarge all marker and reset flag (called from Play2sys)
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    marker_found_ = false;
    progress_ = 0.0;
    is_active_ = true;
    return ActionExecutorClient::on_activate(previous_state);
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    is_active_ = false;
    stop_robot();
    return ActionExecutorClient::on_deactivate(previous_state);
  }

private:
  void aruco_callback(const aruco_opencv_msgs::msg::ArucoDetection::SharedPtr msg)
  {
    // wait for the activation action 
    if (!is_active_) {
      return;
    }

    if (!msg->markers.empty()) {
      marker_found_ = true;
    }
  }

  void stop_robot()
  {
    geometry_msgs::msg::Twist stop_msg;
    stop_msg.linear.x = 0.0;
    stop_msg.angular.z = 0.0;
    cmd_vel_pub_->publish(stop_msg);
  }

  void do_work()
  {
    if (marker_found_) {
      // stop robot
      stop_robot();

      // notive Play2sys to finded the marker
      finish(true, 1.0, "Marker found");

      is_active_ = false;
      marker_found_ = false;
      progress_ = 0.0;
      std::cout << std::endl;
      return;
    }

    // spinning until see the marker
    geometry_msgs::msg::Twist twist_msg;
    twist_msg.linear.x = 0.0;
    twist_msg.angular.z = 0.5;  // rad/s (puoi regolare la velocità se gira troppo veloce/lento)
    cmd_vel_pub_->publish(twist_msg);

    progress_ = std::min(0.95f, progress_ + 0.01f);
    send_feedback(progress_, "Searching for marker...");

    std::cout << "\r\033[K" << std::flush;
    std::cout << "Searching marker ... [" << std::min(95.0, progress_ * 100.0) << "%]  " <<
    std::flush;
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<aruco_opencv_msgs::msg::ArucoDetection>::SharedPtr aruco_sub_;

  bool marker_found_;
  bool is_active_;
  float progress_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SearchMarkerAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "search_marker"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}