#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "std_msgs/msg/int32.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

#include "std_msgs/msg/bool.hpp"
#include <algorithm>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>

using GetClue = treasure_hunt_interfaces::srv::GetClue;

class ClaimTreasureAction : public plansys2::ActionExecutorClient
{
public:
  ClaimTreasureAction()
  : plansys2::ActionExecutorClient("claim_treasure"),
    progress_(0.0f),
    detected_id_(-1),
    queried_marker_id_(-1),
    request_gen_(0),
    request_sent_(false),
    response_received_(false),
    verified_(false),
    valid_(false),
    treasure_here_(false)
  {
    this->declare_parameter<std::string>("detected_marker_topic", "/detected_marker_id");
    this->declare_parameter<std::string>("get_clue_service", "/get_clue");
    this->declare_parameter<double>("marker_wait_timeout_sec", 5.0);
    this->declare_parameter<double>("progress_step", 0.2);

    const std::string marker_topic = this->get_parameter("detected_marker_topic").as_string();
    const std::string get_clue_srv = this->get_parameter("get_clue_service").as_string();
    marker_wait_timeout_sec_ = this->get_parameter("marker_wait_timeout_sec").as_double();
    progress_step_ = this->get_parameter("progress_step").as_double();

    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    marker_id_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      marker_topic, latched_qos,
      std::bind(&ClaimTreasureAction::marker_id_callback, this, std::placeholders::_1));

    getclue_client_ = this->create_client<GetClue>(get_clue_srv);

    this->declare_parameter<std::string>("treasure_claimed_topic", "/treasure_claimed");
    const std::string claimed_topic = this->get_parameter("treasure_claimed_topic").as_string();

    treasure_claimed_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      claimed_topic, latched_qos);

    std_msgs::msg::Bool reset_msg;
    reset_msg.data = false;
    treasure_claimed_pub_->publish(reset_msg);
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    ++request_gen_;
    activate_time_ = this->now();
    progress_ = 0.0f;
    queried_marker_id_ = -1;
    request_sent_ = false;
    response_received_ = false;
    verified_ = false;
    valid_ = false;
    treasure_here_ = false;

    return plansys2::ActionExecutorClient::on_activate(previous_state);
  }

private:
  void marker_id_callback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    detected_id_ = msg->data;
  }

  void do_work() override
  {
    if (!verified_) {
      if (!request_sent_) {
        if (detected_id_ < 0) {
          if ((this->now() - activate_time_).seconds() > marker_wait_timeout_sec_) {
            RCLCPP_ERROR(get_logger(), "Timed out waiting for detected marker ID");
            finish(false, 0.0, "No detected marker ID received");
            return;
          }
          send_feedback(0.05, "Waiting for detected marker ID");
          return;
        }

        if (!getclue_client_->service_is_ready()) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "Waiting for get_clue service...");
          send_feedback(0.05, "Waiting for oracle service");
          return;
        }

        queried_marker_id_ = detected_id_;
        auto request = std::make_shared<GetClue::Request>();
        request->marker_id = queried_marker_id_;

        request_sent_ = true;
        const uint64_t gen = request_gen_;
        getclue_client_->async_send_request(
          request,
          [this, gen](rclcpp::Client<GetClue>::SharedFuture future)
          {
            if (gen != request_gen_) {
              return;
            }
            auto response = future.get();
            valid_ = response->valid;
            treasure_here_ = response->treasure_here;
            response_received_ = true;
          });

        send_feedback(0.1, "Verifying treasure location with oracle");
        return;
      }

      if (!response_received_) {
        send_feedback(0.1, "Waiting for oracle verification");
        return;
      }

      if (!valid_ || !treasure_here_) {
        RCLCPP_ERROR(
          get_logger(),
          "Cannot claim treasure: marker %d does not have the treasure (valid=%s, treasure_here=%s)",
          queried_marker_id_, valid_ ? "true" : "false", treasure_here_ ? "true" : "false");
        finish(false, 0.0, "Treasure is not at this location");
        return;
      }

      RCLCPP_INFO(get_logger(), "Oracle confirmed treasure is at marker %d", queried_marker_id_);
      verified_ = true;
    }

    progress_ = std::min(1.0f, progress_ + static_cast<float>(progress_step_));
    std::cout << "\r\033[K" << std::flush;
    std::cout << "Claiming treasure ... ["
              << std::min(100.0, static_cast<double>(progress_) * 100.0)
              << "%]  " << std::flush;

    if (progress_ >= 1.0f) {
      std_msgs::msg::Bool claimed_msg;
      claimed_msg.data = true;
      treasure_claimed_pub_->publish(claimed_msg);
      std::cout << std::endl;
      finish(true, 1.0, "Claiming treasure completed");
      return;
    }

    send_feedback(progress_, "Claiming treasure running");
  }

  float progress_;
  int detected_id_;
  int queried_marker_id_;
  uint64_t request_gen_;
  bool request_sent_;
  bool response_received_;
  bool verified_;
  bool valid_;
  bool treasure_here_;
  double marker_wait_timeout_sec_;
  double progress_step_;
  rclcpp::Time activate_time_;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr marker_id_sub_;
  rclcpp::Client<GetClue>::SharedPtr getclue_client_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr treasure_claimed_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ClaimTreasureAction>();

  if (node->get_parameter("action_name").as_string().empty()) {
    node->set_parameter(rclcpp::Parameter("action_name", "claim_treasure"));
  }
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}