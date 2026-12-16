#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "aruco_opencv_msgs/msg/aruco_detection.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using GetClue = treasure_hunt_interfaces::srv::GetClue;
using namespace std::chrono_literals;

class ReadClueAction : public plansys2::ActionExecutorClient
{
public:
  ReadClueAction()
  : plansys2::ActionExecutorClient("read_clue"),
    progress_(0.0),
    detected_id_(-1),
    request_sent_(false),
    response_received_(false),
    valid_(false)
  {
    this->set_parameter(rclcpp::Parameter("rate", 2.0));

    aruco_sub_ = this->create_subscription<aruco_opencv_msgs::msg::ArucoDetection>(
      "/aruco_detections", 10,
      std::bind(&ReadClueAction::aruco_callback, this, std::placeholders::_1));

    getclue_client_ = this->create_client<GetClue>("get_clue");
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    if (!problem_expert_) {
      problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    }
    progress_ = 0.0;
    request_sent_ = false;
    response_received_ = false;
    valid_ = false;
    clue_locations_.clear();
    key_location_.clear();
    treasure_location_.clear();

    return plansys2::ActionExecutorClient::on_activate(previous_state);
  }

private:
  static std::string normalize_loc(std::string s)
  {
    s.erase(
      std::remove_if(s.begin(), s.end(), [](unsigned char c) { return std::isspace(c); }),
      s.end());
    std::transform(
      s.begin(), s.end(), s.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
  }

  static int expected_marker_for_loc(const std::string & loc)
  {
    if (loc == "a") return 1;
    if (loc == "b") return 2;
    if (loc == "c") return 3;
    if (loc == "d") return 4;
    return -1;
  }

  void aruco_callback(const aruco_opencv_msgs::msg::ArucoDetection::SharedPtr msg)
  {
    if (!msg->markers.empty()) {
      detected_id_ = static_cast<int>(msg->markers[0].marker_id);
    }
  }

  void do_work() override
  {
    auto args = get_arguments();
    if (args.size() < 2) {
      finish(false, 0.0, "Insufficient arguments for read_clue");
      return;
    }

    int expected_id = expected_marker_for_loc(normalize_loc(args[1]));
    int marker_id = (detected_id_ == expected_id) ? detected_id_ : expected_id;

    if (!request_sent_) {
      if (!getclue_client_->wait_for_service(1s)) {
        RCLCPP_WARN(get_logger(), "Waiting for /get_clue service...");
        return;
      }

      auto request = std::make_shared<GetClue::Request>();
      request->marker_id = marker_id;

      request_sent_ = true;
      getclue_client_->async_send_request(
        request,
        [this](rclcpp::Client<GetClue>::SharedFuture future)
        {
          auto response = future.get();
          valid_ = response->valid;
          location_ = response->location;
          description_ = response->description;
          clue_locations_ = response->clue_locations;
          key_location_ = response->key_location;
          treasure_location_ = response->treasure_location;
          response_received_ = true;
          RCLCPP_INFO(
            get_logger(), "Clue from %s: %s",
            location_.c_str(), description_.c_str());
        });

      send_feedback(0.5, "Querying oracle");
      return;
    }

    if (!response_received_) {
      send_feedback(0.7, "Waiting for oracle response");
      return;
    }

    if (!valid_) {
      RCLCPP_ERROR(get_logger(), "Oracle returned valid=false for marker %d", marker_id);
      finish(false, 0.0, "Invalid marker ID");
      return;
    }

    for (const auto & entry : clue_locations_) {
      std::stringstream ss(entry);
      std::string item;
      while (std::getline(ss, item, ',')) {
        std::string loc = normalize_loc(item);
        if (!loc.empty()) {
          RCLCPP_INFO(get_logger(), "Adding predicate: (target %s)", loc.c_str());
          problem_expert_->addPredicate(plansys2::Predicate("(target " + loc + ")"));
        }
      }
    }

    std::string key_loc = normalize_loc(key_location_);
    if (!key_loc.empty()) {
      RCLCPP_INFO(get_logger(), "Adding predicates: (key_at %s) (target %s)", key_loc.c_str(), key_loc.c_str());
      problem_expert_->addPredicate(plansys2::Predicate("(key_at " + key_loc + ")"));
      problem_expert_->addPredicate(plansys2::Predicate("(target " + key_loc + ")"));
    }

    std::string treasure_loc = normalize_loc(treasure_location_);
    if (!treasure_loc.empty()) {
      RCLCPP_INFO(get_logger(), "Adding predicates: (treasure_at %s) (target %s)", treasure_loc.c_str(), treasure_loc.c_str());
      problem_expert_->addPredicate(plansys2::Predicate("(treasure_at " + treasure_loc + ")"));
      problem_expert_->addPredicate(plansys2::Predicate("(target " + treasure_loc + ")"));
    }

    finish(true, 1.0, "ReadClue completed");
  }

  float progress_;
  int detected_id_;
  bool request_sent_;
  bool response_received_;
  bool valid_;

  rclcpp::Subscription<aruco_opencv_msgs::msg::ArucoDetection>::SharedPtr aruco_sub_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  rclcpp::Client<GetClue>::SharedPtr getclue_client_;

  std::string location_;
  std::string description_;
  std::vector<std::string> clue_locations_;
  std::string key_location_;
  std::string treasure_location_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ReadClueAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "read_clue"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}