#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "std_msgs/msg/int32.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using GetClue = treasure_hunt_interfaces::srv::GetClue;

class ReadClueAction : public plansys2::ActionExecutorClient
{
public:
  ReadClueAction()
  : plansys2::ActionExecutorClient("read_clue"),
    detected_id_(-1),
    queried_marker_id_(-1),
    request_gen_(0),
    request_sent_(false),
    response_received_(false),
    valid_(false),
    key_here_(false),
    treasure_here_(false)
  {
    this->declare_parameter<std::string>("detected_marker_topic", "/detected_marker_id");
    this->declare_parameter<std::string>("get_clue_service", "/get_clue");
    this->declare_parameter<double>("marker_wait_timeout_sec", 5.0);

    const std::string marker_topic = this->get_parameter("detected_marker_topic").as_string();
    const std::string get_clue_srv = this->get_parameter("get_clue_service").as_string();
    marker_wait_timeout_sec_ = this->get_parameter("marker_wait_timeout_sec").as_double();

    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    marker_id_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      marker_topic, latched_qos,
      std::bind(&ReadClueAction::marker_id_callback, this, std::placeholders::_1));

    getclue_client_ = this->create_client<GetClue>(get_clue_srv);
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    if (!problem_expert_) {
      problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    }
    ++request_gen_;
    activate_time_ = this->now();
    queried_marker_id_ = -1;
    request_sent_ = false;
    response_received_ = false;
    valid_ = false;
    key_here_ = false;
    treasure_here_ = false;
    location_.clear();
    description_.clear();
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

  void marker_id_callback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    detected_id_ = msg->data;
  }

  void do_work() override
  {
    auto args = get_arguments();
    if (args.size() < 2) {
      finish(false, 0.0, "Insufficient arguments for read_clue");
      return;
    }

    if (!request_sent_) {
      if (detected_id_ < 0) {
        if ((this->now() - activate_time_).seconds() > marker_wait_timeout_sec_) {
          RCLCPP_ERROR(get_logger(), "Timed out waiting for detected marker ID");
          finish(false, 0.0, "No detected marker ID received");
          return;
        }
        send_feedback(0.1, "Waiting for detected marker ID");
        return;
      }

      if (!getclue_client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "Waiting for get_clue service...");
        send_feedback(0.2, "Waiting for oracle service");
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
          location_ = response->location;
          description_ = response->description;
          clue_locations_ = response->clue_locations;
          key_location_ = response->key_location;
          treasure_location_ = response->treasure_location;
          key_here_ = response->key_here;
          treasure_here_ = response->treasure_here;
          response_received_ = true;
          RCLCPP_INFO(
            get_logger(), "Clue from %s (marker %d): %s",
            location_.c_str(), queried_marker_id_, description_.c_str());
        });

      send_feedback(0.5, "Querying oracle");
      return;
    }

    if (!response_received_) {
      send_feedback(0.7, "Waiting for oracle response");
      return;
    }

    if (!valid_) {
      RCLCPP_ERROR(get_logger(), "Oracle returned valid=false for marker %d", queried_marker_id_);
      finish(false, 0.0, "Invalid marker ID");
      return;
    }

    const std::string arg_loc = normalize_loc(args[1]);
    const std::string oracle_loc = normalize_loc(location_);
    if (!oracle_loc.empty() && oracle_loc != arg_loc) {
      RCLCPP_WARN(
        get_logger(),
        "Marker %d belongs to oracle location '%s', but read_clue was called at '%s'",
        queried_marker_id_, oracle_loc.c_str(), arg_loc.c_str());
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
    if (key_loc.empty() && key_here_) {
      key_loc = oracle_loc;
    }
    if (!key_loc.empty()) {
      RCLCPP_INFO(
        get_logger(), "Adding predicates: (key_at %s) (target %s)",
        key_loc.c_str(), key_loc.c_str());
      problem_expert_->addPredicate(plansys2::Predicate("(key_at " + key_loc + ")"));
      problem_expert_->addPredicate(plansys2::Predicate("(target " + key_loc + ")"));
    }

    std::string treasure_loc = normalize_loc(treasure_location_);
    if (treasure_loc.empty() && treasure_here_) {
      treasure_loc = oracle_loc;
    }
    if (!treasure_loc.empty()) {
      RCLCPP_INFO(
        get_logger(), "Adding predicates: (treasure_at %s) (target %s)",
        treasure_loc.c_str(), treasure_loc.c_str());
      problem_expert_->addPredicate(plansys2::Predicate("(treasure_at " + treasure_loc + ")"));
      problem_expert_->addPredicate(plansys2::Predicate("(target " + treasure_loc + ")"));
    }

    finish(true, 1.0, "ReadClue completed");
  }

  int detected_id_;
  int queried_marker_id_;
  uint64_t request_gen_;
  bool request_sent_;
  bool response_received_;
  bool valid_;
  bool key_here_;
  bool treasure_here_;
  double marker_wait_timeout_sec_;
  rclcpp::Time activate_time_;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr marker_id_sub_;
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

  if (node->get_parameter("action_name").as_string().empty()) {
    node->set_parameter(rclcpp::Parameter("action_name", "read_clue"));
  }
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}