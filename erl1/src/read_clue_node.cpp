#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"
// #include "std_msgs/msg/int32.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"
#include "plansys2_msgs/msg/node.hpp"
#include "aruco_opencv_msgs/msg/aruco_detection.hpp"
#include <algorithm> 
#include <cctype>

using std::placeholders::_1;
using GetClue = treasure_hunt_interfaces::srv::GetClue;

using namespace std::chrono_literals;

class ReadClueAction : public plansys2::ActionExecutorClient
{
  public:
    ReadClueAction() : plansys2::ActionExecutorClient("read_clue")
    {
      progress_ = 0.0;
    
      this->set_parameter(rclcpp::Parameter("rate", 2.0));

      // Subscriber to marker_info
      this->declare_parameter<std::string>("marker_info_topic", "marker_info");       //name for declaring, default name
      std::string topic_name;
      this->get_parameter("marker_info_topic", topic_name);

      subscription_ = this->create_subscription<aruco_opencv_msgs::msg::ArucoDetection>(
        "/aruco_detections",
        rclcpp::SensorDataQoS(),
        std::bind(&ReadClueAction::info_callback, this, std::placeholders::_1));

      getclue_client_ = this->create_client<GetClue>("get_clue");
    }

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_activate(const rclcpp_lifecycle::State & previous_state) override
    {
      if (!problem_expert) {   // create it only once
        problem_expert = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
      }
      progress_ = 0.0;         // restart progress on every execution
      id_received_ = false;    
      request_sent_ = false;

      return plansys2::ActionExecutorClient::on_activate(previous_state);
    }

  private:
    void do_work()
    {
      if (!id_received_) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Waiting for marker detection...");
        return;
      }

      if (!getclue_client_->wait_for_service(std::chrono::seconds(1))) {
        RCLCPP_WARN(this->get_logger(), "Waiting for get_clue service...");
        return;
      }

      if (!request_sent_) {
        request_sent_ = true;
        auto request = std::make_shared<GetClue::Request>();
        request->marker_id = id_;

        getclue_client_->async_send_request(
          request,
          [this](rclcpp::Client<GetClue>::SharedFuture future)
          {
            auto response = future.get();
            if (!response->valid) {
              RCLCPP_WARN(this->get_logger(), "ID %d is not part of treasure hunt", id_);
              finish(false, 1.0, "Invalid marker ID");
              return;
            }

            // check on  clue_locations
            for (const auto & loc : response->clue_locations) {
              if (!loc.empty()) {
                problem_expert->addPredicate(plansys2::Predicate("(target " + to_lower(loc) + ")"));
              }
            }

            // check key existence
            if (!response->key_location.empty()) {
              problem_expert->addPredicate(plansys2::Predicate("(key_at " + to_lower(response->key_location) + ")"));
            }

            // check treasure
            if (!response->treasure_location.empty()) {
              problem_expert->addPredicate(plansys2::Predicate("(treasure_at " + to_lower(response->treasure_location) + ")"));
            }

            finish(true, 1.0, "ReadClue completed");
          });
      }

      send_feedback(0.5, "ReadClue running");
    }
    

    // save marker id
    void info_callback(const aruco_opencv_msgs::msg::ArucoDetection::SharedPtr msg)
    {
      if (!msg->markers.empty()) {
        id_ = msg->markers[0].marker_id;
        id_received_ = true;
      }
    }

    std::string to_lower(std::string s)
    {
      std::transform(s.begin(), s.end(), s.begin(),
                    [](unsigned char c){ return std::tolower(c); });
      return s;
    }

    float progress_;
    // rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_;
    rclcpp::Subscription<aruco_opencv_msgs::msg::ArucoDetection>::SharedPtr subscription_;
    std::shared_ptr<plansys2::ProblemExpertClient> problem_expert;
    int id_;
    rclcpp::Client<GetClue>::SharedPtr getclue_client_;
    bool valid_;
    std::string location_;
    std::string description_;
    std::vector<std::string> clue_locations_;
    std::string key_location_;
    bool key_here_;
    bool treasure_here_;  
    bool id_received_ = false;
    bool request_sent_ = false;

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
