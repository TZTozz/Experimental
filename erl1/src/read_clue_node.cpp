#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using std::placeholders::_1;
using GetClue = treasure_hunt_interfaces::srv::GetClue;

using namespace std::chrono_literals;

class ReadClueAction : public plansys2::ActionExecutorClient
{
public:
  ReadClueAction()
  : plansys2::ActionExecutorClient("read_clue", 500ms)
  {
    progress_ = 0.0;
  

  // Subscriber to marker_info
  this->declare_parameter<std::string>("marker_info_topic", "marker_info");       //name for declaring, default name
  std::string topic_name;
  this->get_parameter("marker_info_topic", topic_name);

  subscription_ = this->create_subscription<custom_msgs::msg::Box>(topic_name, 10, std::bind(&Velocity::info_callback, this, _1));

  getclue_client_ = this->create_client<GetClue>("get_clue");
  };

private:
  void do_work()
  {

    if (!getclue_client_->wait_for_service(std::chrono::seconds(1))) {
        RCLCPP_WARN(this->get_logger(), "Waiting for get_clue service...");
        return;
    }

    auto request = std::make_shared<GetClue::Request>();
    request-> marker_id = id_;

    auto result_future = getclue_client_->async_send_request(
        request,
        [this](rclcpp::Client<GetClue>::SharedFuture future)
        {
          auto response = future.get();
          valid_ = response->valid;
          location_ = response->location;
          description_ = response->description;
          clue_locations_ = response->clue_locations;
          key_location_ = response->key_location;
          key_here_ = response->key_here;
          treasure_here_ = response->treasure_here;
          RCLCPP_INFO(this->get_logger(), "Received clue information for marker %d", id_);
        });

    if (valid_ == false)
    {
      RCLCPP_WARN(this->get_logger(), "ID is not part of treasure hunt %d", id_);
      send_feedback(progress_, "ReadClue running");
    }
    else
    {
      problem_expert -> addPredicate(plansys2::Predicate("(target clue_location_)"));
      problem_expert -> addPredicate(plansys2::Predicate("(key_at key_location_)"));
      problem_expert -> addPredicate(plansys2::Predicate("(treasure_at treasure_here_)"));
      finish(true, 1.0, "ReadClue completed");

      progress_ = 0.0;
      std::cout << std::endl;
    }

    std::cout << "\r\e[K" << std::flush;
    std::cout << "Reading clue ... [" << std::min(100.0, progress_ * 100.0) << "%]  " <<
      std::flush;
  }

  


  void info_callback(const custom_msgs::msg::Box::SharedPtr msg){
    RCLCPP_INFO(this->get_logger(), "Info marker: %d,\nPose: %d, %d \nDistance: %f m", msg->id, msg->cx, msg->cy, msg->d);
    ux_ = msg->cx;
    uy_ = msg->cy;
    d_ = msg->d;
    id_ = msg->id;

  }

  float progress_;
  rclcpp::Subscription<custom_msgs::msg::Box>::SharedPtr subscription_;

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
