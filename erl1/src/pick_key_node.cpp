#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class PickKeyAction : public plansys2::ActionExecutorClient
{
public:
  PickKeyAction()
  : plansys2::ActionExecutorClient("pick_key")
  {
    set_parameter(rclcpp::Parameter("rate", 2.0)); //500ms in Hz
    progress_ = 0.0;
  }

private:
  void do_work()
  {
    if (progress_ < 1.0) {
      progress_ += 0.05;
      send_feedback(progress_, "Picking key running");
    } else {
      finish(true, 1.0, "Picking key completed");

      progress_ = 0.0;
      std::cout << std::endl;
    }

    std::cout << "\r\033[K" << std::flush;
    std::cout << "Picking key ... [" << std::min(100.0, progress_ * 100.0) << "%]  " <<
      std::flush;
  }

  float progress_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PickKeyAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "pick_key"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}