#include "plansys2_pddl_parser/Utils.hpp"
#include "plansys2_msgs/msg/action_execution_info.hpp"
#include "plansys2_msgs/msg/plan.hpp"
#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_planner/PlannerClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <chrono>
#include <iostream>
#include <map>
#include <memory>
#include <ostream>
#include <set>
#include <string>
#include <thread>

using namespace std::chrono_literals;

std::ostream& operator<<(std::ostream& os, const plansys2_msgs::msg::Plan & plan)
{
    os << "Plan:\n";
    for (const auto & item : plan.items) {
        os << "  Action: " << item.action << "\n"
           << "  Duration: " << item.duration << "\n"
           << "  Time: " << item.time << "\n";
    }
    return os;

    
}

// ROS HUMBBLE
// std::ostream& operator<<(std::ostream& os, const plansys2_msgs::action::ExecutePlan_Result & res)
// {
//     os << "ExecutePlan_Result { ";
//     os << "success: " << (res.success ? "true" : "false");
//     os << " }";
//     return os;
// }



class Controller : public rclcpp::Node
{
public:
  Controller(): rclcpp::Node("controller")
  {}

  void init()
  {

    domain_expert_ = std::make_shared<plansys2::DomainExpertClient>(shared_from_this());
    planner_client_ = std::make_shared<plansys2::PlannerClient>(shared_from_this());
    problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    executor_client_ = std::make_shared<plansys2::ExecutorClient>(shared_from_this());

    // action_feedback_sub_ = this->create_subscription<plansys2_msgs::msg::ActionExecutionInfo>(
    //     "/action_execution_info", 10,
    //     std::bind(&Controller::action_feedback_callback, this, std::placeholders::_1));

    
  }


void plan()
{
  auto domain = domain_expert_->getDomain();

  auto execute = [&](const auto & p) {
    if (!executor_client_->start_plan_execution(p)) {
      return false;
    }
    while (rclcpp::ok() && executor_client_->execute_and_check_plan()) {
      rclcpp::spin_some(this->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    auto res = executor_client_->getResult();
    return res.has_value() &&
       res.value().result == plansys2_msgs::action::ExecutePlan::Result::SUCCESS;
  };

  while (rclcpp::ok()) {
    // 1. Try to plan for (treasure_found)
    problem_expert_->setGoal(plansys2::Goal("(and (treasure_found))"));
    auto plan = planner_client_->getPlan(domain, problem_expert_->getProblem());

    if (plan.has_value()) {
      std::cout << plan.value() << std::endl;
      execute(plan.value());
      return;  // done
    }

    RCLCPP_INFO(this->get_logger(), "restating goal");
    // 2. unread = { l | (target l) and not (clue_read l) }
    std::set<std::string> unread, read;
    for (const auto & pred : problem_expert_->getPredicates()) {
      if (pred.parameters.empty()) {
        continue;
      }
      if (pred.name == "target") {
        unread.insert(pred.parameters[0].name);
      } else if (pred.name == "clue_read") {
        read.insert(pred.parameters[0].name);
      }
    }
    for (const auto & loc : read) {
      unread.erase(loc);
    }

    if (unread.empty()) {
      std::cout << "No unread targets left: hunt cannot be completed." << std::endl;
      return;  // fail
    }

    // 3. Plan and execute exploration goal, then loop
    std::string goal = "(and";
    for (const auto & loc : unread) {
      goal += " (clue_read " + loc + ")";
    }
    goal += ")";

    problem_expert_->setGoal(plansys2::Goal(goal));
    auto explore_plan = planner_client_->getPlan(domain, problem_expert_->getProblem());

    if (!explore_plan.has_value()) {
      std::cout << "Could not find plan to reach goal " << goal << std::endl;
      return;  // fail
    }

    std::cout << explore_plan.value() << std::endl;
    if (!execute(explore_plan.value())) {
      std::cout << "Exploration plan failed." << std::endl;
      return;  // fail
    }
  }
}



private:

// void action_feedback_callback(const plansys2_msgs::msg::ActionExecutionInfo::SharedPtr msg)
// {
//     if(msg->action_full_name !=":0"){
//     action_completion_map_[msg->action_full_name] = msg->completion;
//     std::cout << "Action: " << msg->action_full_name
//               << " | Completion: " << (msg->completion * 100.0) << "%"
//               << " | Status: ";
//     switch(msg->status) {
//         case plansys2_msgs::msg::ActionExecutionInfo::NOT_EXECUTED:
//             std::cout << "NOT_EXECUTED"; break;
//         case plansys2_msgs::msg::ActionExecutionInfo::EXECUTING:
//             std::cout << "EXECUTING"; break;
//         case plansys2_msgs::msg::ActionExecutionInfo::SUCCEEDED:
//             std::cout << "SUCCEEDED"; break;
//         case plansys2_msgs::msg::ActionExecutionInfo::FAILED:
//             std::cout << "FAILED"; break;
//         case plansys2_msgs::msg::ActionExecutionInfo::CANCELLED:
//             std::cout << "CANCELLED"; break;
//         default:
//             std::cout << "UNKNOWN"; break;
//     }
//     std::cout << std::endl;
//   }

//     // bool all_done = true;
//     // for (auto & a : action_completion_map_) {
//     //     if (a.second < 1.0) {
//     //         all_done = false;
//     //         break;
//     //     }
//     // }

//     // if (all_done) {
//     //     std::cout << "Everything done!!" << std::endl;
//     //     rclcpp::shutdown();
//     // }
// }
  std::shared_ptr<plansys2::DomainExpertClient> domain_expert_;
  std::shared_ptr<plansys2::PlannerClient> planner_client_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  std::shared_ptr<plansys2::ExecutorClient> executor_client_;
  rclcpp::Subscription<plansys2_msgs::msg::ActionExecutionInfo>::SharedPtr action_feedback_sub_;
  std::map<std::string, float> action_completion_map_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Controller>();
  node->init();
  std::this_thread::sleep_for(std::chrono::seconds(5));
  node->plan();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
