#include "plansys2_pddl_parser/Utils.hpp"
#include "plansys2_msgs/msg/plan.hpp"
#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_planner/PlannerClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <iostream>
#include <memory>
#include <set>
#include <string>
#include <thread>

using namespace std::chrono_literals;

class Controller : public rclcpp::Node
{
public:
  Controller() : rclcpp::Node("controller") {}

  void init()
  {
    domain_expert_ = std::make_shared<plansys2::DomainExpertClient>(shared_from_this());
    planner_client_ = std::make_shared<plansys2::PlannerClient>(shared_from_this());
    problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    executor_client_ = std::make_shared<plansys2::ExecutorClient>(shared_from_this());
  }

  bool execute_and_wait(const plansys2_msgs::msg::Plan & plan)
  {
    if (!executor_client_->start_plan_execution(plan)) {
      RCLCPP_ERROR(get_logger(), "Failed to start plan execution");
      return false;
    }

    rclcpp::Rate rate(5);
    while (rclcpp::ok() && executor_client_->execute_and_check_plan()) {
      rclcpp::spin_some(shared_from_this());
      rate.sleep();
    }

    auto result = executor_client_->getResult();
    return result.has_value() &&
           result.value().result == plansys2_msgs::action::ExecutePlan::Result::SUCCESS;
  }

  void run_mission()
  {
    while (rclcpp::ok()) {
      // 1. Try to plan for the real mission goal: (treasure_found)
      problem_expert_->setGoal(
        plansys2::Goal(parser::pddl::fromString("(and (treasure_found))")));

      auto domain = domain_expert_->getDomain();
      auto problem = problem_expert_->getProblem();
      auto final_plan = planner_client_->getPlan(domain, problem);

      if (final_plan.has_value()) {
        RCLCPP_INFO(get_logger(), "Found plan to claim treasure! Executing...");
        if (execute_and_wait(final_plan.value())) {
          RCLCPP_INFO(get_logger(), "Treasure claimed! Mission complete.");
        } else {
          RCLCPP_ERROR(get_logger(), "Failed while executing final treasure plan.");
        }
        return;
      }

      // 2. Otherwise, gather unread target locations: { l | (target l) and not (clue_read l) }
      std::set<std::string> targets;
      std::set<std::string> read_clues;

      for (const auto & pred : problem_expert_->getPredicates()) {
        if (pred.name == "target" && !pred.parameters.empty()) {
          targets.insert(pred.parameters[0].name);
        } else if (pred.name == "clue_read" && !pred.parameters.empty()) {
          read_clues.insert(pred.parameters[0].name);
        }
      }

      std::string goal_terms;
      for (const auto & loc : targets) {
        if (read_clues.find(loc) == read_clues.end()) {
          goal_terms += " (clue_read " + loc + ")";
        }
      }

      if (goal_terms.empty()) {
        RCLCPP_ERROR(get_logger(), "No unread clues left and no plan to treasure_found.");
        return;
      }

      std::string explore_goal = "(and" + goal_terms + ")";
      RCLCPP_INFO(get_logger(), "Planning exploration goal: %s", explore_goal.c_str());

      problem_expert_->setGoal(
        plansys2::Goal(parser::pddl::fromString(explore_goal)));

      problem = problem_expert_->getProblem();
      auto explore_plan = planner_client_->getPlan(domain, problem);

      if (!explore_plan.has_value()) {
        RCLCPP_ERROR(get_logger(), "Could not find exploration plan for %s", explore_goal.c_str());
        return;
      }

      if (!execute_and_wait(explore_plan.value())) {
        RCLCPP_ERROR(get_logger(), "Exploration plan execution failed.");
        return;
      }
    }
  }

private:
  std::shared_ptr<plansys2::DomainExpertClient> domain_expert_;
  std::shared_ptr<plansys2::PlannerClient> planner_client_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  std::shared_ptr<plansys2::ExecutorClient> executor_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Controller>();
  node->init();
  node->run_mission();
  rclcpp::shutdown();
  return 0;
}