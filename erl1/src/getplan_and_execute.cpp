#include <chrono>
#include <iostream>
#include <map>
#include <memory>
#include <ostream>
#include <set>
#include <string>

// PlanSys2 client headers used to interact with the planning architecture:
// - DomainExpert: stores the PDDL domain (types, predicates, and durative actions)
// - Planner: computes a valid sequence of actions (plan) to reach the current goal
// - ProblemExpert: maintains the current world state (knowledge base predicates and active goal)
// - Executor: dispatches the plan actions to the corresponding ROS 2 ActionExecutorClient nodes
#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"
#include "plansys2_msgs/msg/action_execution_info.hpp"
#include "plansys2_msgs/msg/plan.hpp"
#include "plansys2_pddl_parser/Utils.hpp"
#include "plansys2_planner/PlannerClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

// Helper operator to print the generated PlanSys2 plan in a readable format
std::ostream & operator<<(std::ostream & os, const plansys2_msgs::msg::Plan & plan)
{
  os << "Plan:\n";
  for (const auto & item : plan.items) {
    os << "  Action: " << item.action << "\n"
       << "  Duration: " << item.duration << "\n"
       << "  Time: " << item.time << "\n";
  }
  return os;
}

class Controller : public rclcpp::Node
{
public:
  // Constructor: initializes the ROS 2 node named "controller" and sets the initial state to PLANNING
  Controller()
  : rclcpp::Node("controller"),
    state_(State::PLANNING)
  {}

  // Initialization method (must be called after creating the node's shared_ptr in main(),
  // because shared_from_this() requires the object to already be owned by a shared_ptr)
  void init()
  {
    start_time_ = this->now();

    // 1. Instantiate PlanSys2 service clients
    domain_expert_ = std::make_shared<plansys2::DomainExpertClient>(shared_from_this());
    planner_client_ = std::make_shared<plansys2::PlannerClient>(shared_from_this());
    problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    executor_client_ = std::make_shared<plansys2::ExecutorClient>(shared_from_this());

    // 2. Subscribe to action execution feedback for progress monitoring and logging
    action_feedback_sub_ = this->create_subscription<plansys2_msgs::msg::ActionExecutionInfo>(
      "/action_execution_info", 10,
      std::bind(&Controller::action_feedback_callback, this, std::placeholders::_1));

    // 3. Create a wall timer calling step() every 500 ms (2 Hz).
    // This replaces a single one-shot plan() call and drives the continuous exploration loop.
    timer_ = this->create_wall_timer(
      500ms,
      std::bind(&Controller::step, this));
  }

private:
  // Finite state machine representing the current phase of the mission:
  // - PLANNING: evaluate the knowledge base, set the next goal, and request a plan
  // - EXECUTING: a plan is currently running; monitor it until completion
  // - DONE: mission finished (either treasure claimed or no unexplored targets remain)
  enum class State
  {
    PLANNING,
    EXECUTING,
    DONE
  };

  // Check the ProblemExpert knowledge base to see if (treasure_found) is already true.
  // PlanSys2 adds this predicate automatically as a PDDL effect when claim_treasure succeeds.
  bool is_treasure_found()
  {
    auto predicates = problem_expert_->getPredicates();
    for (const auto & pred : predicates) {
      if (pred.name == "treasure_found") {
        return true;
      }
    }
    return false;
  }

  // Dynamically build a PDDL exploration goal for all target locations whose clues have not been read yet.
  // Example output: "(and (clue_read a) (clue_read b))"
  std::string build_exploration_goal()
  {
    // Retrieve all predicates currently true in the world state
    auto predicates = problem_expert_->getPredicates();
    std::set<std::string> targets;
    std::set<std::string> read_clues;

    // Collect known target locations and locations where clues have already been read
    for (const auto & pred : predicates) {
      if (pred.name == "target" && !pred.parameters.empty()) {
        // pred.parameters[0].name holds the location identifier (e.g., "a")
        targets.insert(pred.parameters[0].name);
      } else if (pred.name == "clue_read" && !pred.parameters.empty()) {
        read_clues.insert(pred.parameters[0].name);
      }
    }

    // Build a conjunctive PDDL goal "(and ...)" containing only unread target locations
    std::string goal_str = "(and";
    bool has_unread = false;

    for (const auto & loc : targets) {
      if (read_clues.find(loc) == read_clues.end()) {
        goal_str += " (clue_read " + loc + ")";
        has_unread = true;
      }
    }
    goal_str += ")";

    // Return an empty string if every known target has already been explored
    return has_unread ? goal_str : "";
  }

  // Core decision-making step:
  // First attempt to plan directly for (treasure_found); if not possible yet,
  // build an exploration goal to read clues from remaining target locations.
  void plan_next_step()
  {
    // STEP 1: Check if the final mission objective has already been achieved
    if (is_treasure_found()) {
      RCLCPP_INFO(this->get_logger(), "Treasure found! Mission accomplished.");
      state_ = State::DONE;
      return;
    }

    // Safety check: wait until PlanSys2 has loaded the PDDL domain
    auto domain = domain_expert_->getDomain();
    if (domain.empty()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Waiting for PlanSys2 domain to become available...");
      return;
    }

    // STEP 2: First attempt — try to plan directly for the main goal (treasure_found).
    // At the start of the mission this fails because (key_at ...) and (treasure_at ...) are unknown,
    // but as soon as read_clue discovers them, this planner call will succeed.
    problem_expert_->setGoal(plansys2::Goal("(treasure_found)"));
    auto problem = problem_expert_->getProblem();
    auto plan = planner_client_->getPlan(domain, problem);

    // STEP 3: Exploration fallback.
    // If !plan.has_value(), the key and/or treasure locations are not known yet.
    if (!plan.has_value()) {
      std::string exp_goal = build_exploration_goal();

      // If exp_goal is empty, all known targets have been visited without finding the treasure
      if (exp_goal.empty()) {
        RCLCPP_INFO(
          this->get_logger(),
          "No plan to treasure and no unread targets left to explore. Stopping mission.");
        state_ = State::DONE;
        return;
      }

      RCLCPP_INFO(
        this->get_logger(),
        "Cannot reach treasure yet. Setting exploration goal: %s", exp_goal.c_str());

      // Override the ProblemExpert goal with the unread (clue_read ...) targets and replan
      problem_expert_->setGoal(plansys2::Goal(exp_goal));
      problem = problem_expert_->getProblem();
      plan = planner_client_->getPlan(domain, problem);
    }

    // STEP 4: Start executing the generated plan
    if (!plan.has_value()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Could not find a valid plan for goal: %s",
        parser::pddl::toString(problem_expert_->getGoal()).c_str());
      return;
    }

    std::cout << plan.value() << std::endl;
    action_completion_map_.clear();

    // Dispatch the plan to the PlanSys2 executor and switch state to EXECUTING
    if (executor_client_->start_plan_execution(plan.value())) {
      state_ = State::EXECUTING;
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to start plan execution.");
    }
  }

  // Timer callback invoked every 500 ms to manage transitions between PLANNING and EXECUTING
  void step()
  {
    // Wait 8 seconds at startup so Nav2, SLAM and Gazebo finish activating
    if ((this->now() - start_time_).seconds() < 8.0) {
        return;
    }
    // Do nothing once the mission has ended
    if (state_ == State::DONE) {
      return;
    }

    // Compute and launch the next plan when in PLANNING state
    if (state_ == State::PLANNING) {
      plan_next_step();
      return;
    }

    // Monitor active plan execution when in EXECUTING state
    if (state_ == State::EXECUTING) {
      // Note: in PlanSys2, execute_and_check_plan() returns TRUE while the plan is still running,
      // and returns FALSE as soon as the plan finishes (either with success or failure).
      if (!executor_client_->execute_and_check_plan()) {
        auto result = executor_client_->getResult();
        if (result.has_value()) {
          bool is_success = (result.value().result == plansys2_msgs::action::ExecutePlan::Result::SUCCESS);
          RCLCPP_INFO(
            this->get_logger(),
            "Plan execution finished (success: %s). Re-evaluating mission state...",
            is_success ? "true" : "false");
        }
        // Switch back to PLANNING: on the next timer tick, the node will read any new predicates
        // added by read_clue and decide whether to claim the treasure or explore further.
        state_ = State::PLANNING;
      }
    }
  }

  // Monitoring callback: prints real-time execution status and completion percentage for each action.
  // NOTE: The previous rclcpp::shutdown() check was removed so the node stays alive across multiple
  // replanning cycles instead of terminating after the first exploration plan.
  void action_feedback_callback(const plansys2_msgs::msg::ActionExecutionInfo::SharedPtr msg)
  {
    if (msg->action_full_name != ":0") {
      action_completion_map_[msg->action_full_name] = msg->completion;
      std::cout << "Action: " << msg->action_full_name
                << " | Completion: " << (msg->completion * 100.0) << "%"
                << " | Status: ";
      switch (msg->status) {
        case plansys2_msgs::msg::ActionExecutionInfo::NOT_EXECUTED:
          std::cout << "NOT_EXECUTED";
          break;
        case plansys2_msgs::msg::ActionExecutionInfo::EXECUTING:
          std::cout << "EXECUTING";
          break;
        case plansys2_msgs::msg::ActionExecutionInfo::SUCCEEDED:
          std::cout << "SUCCEEDED";
          break;
        case plansys2_msgs::msg::ActionExecutionInfo::FAILED:
          std::cout << "FAILED";
          break;
        case plansys2_msgs::msg::ActionExecutionInfo::CANCELLED:
          std::cout << "CANCELLED";
          break;
        default:
          std::cout << "UNKNOWN";
          break;
      }
      std::cout << std::endl;
    }
  }

  rclcpp::Time start_time_;

  // Mission state machine and timer
  State state_;
  rclcpp::TimerBase::SharedPtr timer_;

  // PlanSys2 clients
  std::shared_ptr<plansys2::DomainExpertClient> domain_expert_;
  std::shared_ptr<plansys2::PlannerClient> planner_client_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  std::shared_ptr<plansys2::ExecutorClient> executor_client_;

  // Action feedback subscriber and completion tracking map
  rclcpp::Subscription<plansys2_msgs::msg::ActionExecutionInfo>::SharedPtr action_feedback_sub_;
  std::map<std::string, float> action_completion_map_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Controller>();

  // Initialize PlanSys2 clients and start the mission timer
  node->init();

  // Spin the node to process timer ticks and incoming callbacks
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}