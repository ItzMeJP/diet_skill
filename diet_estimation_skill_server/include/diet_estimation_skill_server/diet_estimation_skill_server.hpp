
/**
 * \file diet_estimation_skill_server.hpp
 * \brief DietEstimationSkillServer class declaration
 *
 * @version 2.0
 * @author João Pedro Carvalho de Souza
 */

#ifndef DIET_ESTIMATION_SKILL_SERVER_HPP
#define DIET_ESTIMATION_SKILL_SERVER_HPP

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "diet_estimation_skill_msgs/action/diet_estimation_skill.hpp"
#include "diet_estimation_skill_server/diet_est_heuristic_base.hpp"
#include "diet_estimation_skill_server/diet_estimation_logger.hpp"

#include "diet_estimation_skill_server/heuristics/protein_selector.hpp"
#include "diet_estimation_skill_server/heuristics/fiber_selector.hpp"

#include "common/verbosity_levels.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "diet_estimation_skill_msgs/msg/candidate.hpp"



using namespace std;
using namespace std::chrono_literals;

using DietEstimationSkill = diet_estimation_skill_msgs::action::DietEstimationSkill;
using GoalHandleDietEstimationSkill = rclcpp_action::ServerGoalHandle<DietEstimationSkill>;

namespace diet_estimation_skill
{
  /**
   * @brief DietEstimationSkillServer class that provides a server for handling diet estimation skills.
   *
   * This class defines a ROS 2 action server that listens for diet estimation skill requests, executes
   * the skill, and handles goal acceptance, cancellation, and feedback.
   */
  class DietEstimationSkillServer
  {
  public:

    enum OPERATION_MODE {
      DIRECT,
      PRE_LOAD,
      STANDALONE_RUN
  };

    /**
     * @brief Constructor that receives the node as parameter
     *
     * @param _node Shared pointer to the ROS 2 Node
     */
    explicit DietEstimationSkillServer(const rclcpp::Node::SharedPtr& _node);

    /**
     * @brief Start the skill by creating and activating the action server
     */
    void start();

  private:
    rclcpp::Node::SharedPtr node_;
    std::string package_path_,
                ros_verbosity_level_,
                logs_path_,
                node_timestamp_id_,
                patient_name_;

    int number_of_candidates_ = 0;
    DietEstimationBase::CandidateList candidate_list_;
    DietEstimationBase::ArrPtr estimationPipelineArrPtr_ = std::make_shared<DietEstimationBase::Arr>();
    diet_estimation_skill_msgs::msg::Candidate msg_result_candidate_;

    std::unique_ptr<DietEstimationLogger> logger_;

    rclcpp_action::Server<DietEstimationSkill>::SharedPtr action_server_;



    /**
     * @brief Setup skill configuration from parameter server
     */
    void setupSkillConfigurationFromParameterServer();

    /**
     * @brief Handles the reception of a new goal
     *
     * @param _uuid The unique identifier of the goal
     * @param _goal The goal that was received
     * @return rclcpp_action::GoalResponse The response to the received goal
     */
    rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID & _uuid,
      std::shared_ptr<const DietEstimationSkill::Goal> _goal);

    /**
     * @brief Handles a cancel request for an existing goal
     *
     * @param _goal_handle The goal handle of the goal to be canceled
     * @return rclcpp_action::CancelResponse The response to the cancel request
     */
    rclcpp_action::CancelResponse handle_cancel(
      const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle);


    void is_cancelled(const std::shared_ptr<GoalHandleDietEstimationSkill> goal_handle);

    /**
     * @brief Starts the execution of a goal on a separate thread
     *
     * @param _goal_handle The goal handle of the accepted goal
     */
    void handle_accepted(const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle);

    /**
     * @brief Executes the skill associated with the goal
     *
     * @param _goal_handle The goal handle of the goal to be executed
     */
    void execute(const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle);

    /**
     * @brief Publishes feedback for an ongoing goal
     *
     * @param _goal_handle The goal handle of the goal for which feedback is published
     * @param _percentage The current progress of the goal execution
     * @param _status A string representing the current status of the goal
     */
    void feedback(
      const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle, int _percentage,
      std::string _status);

    /**
     * @brief Marks the goal as succeeded and publishes the result
     *
     * @param _goal_handle The goal handle of the goal to be marked as succeeded
     * @param _status The status message for the succeeded goal (optional)
     * @param _outcome The outcome of the goal execution (default: "succeeded")
     */
    void set_succeeded(
      const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle,
      std::string _status = "", std::string _outcome = "succeeded");

    /**
     * @brief Marks the goal as aborted and publishes the result
     *
     * @param _goal_handle The goal handle of the goal to be marked as aborted
     * @param _status The status message for the aborted goal (optional)
     * @param _outcome The outcome of the goal execution (default: "aborted")
     */
    void set_aborted(
      const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle, std::string _status = "",
      std::string _outcome = "aborted");

    /**
     * @brief Checks if a goal has been canceled
     *
     * @param _goal_handle The goal handle to check for cancellation
     * @return true if the goal has been canceled, false otherwise
     */
    bool check_preemption(const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle);

    /**
     * @brief Execute the load and run mode together
     *
     * @param _goal_handle The goal handle to check for cancellation
     * @return true if the goal has been canceled, false otherwise
     */
    bool executeDirectProcess(    const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle);

    bool readDataCandidatesFromParameterServer();

    /// <summary>
    /// Load the processing pipeline
    /// </summary>
    /// <returns>true if succeeded to load the pipeline, otherwise false </returns>
    bool loadEstimationPipeline ();

    bool runMethods();

    bool getResult();






  };
}

#endif // DIET_ESTIMATION_SKILL_SERVER_HPP