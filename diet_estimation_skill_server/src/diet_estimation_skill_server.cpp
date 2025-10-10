/**
* @file diet_estimation_skill_server.cpp
 * @brief DietEstimationSkillServer class implementation
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * Implementation of the ROS2 action server for diet estimation skill
 */

#include "diet_estimation_skill_server/diet_estimation_skill_server.hpp"

namespace diet_estimation_skill
{
    /**
     * @brief Constructor for DietEstimationSkillServer
     * 
     * @param _node Shared pointer to ROS2 node
     */
    DietEstimationSkillServer::DietEstimationSkillServer(const rclcpp::Node::SharedPtr& _node)
    {
        node_ = _node;
        package_path_ = ament_index_cpp::get_package_share_directory("diet_estimation_skill_server");

        RCLCPP_INFO(node_->get_logger(), "DietEstimationSkillServer initialized.");
        setupSkillConfigurationFromParameterServer();
    }

    /**
     * @brief Starts the action server
     */
    void DietEstimationSkillServer::start()
    {
        action_server_ = rclcpp_action::create_server<DietEstimationSkill>(
          node_,
          "DietEstimationSkill",
          std::bind(&DietEstimationSkillServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
          std::bind(&DietEstimationSkillServer::handle_cancel, this, std::placeholders::_1),
          std::bind(&DietEstimationSkillServer::handle_accepted, this, std::placeholders::_1));

        RCLCPP_INFO(node_->get_logger(), "Action server started.");
    }

    /**
     * @brief Handles incoming goal requests
     * 
     * @param _uuid Goal unique identifier
     * @param _goal Goal request from client
     * @return GoalResponse ACCEPT_AND_EXECUTE
     */
    rclcpp_action::GoalResponse DietEstimationSkillServer::handle_goal(
      const rclcpp_action::GoalUUID & _uuid,
      std::shared_ptr<const DietEstimationSkill::Goal> _goal)
    {
        RCLCPP_INFO(node_->get_logger(), "Received goal request.");
        (void)_uuid;
        (void)_goal;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    /**
     * @brief Handles goal cancellation requests
     * 
     * @param _goal_handle Goal handle to cancel
     * @return CancelResponse ACCEPT
     */
    rclcpp_action::CancelResponse DietEstimationSkillServer::handle_cancel(
      const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle)
    {
        RCLCPP_INFO(node_->get_logger(), "Received request to cancel goal.");
        (void)_goal_handle;
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    /**
     * @brief Checks if goal was cancelled and handles cancellation
     * 
     * @param _goal_handle Goal handle to check
     */
    void DietEstimationSkillServer::is_cancelled(
        const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle) {

        if (_goal_handle->is_canceling()) {
            auto result = std::make_shared<DietEstimationSkill::Result>();
            result->percentage = 0;
            result->skill_status = "Goal canceled by client request";
            result->outcome = "CANCELED";

            _goal_handle->canceled(result);
            RCLCPP_INFO(node_->get_logger(), result->skill_status.c_str());
        }
    }

    /**
     * @brief Handles accepted goals by spawning execution thread
     * 
     * @param _goal_handle Accepted goal handle
     */
    void DietEstimationSkillServer::handle_accepted(const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle)
    {
        using namespace std::placeholders;
        std::thread
        {
            std::bind(&DietEstimationSkillServer::execute, this, _1), _goal_handle
        }
        .detach();
    }

    /**
     * @brief Publishes feedback to action client
     * 
     * @param _goal_handle Goal handle for feedback
     * @param _percentage Progress percentage (0-100)
     * @param _status Status message
     */
    void DietEstimationSkillServer::feedback(
      const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle, int _percentage,
      std::string _status)
    {
        auto feedback = std::make_shared<DietEstimationSkill::Feedback>();
        auto & feedback_percentage = feedback->percentage;
        auto & feedback_skill_status = feedback->skill_status;

        feedback_percentage = _percentage;
        feedback_skill_status = _status;

        _goal_handle->publish_feedback(feedback);
        RCLCPP_DEBUG(node_->get_logger(), "Publish feedback: %d%% - %s", _percentage, _status.c_str());
    }

    /**
     * @brief Sets goal as succeeded
     * 
     * @param _goal_handle Goal handle to succeed
     * @param _status Success status message (optional)
     * @param _outcome Outcome string (optional)
     */
    void DietEstimationSkillServer::set_succeeded(
      const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle,
      std::string _status, std::string _outcome)
    {
        auto result = std::make_shared<DietEstimationSkill::Result>();
        result->percentage = 100;
        if (_status.empty()) {
            result->skill_status = "DietEstimation Skill: Succeeded";
        } else {
            result->skill_status = _status;
        }
        result->outcome = _outcome;

        _goal_handle->succeed(result);
        RCLCPP_INFO(node_->get_logger(), "Skill executed with success.");
    }

    /**
     * @brief Sets goal as aborted
     * 
     * @param _goal_handle Goal handle to abort
     * @param _status Abort status message (optional)
     * @param _outcome Outcome string (optional)
     */
    void DietEstimationSkillServer::set_aborted(
      const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle, std::string _status,
      std::string _outcome)
    {
        auto result = std::make_shared<DietEstimationSkill::Result>();
        result->percentage = 0;
        if (_status.empty()) {
            result->skill_status = "DietEstimation Skill: Aborted";
        } else {
            result->skill_status = _status;
        }
        result->outcome = _outcome;

        _goal_handle->abort(result);

        RCLCPP_INFO(node_->get_logger(), "Goal Aborted");
    }

    /**
     * @brief Checks if goal is being preempted
     * 
     * @param _goal_handle Goal handle to check
     * @return true if canceling, false otherwise
     */
    bool DietEstimationSkillServer::check_preemption(const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle)
    {
        return _goal_handle->is_canceling();
    }

    /**
     * @brief Sets up skill configuration from ROS parameters
     * 
     * Reads verbosity level and log path, initializes logger
     */
    void DietEstimationSkillServer::setupSkillConfigurationFromParameterServer()
    {
        node_->get_parameter_or("ros_verbosity_level", ros_verbosity_level_, std::string("DEBUG"));
        node_->get_parameter_or("log_folder_path", logs_path_, std::string(""));

        diet_estimation_skill::verbosity_levels::setNodeLoggerLevel(node_, ros_verbosity_level_);

        logger_ = std::make_unique<DietEstimationLogger>(node_, ros_verbosity_level_);
        
        try {
            logger_->setupLogsDirectory(logs_path_);
        } catch (const std::runtime_error& e) {
            RCLCPP_WARN(node_->get_logger(), 
                        "Failed to setup log directory: %s. Continuing without file logging.", 
                        e.what());
        }
    }

    /**
     * @brief Main execution function for the action server
     * 
     * @param _goal_handle Goal handle containing request details
     */
    void DietEstimationSkillServer::execute(const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle)
    {
        RCLCPP_INFO(node_->get_logger(), "Executing skill");
        const auto goal = _goal_handle->get_goal();
        patient_name_ = goal->name;

        feedback(_goal_handle, 0, "Starting operation mode: " +
                 std::to_string(static_cast<int>(goal->operation)));

        bool success = false;

        switch (goal->operation) {
        case OPERATION_MODE::DIRECT:
            success = executeDirectProcess(_goal_handle);
            break;
        default:
            RCLCPP_INFO(node_->get_logger(), "Unknown operation mode");
            set_aborted(_goal_handle, "Unknown operation mode");
            return;
        }

        success ? set_succeeded(_goal_handle) : set_aborted(_goal_handle, "Process failed.");
    }

    /**
     * @brief Executes the direct process workflow
     * 
     * Responsible for executing the workflow, log/output report and feedback update
     * 
     * @param _goal_handle Goal handle for feedback and cancellation check
     * @return true if successful, false otherwise
     */
    bool DietEstimationSkillServer::executeDirectProcess(
        const std::shared_ptr<GoalHandleDietEstimationSkill> _goal_handle) {

        std::string aux_msg;

        // Step 1: Read candidates
        is_cancelled(_goal_handle);
        aux_msg = "Reading candidates from parameter server.";
        RCLCPP_INFO(node_->get_logger(), aux_msg.c_str());
        feedback(_goal_handle, 10, aux_msg);
        if (!readDataCandidatesFromParameterServer()) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to read candidates from parameter server");
            return false;
        }

        // Step 2: Load pipeline
        is_cancelled(_goal_handle);
        aux_msg = "Reading estimation pipeline from parameter server.";
        RCLCPP_INFO(node_->get_logger(), aux_msg.c_str());
        feedback(_goal_handle, 30, aux_msg);
        if (!loadEstimationPipeline()) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to load estimation pipeline from parameter server");
            return false;
        }

        // Step 3: Run pipeline
        is_cancelled(_goal_handle);
        aux_msg = "Running estimation pipeline.";
        RCLCPP_INFO(node_->get_logger(), aux_msg.c_str());
        feedback(_goal_handle, 50, aux_msg);
        if (!runMethods()) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to run estimation pipeline");
            return false;
        }

        // Step 4: Get result
        is_cancelled(_goal_handle);
        aux_msg = "Retrieving result.";
        RCLCPP_INFO(node_->get_logger(), aux_msg.c_str());
        feedback(_goal_handle, 90, aux_msg);
        if (!getResult()) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to get result from estimation pipeline");
            return false;
        }

        is_cancelled(_goal_handle);
        feedback(_goal_handle, 100, aux_msg);

        return true;
    }

    /**
     * @brief Reads candidate data from ROS parameter server
     * 
     * Parses parameters with format: patient_name.candidate_X.field
     * 
     * @return true if candidates loaded successfully, false otherwise
     */
    bool DietEstimationSkillServer::readDataCandidatesFromParameterServer() {

        candidate_list_.clear();

        // Get all params associated with the namespace patient_name_
        auto params = node_->list_parameters({patient_name_}, 0);

        // If failed return false and list all recognized params
        if (params.names.empty()) {
            RCLCPP_DEBUG(node_->get_logger(), "Prefix search failed, listing all parameters");
            params = node_->list_parameters({}, 0);
        }

        // Count all unique candidates
        std::string search_pattern = patient_name_ + ".candidate_";
        std::set<int> candidate_numbers;

        for (const auto& param_name : params.names) {
            if (param_name.find(search_pattern) != std::string::npos) {
                size_t num_start = param_name.find("candidate_") + 10;
                size_t num_end = param_name.find('.', num_start);

                if (num_end != std::string::npos) {
                    try {
                        candidate_numbers.insert(std::stoi(param_name.substr(num_start, num_end - num_start)));
                    } catch (...) {}
                }
            }
        }

        number_of_candidates_ = candidate_numbers.size();

        if (number_of_candidates_ == 0) {
            RCLCPP_ERROR(node_->get_logger(), "No candidates found for %s", patient_name_.c_str());
            return false;
        }

        // Build the candidate database
        for (int candidate_num : candidate_numbers) {
            diet_estimation_skill_msgs::msg::Candidate candidate;
            std::string candidate_name = "candidate_" + std::to_string(candidate_num);
            std::string base_path = patient_name_ + "." + candidate_name;

            // Get each candidate param and check if it is present
            if (!node_->get_parameter(base_path + ".food_name", candidate.food_name)) {
                RCLCPP_ERROR(node_->get_logger(), "Missing parameter 'food_name' for %s", candidate_name.c_str());
                return false;
            }

            if (!node_->get_parameter(base_path + ".gram", candidate.gram)) {
                RCLCPP_ERROR(node_->get_logger(), "Missing parameter 'gram' for %s", candidate_name.c_str());
                return false;
            }

            if (!node_->get_parameter(base_path + ".protein_rate", candidate.protein_rate)) {
                RCLCPP_ERROR(node_->get_logger(), "Missing parameter 'protein_rate' for %s", candidate_name.c_str());
                return false;
            }

            if (!node_->get_parameter(base_path + ".fiber_rate", candidate.fiber_rate)) {
                RCLCPP_ERROR(node_->get_logger(), "Missing parameter 'fiber_rate' for %s", candidate_name.c_str());
                return false;
            }

            // Add the candidate to the list
            DietEstimationBase::CandidateTuple candidate_tuple =
                std::make_tuple(candidate, false, 0.0); // candidate, extrapolation mask, score
            candidate_list_.push_back(candidate_tuple);

            RCLCPP_DEBUG(node_->get_logger(),
                         "%s added: [Name: %s, Gram: %.1f, Protein: %.2f, Fiber: %.2f]",
                         candidate_name.c_str(), candidate.food_name.c_str(),
                         candidate.gram, candidate.protein_rate, candidate.fiber_rate);
        }

        RCLCPP_INFO(node_->get_logger(), "Loaded %zu candidates for %s",
                    candidate_list_.size(), patient_name_.c_str());

        return true;
    }

    /**
     * @brief Loads estimation pipeline from ROS parameters
     * 
     * Reads pipeline configuration with format: patient_name.pipeline.X_method_name
     * 
     * @return true if pipeline loaded successfully, false otherwise
     */
    bool DietEstimationSkillServer::loadEstimationPipeline() {
        RCLCPP_INFO(node_->get_logger(), "Reading pipeline from parameter server");
        estimationPipelineArrPtr_->clear();

        auto all_params = node_->list_parameters({}, 0);
        std::string search_pattern = patient_name_ + ".pipeline.";

        // Map ordenado para manter ordem E detectar duplicados
        std::map<int, std::string> ordered_methods;

        for (const auto& param_name : all_params.names) {
            if (param_name.find(search_pattern) != std::string::npos) {
                size_t method_start = search_pattern.length();
                size_t dot_pos = param_name.find('.', method_start);

                if (dot_pos != std::string::npos) {
                    std::string method_full_name = param_name.substr(method_start, dot_pos - method_start);

                    size_t underscore_pos = method_full_name.find('_');
                    if (underscore_pos != std::string::npos) {
                        try {
                            int order = std::stoi(method_full_name.substr(0, underscore_pos));

                            // Verificar se já existe um metodo com este ID
                            if (ordered_methods.find(order) != ordered_methods.end()) {
                                if (ordered_methods[order] != method_full_name) {
                                    RCLCPP_ERROR(node_->get_logger(),
                                        "Duplicate pipeline ID %d: '%s' and '%s'",
                                        order, ordered_methods[order].c_str(), method_full_name.c_str());
                                    return false;
                                }
                            } else {
                                ordered_methods[order] = method_full_name;
                                RCLCPP_DEBUG(node_->get_logger(), "Found method %d: %s", order, method_full_name.c_str());
                            }
                        } catch (...) {
                            RCLCPP_WARN(node_->get_logger(), "Invalid method format: %s", method_full_name.c_str());
                        }
                    }
                }
            }
        }

        if (ordered_methods.empty()) {
            RCLCPP_ERROR(node_->get_logger(), "No pipeline methods found for %s", patient_name_.c_str());
            return false;
        }

        // Processar cada metodo em ordem
        for (const auto& [order, method_full_name] : ordered_methods) {
            size_t underscore_pos = method_full_name.find('_');
            std::string method_name = method_full_name.substr(underscore_pos + 1);

            DietEstimationBase::Ptr method;

            if (method_name == "protein_scorer") {
                method.reset(new ProteinSelector());
            } else if (method_name == "fiber_scorer") {
                method.reset(new FiberSelector());
            } else {
                RCLCPP_ERROR(node_->get_logger(),
                            "Unsupported method '%s' in pipeline position %d. Valid methods are: protein_scorer, fiber_scorer",
                            method_name.c_str(), order);
                // MUDANÇA AQUI: Retorna false imediatamente ao invés de continue
                return false;
            }

            // Se chegou aqui, o método é válido
            std::string method_path = patient_name_ + ".pipeline." + method_full_name + ".";
            method->setupMethodConfigurationFromParameterServer(node_, method_path);
            estimationPipelineArrPtr_->push_back(method);
            RCLCPP_INFO(node_->get_logger(), "Added method a\t position %d: %s",
                       order, method_name.c_str());
        }

        RCLCPP_INFO(node_->get_logger(), "Pipeline loaded with %zu methods",
                    estimationPipelineArrPtr_->size());
        return true;
    }

    /**
     * @brief Runs all methods in the estimation pipeline
     * 
     * Executes each heuristic in sequence, updating candidate scores
     * 
     * @return true if all methods executed successfully, false otherwise
     */
    bool DietEstimationSkillServer::runMethods() {
        if (logger_->shouldLogDetails()) {
            logger_->clear();
        }

        for (size_t i = 0; i < estimationPipelineArrPtr_->size(); ++i) {
            RCLCPP_INFO(node_->get_logger(), "Running estimation pipeline step %zu of %zu",
                        i + 1, estimationPipelineArrPtr_->size());

            DietEstimationBase::CandidateList before_list;
            if (logger_->shouldLogDetails()) {
                before_list = candidate_list_;
            }

            estimationPipelineArrPtr_->at(i)->setInitialList(candidate_list_);

            if (!estimationPipelineArrPtr_->at(i)->run()) {
                RCLCPP_ERROR(node_->get_logger(), "Failed to run estimation pipeline step %zu", i + 1);
                return false;
            }

            candidate_list_ = estimationPipelineArrPtr_->at(i)->getResultList();

            // Log heuristic table only in DEBUG mode
            if (logger_->shouldLogDetails()) {
                std::string method_name = estimationPipelineArrPtr_->at(i)->getMethodName();
                logger_->logHeuristicExecution(method_name, before_list, candidate_list_);
            }

            RCLCPP_DEBUG(node_->get_logger(), "Successfully completed pipeline step %zu", i + 1);
        }

        RCLCPP_INFO(node_->get_logger(), "All estimation pipeline steps completed successfully");
        return true;
    }

    /**
     * @brief Gets the best candidate after pipeline execution
     * 
     * Sorts candidates by score and selects the highest
     * 
     * @return true if result obtained, false if candidate list is empty
     */
    bool DietEstimationSkillServer::getResult() {
        if (candidate_list_.empty()) {
            RCLCPP_ERROR(node_->get_logger(),
                        "Candidate list is empty. Unable to select best candidate.");
            return false;
        }

        std::sort(candidate_list_.begin(),
                  candidate_list_.end(),
                  tuple_operations::sortByThirdDescending<DietEstimationBase::CandidateTuple>);

        msg_result_candidate_ = std::get<0>(candidate_list_.at(0));

        RCLCPP_INFO(node_->get_logger(),
                    "Selected candidate: %s (score = %.3f)",
                    msg_result_candidate_.food_name.c_str(),
                    std::get<2>(candidate_list_.at(0)));

        // Generate and save detailed tables only in DEBUG mode
        if (logger_->shouldLogDetails()) {
            logger_->logFinalResults(candidate_list_, msg_result_candidate_, patient_name_);
            logger_->saveToFile(patient_name_, candidate_list_.size(),
                               estimationPipelineArrPtr_->size());
            RCLCPP_DEBUG(node_->get_logger(), "\n%s", logger_->getLogString().c_str());
        }

        return true;
    }

} // namespace diet_estimation_skill