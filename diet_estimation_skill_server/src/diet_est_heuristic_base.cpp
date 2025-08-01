/**
* @file diet_est_heuristic_base.cpp
 * @brief Implementation of base class for diet estimation heuristics
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * Provides common functionality for all diet estimation scoring methods
 */

#include <diet_estimation_skill_server/diet_est_heuristic_base.hpp>

namespace diet_estimation_skill
{

/**
 * @brief Default constructor for DietEstimationBase
 * 
 * Initializes the base heuristic with default values.
 * Derived classes should call this constructor to ensure
 * proper initialization of base class members.
 */
DietEstimationBase::DietEstimationBase() {
    weight_ = 1.0;  // Default weight for heuristic influence
}

/**
 * @brief Setup base configuration from ROS parameter server
 * 
 * Reads common parameters shared by all heuristics from the ROS parameter server.
 * This method should be called by derived classes' setup methods to load
 * base configuration before loading specific parameters.
 * 
 * @param _node ROS2 node shared pointer for parameter access and logging
 * @param _configuration_namespace Parameter namespace for this heuristic 
 *                                 (e.g., "patient.pipeline.0_protein_scorer.")
 * 
 * @note Parameters loaded:
 *       - weight: Influence factor for this heuristic (default: 1.0)
 *         * 0.0 = No influence
 *         * 1.0 = Normal influence
 *         * >1.0 = Increased influence relative to other heuristics
 * 
 * @see ProteinSelector::setupMethodConfigurationFromParameterServer()
 * @see FiberSelector::setupMethodConfigurationFromParameterServer()
 */
void DietEstimationBase::setupBaseConfigurationFromParameterServer(
    rclcpp::Node::SharedPtr _node,
    const std::string& _configuration_namespace) {

    // Store node reference for logging in derived classes
    node_ = _node;
    config_namespace_ = _configuration_namespace;

    // Load weight parameter with default fallback
    node_->get_parameter_or(config_namespace_ + "weight", weight_, 1.0);

    RCLCPP_DEBUG(node_->get_logger(),
                 "Base configuration loaded from %s - weight: %.2f",
                 config_namespace_.c_str(), weight_);
}

/**
 * @brief Get the result candidate list after heuristic execution
 * 
 * Returns the candidate list with updated scores after this heuristic
 * has been applied. This method should be called after run() to retrieve
 * the processed results.
 * 
 * @return CandidateList List of candidate tuples containing:
 *         - Candidate: Food item with nutritional information
 *         - bool: Extrapolation flag (true if failed threshold)
 *         - double: Cumulative score after this heuristic
 * 
 * @pre run() must be called before this method
 * @post The returned list can be passed to the next heuristic in pipeline
 * 
 * @see setInitialList() for input format
 */
DietEstimationBase::CandidateList DietEstimationBase::getResultList() {
    return candidate_list_;
}

/**
 * @brief Set the initial candidate list for processing
 * 
 * Receives the candidate list from the previous heuristic in the pipeline
 * or the initial list if this is the first heuristic. The list is copied
 * to allow independent processing without affecting the input.
 * 
 * @param _input_list List of candidate tuples to be processed containing:
 *                    - Candidate: Food item with nutritional information
 *                    - bool: Previous extrapolation status
 *                    - double: Cumulative score from previous heuristics
 * 
 * @note This method must be called before run() to provide input data
 * @note The input list is copied, so the caller's list remains unchanged
 * 
 * @see getResultList() for output format
 * @see run() for processing logic
 */
void DietEstimationBase::setInitialList(CandidateList _input_list) {
    candidate_list_ = _input_list;
}

} // namespace diet_estimation_skill