/**
* @file fiber_selector.cpp
 * @brief Implementation of FiberSelector heuristic for diet estimation
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * This heuristic evaluates candidates based on their fiber content
 */

#include <diet_estimation_skill_server/heuristics/fiber_selector.hpp>

namespace diet_estimation_skill {

/**
 * @brief Setup configuration for fiber selector heuristic from ROS parameters
 *
 * Reads weight from base class and threshold specific to fiber selector
 *
 * @param node ROS2 node shared pointer for parameter access
 * @param configuration_namespace Parameter namespace (e.g., "patient.pipeline.1_fiber_scorer.")
 */
void FiberSelector::setupMethodConfigurationFromParameterServer(
    rclcpp::Node::SharedPtr node,
    const std::string& configuration_namespace) {

    // Call base configuration (weight parameter)
    this->setupBaseConfigurationFromParameterServer(node, configuration_namespace);

    // Read fiber-specific threshold parameter
    node->get_parameter_or(configuration_namespace + "threshold", threshold_, 1.0);

    RCLCPP_DEBUG(node->get_logger(),
                 "FiberSelector configured: weight=%.2f, threshold=%.2f",
                 weight_, threshold_);
}

/**
 * @brief Executes the fiber selection heuristic
 *
 * Evaluates each candidate's fiber content (fiber_rate * grams) against threshold.
 * Candidates below threshold are marked as extrapolated (score = 0).
 *
 * Algorithm:
 * 1. Calculate fiber value for each candidate
 * 2. Mark candidates below threshold as extrapolated
 * 3. Normalize fiber values [0,1]
 * 4. Apply weight factor
 * 5. Add to previous scores
 * 6. Normalize final scores
 *
 * @return true if at least one candidate passes threshold, false if all fail
 */
bool FiberSelector::run() {
    // Clear previous execution data
    fiber_value_arr_.clear();
    previous_scores_arr_.clear();
    resulted_scores_arr_.clear();
    extrapolation_arr_.clear();

    RCLCPP_DEBUG(node_->get_logger(), "Running fiber selector with threshold: %.2f", threshold_);

    // Process each candidate
    for (auto& candidate_tuple : candidate_list_) {
        auto& [candidate, is_extrapolated, score] = candidate_tuple;

        extrapolation_arr_.push_back(is_extrapolated);
        previous_scores_arr_.push_back(score);

        if (!is_extrapolated) {
            // Calculate total fiber content
            double fiber_value = candidate.fiber_rate * candidate.gram;
            fiber_value_arr_.push_back(fiber_value);

            // Check against minimum threshold
            if (fiber_value < threshold_) {
                extrapolation_arr_.back() = true;
                is_extrapolated = true;  // Update tuple directly
                fiber_value_arr_.back() = 0.0;

                RCLCPP_DEBUG(node_->get_logger(),
                            "Candidate %s extrapolated: fiber value %.2f < threshold %.2f",
                            candidate.food_name.c_str(), fiber_value, threshold_);
            }
        } else {
            fiber_value_arr_.push_back(0.0);
        }
    }

    // Check if all candidates were extrapolated
    int total_extrapolated = std::accumulate(extrapolation_arr_.begin(),
                                           extrapolation_arr_.end(), 0);
    if (total_extrapolated == static_cast<int>(fiber_value_arr_.size())) {
        RCLCPP_ERROR(node_->get_logger(), "All candidates extrapolate the fiber threshold (%.2f)", threshold_);
        return false;
    }

    // Normalize fiber values to [0,1] range
    if (!std_vector_operations::normalizeVector(fiber_value_arr_)) {
        RCLCPP_DEBUG(node_->get_logger(),
                     "All non-extrapolated candidates have equal fiber content");
        std::fill(fiber_value_arr_.begin(), fiber_value_arr_.end(), 0.0);
    }

    // Apply weight factor to normalized values
    std_vector_operations::scalarMultiplicationToVector(fiber_value_arr_, weight_);

    // Sum with previous scores from other heuristics
    std_vector_operations::sumEachElementOfVector(fiber_value_arr_,
                                                 previous_scores_arr_,
                                                 resulted_scores_arr_);

    // Normalize final scores
    if (!std_vector_operations::normalizeVector(resulted_scores_arr_)) {
        RCLCPP_DEBUG(node_->get_logger(),
                     "All candidates have equal final scores after fiber evaluation");
        std::fill(resulted_scores_arr_.begin(), resulted_scores_arr_.end(), 0.0);
    }

    // Update scores in candidate list
    size_t idx = 0;
    int valid_candidates = 0;

    for (auto& candidate_tuple : candidate_list_) {
        auto& [candidate, is_extrapolated, score] = candidate_tuple;

        // Apply mask: extrapolated candidates get score 0
        score = resulted_scores_arr_[idx] * (!is_extrapolated);

        if (!is_extrapolated) {
            valid_candidates++;
        }

        RCLCPP_DEBUG(node_->get_logger(),
                     "Candidate %s - Fiber: %.2fg, Extrapolated: %s, Score: %.3f",
                     candidate.food_name.c_str(),
                     candidate.fiber_rate * candidate.gram,
                     is_extrapolated ? "Yes" : "No",
                     score);
        idx++;
    }

    RCLCPP_DEBUG(node_->get_logger(),
                "Fiber selector completed: %d/%zu candidates passed threshold",
                valid_candidates, candidate_list_.size());

    return true;
}

/**
 * @brief Get method name for logging purposes
 *
 * @return String with method name and current threshold value
 */
std::string FiberSelector::getMethodName() const {
    return "Fiber Scorer (threshold: " + std::to_string(threshold_) + "g)";
}

}  // namespace diet_estimation_skill