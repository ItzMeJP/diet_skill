/**
* @file protein_selector.cpp
 * @brief Implementation of ProteinSelector heuristic for diet estimation
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * This heuristic evaluates candidates based on their protein content
 */

#include "diet_estimation_skill_server/heuristics/protein_selector.hpp"

namespace diet_estimation_skill {

/**
 * @brief Setup configuration for protein selector heuristic from ROS parameters
 *
 * Reads weight from base class and threshold specific to protein selector
 *
 * @param node ROS2 node shared pointer for parameter access
 * @param configuration_namespace Parameter namespace (e.g., "patient.pipeline.0_protein_scorer.")
 */
void ProteinSelector::setupMethodConfigurationFromParameterServer(
    rclcpp::Node::SharedPtr node,
    const std::string& configuration_namespace) {

    // Call base configuration (weight parameter)
    setupBaseConfigurationFromParameterServer(node, configuration_namespace);

    // Read protein-specific threshold parameter with default of 10.0g
    node->get_parameter_or(configuration_namespace + "threshold", threshold_, 10.0);

    RCLCPP_DEBUG(node->get_logger(),
                "ProteinSelector configured: weight=%.2f, threshold=%.2f",
                weight_, threshold_);
}

/**
 * @brief Executes the protein selection heuristic
 *
 * Evaluates each candidate's protein content (protein_rate * grams) against threshold.
 * Candidates below threshold are marked as extrapolated (score = 0).
 *
 * Algorithm:
 * 1. Calculate protein value for each candidate
 * 2. Mark candidates below threshold as extrapolated
 * 3. Normalize protein values [0,1]
 * 4. Apply weight factor
 * 5. Add to previous scores
 * 6. Normalize final scores
 *
 * @return true if at least one candidate passes threshold, false if all fail
 */
bool ProteinSelector::run() {
    // Clear previous execution data
    protein_value_arr_.clear();
    previous_scores_arr_.clear();
    resulted_scores_arr_.clear();
    extrapolation_arr_.clear();

    RCLCPP_DEBUG(node_->get_logger(), "Running protein selector with threshold: %.2f", threshold_);

    // Process each candidate
    for (auto& candidate_tuple : candidate_list_) {
        auto& [candidate, is_extrapolated, score] = candidate_tuple;

        extrapolation_arr_.push_back(is_extrapolated);
        previous_scores_arr_.push_back(score);

        if (!is_extrapolated) {
            // Calculate total protein content
            double protein_value = candidate.protein_rate * candidate.gram;
            protein_value_arr_.push_back(protein_value);

            // Check against minimum threshold
            if (protein_value < threshold_) {
                extrapolation_arr_.back() = true;
                is_extrapolated = true;  // Update tuple directly
                protein_value_arr_.back() = 0.0;

                RCLCPP_DEBUG(node_->get_logger(),
                            "Candidate %s extrapolated: protein value %.2f < threshold %.2f",
                            candidate.food_name.c_str(), protein_value, threshold_);
            }
        } else {
            protein_value_arr_.push_back(0.0);
        }
    }

    // Check if all candidates were extrapolated
    int total_extrapolated = std::accumulate(extrapolation_arr_.begin(),
                                           extrapolation_arr_.end(), 0);
    if (total_extrapolated == static_cast<int>(protein_value_arr_.size())) {
        RCLCPP_ERROR(node_->get_logger(), "All candidates extrapolate the protein threshold (%.2f)", threshold_);
        return false;
    }

    // Normalize protein values to [0,1] range
    if (!std_vector_operations::normalizeVector(protein_value_arr_)) {
        RCLCPP_DEBUG(node_->get_logger(),
                     "All non-extrapolated candidates have equal protein content");
        std::fill(protein_value_arr_.begin(), protein_value_arr_.end(), 0.0);
    }

    // Apply weight factor to normalized values
    std_vector_operations::scalarMultiplicationToVector(protein_value_arr_, weight_);

    // Sum with previous scores from other heuristics
    std_vector_operations::sumEachElementOfVector(protein_value_arr_,
                                                 previous_scores_arr_,
                                                 resulted_scores_arr_);

    // Normalize final scores
    if (!std_vector_operations::normalizeVector(resulted_scores_arr_)) {
        RCLCPP_DEBUG(node_->get_logger(),
                     "All candidates have equal final scores after protein evaluation");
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
                     "Candidate %s - Protein: %.2fg, Extrapolated: %s, Score: %.3f",
                     candidate.food_name.c_str(),
                     candidate.protein_rate * candidate.gram,
                     is_extrapolated ? "Yes" : "No",
                     score);
        idx++;
    }

    RCLCPP_DEBUG(node_->get_logger(),
                "Protein selector completed: %d/%zu candidates passed threshold",
                valid_candidates, candidate_list_.size());

    return true;
}

/**
 * @brief Get method name for logging purposes
 *
 * @return String with method name and current threshold value
 */
std::string ProteinSelector::getMethodName() const {
    return "Protein Scorer (threshold: " + std::to_string(threshold_) + "g)";
}

}  // namespace diet_estimation_skill