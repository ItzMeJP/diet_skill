/**
* @file protein_selector.hpp
 * @brief Protein-based heuristic selector for diet estimation
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * This file defines the ProteinSelector class which evaluates food candidates
 * based on their protein content for diet recommendation systems
 */

#ifndef PROTEIN_SELECTOR_H
#define PROTEIN_SELECTOR_H

#include <diet_estimation_skill_server/diet_est_heuristic_base.hpp>
#include <diet_estimation_skill_server/common/std_vector_operations.hpp>

#include <cmath>
#include <numeric>
#include <vector>
#include <string>
#include <memory>

namespace diet_estimation_skill {

/**
 * @class ProteinSelector
 * @brief Heuristic selector that evaluates candidates based on protein content
 * 
 * This class implements a scoring mechanism that evaluates food candidates
 * based on their total protein content (protein_rate * grams). Candidates
 * with protein content below a configurable threshold are marked as extrapolated
 * and receive a score of zero.
 * 
 * The selector normalizes protein values across all non-extrapolated candidates
 * and combines the scores with previous heuristics using a weighted sum.
 * 
 * @note Configuration parameters:
 *       - weight: Influence factor (inherited from base class)
 *       - threshold: Minimum protein content in grams (default: 10.0g)
 * 
 * @see DietEstimationBase for base class interface
 * @see FiberSelector for similar nutrient-based selector
 */
class ProteinSelector : public DietEstimationBase {
public:
    /**
     * @brief Default constructor
     * 
     * Initializes the protein selector with default values.
     * Threshold will be set during configuration loading.
     */
    ProteinSelector() = default;

    /**
     * @brief Default destructor
     * 
     * Virtual destructor for proper cleanup in inheritance hierarchy.
     */
    ~ProteinSelector() override = default;

    /**
     * @brief Configure the protein selector from ROS parameters
     * 
     * Loads configuration parameters from the ROS parameter server,
     * including the base weight parameter and protein-specific threshold.
     * 
     * @param node ROS2 node shared pointer for parameter access
     * @param configuration_namespace Parameter namespace 
     *        (e.g., "patient.pipeline.0_protein_scorer.")
     * 
     * @note Expected parameters:
     *       - [namespace].weight: Heuristic influence factor
     *       - [namespace].threshold: Minimum protein in grams
     */
    void setupMethodConfigurationFromParameterServer(
        rclcpp::Node::SharedPtr node,
        const std::string& configuration_namespace) override;

    /**
     * @brief Execute the protein scoring algorithm
     * 
     * Processes all candidates in the candidate list by:
     * 1. Calculating total protein content for each candidate
     * 2. Marking candidates below threshold as extrapolated
     * 3. Normalizing protein values for valid candidates
     * 4. Applying weight factor
     * 5. Combining with previous scores
     * 
     * @return true if at least one candidate passes the threshold,
     *         false if all candidates are extrapolated
     * 
     * @pre setInitialList() must be called with input candidates
     * @post getResultList() will return candidates with updated scores
     * 
     * @throws None (errors are logged, function returns false on failure)
     */
    bool run() override;

    /**
     * @brief Get descriptive name of this heuristic method
     * 
     * Returns a human-readable name including the current threshold value
     * for logging and debugging purposes.
     * 
     * @return String in format "Protein Scorer (threshold: X.Xg)"
     */
    std::string getMethodName() const;

protected:
    /**
     * @brief Minimum protein threshold in grams
     * 
     * Candidates with total protein below this value are extrapolated.
     * Default: 0.0 (set during configuration)
     */
    double threshold_{0.0};

    /**
     * @brief Array of calculated protein values
     * 
     * Stores protein_rate * grams for each candidate.
     * Extrapolated candidates have value 0.0.
     */
    std::vector<double> protein_value_arr_;

    /**
     * @brief Array of scores from previous heuristics
     * 
     * Stores the cumulative score each candidate had before
     * this heuristic was applied.
     */
    std::vector<double> previous_scores_arr_;

    /**
     * @brief Array of final scores after protein evaluation
     * 
     * Contains the combined scores after applying protein
     * scoring and adding to previous scores.
     */
    std::vector<double> resulted_scores_arr_;

    /**
     * @brief Extrapolation status for each candidate
     * 
     * true if candidate failed threshold (in this or previous heuristics),
     * false if candidate is still valid.
     */
    std::vector<bool> extrapolation_arr_;
};

}  // namespace diet_estimation_skill

#endif