/**
* @file fiber_selector.hpp
 * @brief Fiber-based heuristic selector for diet estimation
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * This file defines the FiberSelector class which evaluates food candidates
 * based on their fiber content for diet recommendation systems
 */

#ifndef FIBER_SELECTOR_H
#define FIBER_SELECTOR_H

#include <diet_estimation_skill_server/diet_est_heuristic_base.hpp>
#include <diet_estimation_skill_server/common/std_vector_operations.hpp>

#include <cmath>
#include <numeric>
#include <vector>
#include <string>
#include <memory>
#include <algorithm>

namespace diet_estimation_skill {

/**
 * @class FiberSelector
 * @brief Heuristic selector that evaluates candidates based on fiber content
 *
 * This class implements a scoring mechanism that evaluates food candidates
 * based on their total fiber content (fiber_rate * grams). Candidates
 * with fiber content below a configurable threshold are marked as extrapolated
 * and receive a score of zero.
 *
 * The selector normalizes fiber values across all non-extrapolated candidates
 * and combines the scores with previous heuristics using a weighted sum.
 *
 * @note Configuration parameters:
 *       - weight: Influence factor (inherited from base class)
 *       - threshold: Minimum fiber content in grams (default: 1.0g)
 *
 * @see DietEstimationBase for base class interface
 * @see ProteinSelector for similar nutrient-based selector
 */
class FiberSelector : public DietEstimationBase {
public:
    /**
     * @brief Default constructor
     *
     * Initializes the fiber selector with default values.
     * Threshold is initialized to 1.0g via inline initialization.
     */
    FiberSelector() = default;

    /**
     * @brief Default destructor
     *
     * Virtual destructor for proper cleanup in inheritance hierarchy.
     */
    ~FiberSelector() override = default;

    /**
     * @brief Configure the fiber selector from ROS parameters
     *
     * Loads configuration parameters from the ROS parameter server,
     * including the base weight parameter and fiber-specific threshold.
     *
     * @param node ROS2 node shared pointer for parameter access
     * @param configuration_namespace Parameter namespace
     *        (e.g., "patient.pipeline.1_fiber_scorer.")
     *
     * @note Expected parameters:
     *       - [namespace].weight: Heuristic influence factor
     *       - [namespace].threshold: Minimum fiber in grams
     *
     * @note Calls base class configuration first to load common parameters
     */
    void setupMethodConfigurationFromParameterServer(
        rclcpp::Node::SharedPtr node,
        const std::string& configuration_namespace) override;

    /**
     * @brief Execute the fiber scoring algorithm
     *
     * Processes all candidates in the candidate list by:
     * 1. Calculating total fiber content for each candidate
     * 2. Marking candidates below threshold as extrapolated
     * 3. Normalizing fiber values for valid candidates
     * 4. Applying weight factor
     * 5. Combining with previous scores
     *
     * @return true if at least one candidate passes the threshold,
     *         false if all candidates are extrapolated
     *
     * @pre setInitialList() must be called with input candidates
     * @post getResultList() will return candidates with updated scores
     *
     * @note Candidates already extrapolated by previous heuristics
     *       remain extrapolated regardless of fiber content
     */
    bool run() override;

    /**
     * @brief Get descriptive name of this heuristic method
     *
     * Returns a human-readable name including the current threshold value
     * for logging and debugging purposes.
     *
     * @return String in format "Fiber Scorer (threshold: X.Xg)"
     */
    std::string getMethodName() const;

protected:
    /**
     * @brief Minimum fiber threshold in grams
     *
     * Candidates with total fiber below this value are extrapolated.
     * Uses C++17 inline initialization with default value of 1.0g.
     */
    double threshold_{1.0};

    /**
     * @brief Array of calculated fiber values
     *
     * Stores fiber_rate * grams for each candidate.
     * Extrapolated candidates have value 0.0.
     */
    std::vector<double> fiber_value_arr_;

    /**
     * @brief Array of scores from previous heuristics
     *
     * Stores the cumulative score each candidate had before
     * this heuristic was applied. Used to maintain score continuity
     * across the pipeline.
     */
    std::vector<double> previous_scores_arr_;

    /**
     * @brief Array of final scores after fiber evaluation
     *
     * Contains the combined scores after applying fiber
     * scoring and adding to previous scores. These scores
     * are normalized to maintain relative rankings.
     */
    std::vector<double> resulted_scores_arr_;

    /**
     * @brief Extrapolation status for each candidate
     *
     * true if candidate failed threshold (in this or previous heuristics),
     * false if candidate is still valid. Once true, remains true
     * throughout the pipeline.
     */
    std::vector<bool> extrapolation_arr_;
};

}  // namespace diet_estimation_skill

#endif  // FIBER_SELECTOR_H