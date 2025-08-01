/**
* @file diet_estimation_logger.hpp
 * @brief Logging system for diet estimation skill server
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * Provides structured logging with formatted tables for debugging
 * and analysis of the diet estimation pipeline execution
 */

#ifndef DIET_EST_HEURISTIC_BASE_H
#define DIET_EST_HEURISTIC_BASE_H

#include <rclcpp/rclcpp.hpp>
#include <unordered_map>
#include <vector>
#include <iostream>
#include <memory>

#include "diet_estimation_skill_msgs/msg/candidate.hpp"
#include "diet_estimation_skill_server/common/tuple_operations.hpp"
#include "diet_estimation_skill_server/common/std_vector_operations.hpp"

namespace diet_estimation_skill
{
/**
 * @class DietEstimationBase
 * @brief Abstract base class for diet estimation heuristics
 *
 * This class provides the interface and common functionality for all diet
 * estimation heuristics. Each heuristic evaluates food candidates based on
 * specific nutritional criteria (protein, fiber, etc.) and updates their scores.
 *
 * The class uses a pipeline pattern where each heuristic:
 * 1. Receives a list of candidates with current scores
 * 2. Applies its evaluation criteria
 * 3. Updates scores and extrapolation status
 * 4. Passes the updated list to the next heuristic
 *
 * @note Derived classes must implement:
 *       - setupMethodConfigurationFromParameterServer()
 *       - run()
 *       - getMethodName()
 */
class DietEstimationBase {
public:
    /**
     * @typedef CandidateTuple
     * @brief Tuple containing candidate data for pipeline processing
     *
     * Elements:
     * - 0: Candidate message with food information
     * - 1: Extrapolation flag (true if failed any threshold)
     * - 2: Current cumulative score [0.0, 1.0]
     */
    typedef std::tuple<diet_estimation_skill_msgs::msg::Candidate, bool, double> CandidateTuple;

    /**
     * @typedef CandidateList
     * @brief Vector of candidate tuples processed by the pipeline
     */
    typedef std::vector<CandidateTuple> CandidateList;

    /**
     * @typedef Ptr
     * @brief Shared pointer to a heuristic instance
     */
    typedef std::shared_ptr<DietEstimationBase> Ptr;

    /**
     * @typedef Arr
     * @brief Vector of heuristic pointers (the pipeline)
     */
    typedef std::vector<DietEstimationBase::Ptr> Arr;

    /**
     * @typedef ArrPtr
     * @brief Shared pointer to the heuristic pipeline array
     */
    typedef std::shared_ptr<DietEstimationBase::Arr> ArrPtr;

    /**
     * @brief Default constructor
     *
     * Initializes base class with default weight value
     */
    DietEstimationBase();

    /**
     * @brief Virtual destructor
     *
     * Ensures proper cleanup in inheritance hierarchy
     */
    virtual ~DietEstimationBase() = default;

    /**
     * @brief Setup base configuration from ROS parameters
     *
     * Loads common configuration parameters shared by all heuristics.
     * Currently loads the weight parameter which controls the influence
     * of this heuristic in the final score calculation.
     *
     * @param _node ROS2 node for parameter access and logging
     * @param _configuration_namespace Parameter namespace for this heuristic
     *
     * @note This method should be called by derived classes' setup methods
     */
    void setupBaseConfigurationFromParameterServer(
        rclcpp::Node::SharedPtr _node,
        const std::string& _configuration_namespace);

    /**
     * @brief Setup heuristic-specific configuration
     *
     * Pure virtual method that derived classes must implement to load
     * their specific parameters (e.g., threshold values).
     *
     * @param _node ROS2 node for parameter access
     * @param _configuration_namespace Parameter namespace for this heuristic
     *
     * @note Implementations should call setupBaseConfigurationFromParameterServer()
     *       first to load common parameters
     */
    virtual void setupMethodConfigurationFromParameterServer(
        rclcpp::Node::SharedPtr _node,
        const std::string& _configuration_namespace) = 0;

    /**
     * @brief Execute the heuristic algorithm
     *
     * Pure virtual method that implements the scoring logic for this heuristic.
     * Processes all candidates in candidate_list_ and updates their scores
     * based on the heuristic's criteria.
     *
     * @return true if at least one candidate remains valid,
     *         false if all candidates are extrapolated
     *
     * @pre setInitialList() must be called first
     * @post candidate_list_ contains updated scores
     */
    virtual bool run() = 0;

    /**
     * @brief Get the processed candidate list
     *
     * Returns the candidate list after this heuristic has been applied.
     * Used by the pipeline to pass results to the next heuristic.
     *
     * @return CandidateList with updated scores and extrapolation status
     */
    CandidateList getResultList();

    /**
     * @brief Set the input candidate list
     *
     * Provides the candidate list for this heuristic to process.
     * Called by the pipeline before run().
     *
     * @param _input_list Candidates from previous heuristic or initial list
     */
    void setInitialList(CandidateList _input_list);

    /**
     * @brief Get human-readable name of this heuristic
     *
     * Pure virtual method that returns a descriptive name for logging
     * and debugging purposes. Should include relevant parameters.
     *
     * @return String describing the heuristic (e.g., "Protein Scorer (threshold: 10.0g)")
     */
    virtual std::string getMethodName() const = 0;

protected:
    /**
     * @brief Weight factor for this heuristic
     *
     * Controls the influence of this heuristic relative to others.
     * - 0.0: No influence
     * - 1.0: Normal influence (default)
     * - >1.0: Increased influence
     */
    double weight_;

    /**
     * @brief Current candidate list being processed
     *
     * Contains all candidates with their current scores and status.
     * Modified by run() method.
     */
    CandidateList candidate_list_;

    /**
     * @brief ROS2 node reference
     *
     * Used for parameter access and logging within derived classes
     */
    rclcpp::Node::SharedPtr node_;

    /**
     * @brief Configuration namespace for this heuristic
     *
     * Stores the parameter namespace for accessing configuration
     */
    std::string config_namespace_;
};

} // namespace diet_estimation_skill

#endif // DIET_EST_HEURISTIC_BASE_H