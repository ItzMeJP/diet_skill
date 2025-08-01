/**
 * @file diet_estimation_logger.hpp
 * @brief Logging system for diet estimation skill server
 *
 * Provides structured logging with formatted tables for debugging
 * and analysis of the diet estimation pipeline execution.
 * @version 2.0
 * @author João Pedro Carvalho de Souza
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <fstream>
#include <iomanip>
#include <filesystem>
#include "diet_estimation_skill_server/diet_est_heuristic_base.hpp"
#include "diet_estimation_skill_server/diet_estimation_logger.hpp"

namespace diet_estimation_skill {

/**
 * @class DietEstimationLogger
 * @brief Handles logging and debugging output for diet estimation pipeline
 *
 * This class provides comprehensive logging functionality for the diet estimation
 * skill server, including:
 * - Formatted table output for heuristic execution results
 * - Final results summary with rankings
 * - File-based logging with session management
 * - Verbosity level control (INFO/DEBUG)
 *
 * Logs are saved to ~/.ros2/[node_name]/[timestamp]/ by default, with support
 * for custom paths. Multiple goal executions are appended to the same session file.
 *
 * @note Thread Safety: This class is not thread-safe. External synchronization
 *       required if used from multiple threads.
 */
class DietEstimationLogger {
public:
    /**
     * @brief Construct a new logger instance
     *
     * Initializes the logger with a unique timestamp for session identification.
     * The timestamp is generated once and used for all logs in this session.
     *
     * @param node ROS2 node shared pointer for logging output
     * @param verbosity_level Logging level ("DEBUG" or "INFO")
     *                        - "DEBUG": Full table output and detailed logs
     *                        - "INFO": Minimal logging, no tables
     */
    DietEstimationLogger(rclcpp::Node::SharedPtr node,
                        const std::string& verbosity_level);

    /**
     * @brief Setup the directory for log file output
     *
     * Creates the directory structure for log files. If no custom path is provided,
     * uses the default: ~/.ros2/[node_name]/[timestamp]/
     *
     * @param custom_path Optional custom directory path. If empty, uses default.
     *
     * @throws std::runtime_error if directory creation fails
     *
     * @note Directory is created with default permissions
     * @note Parent directories are created if they don't exist
     */
    void setupLogsDirectory(const std::string& custom_path = "");

    /**
     * @brief Get the configured logs directory path
     *
     * @return std::string Full path to logs directory
     */
    std::string getLogsPath() const { return logs_path_; }

    /**
     * @brief Log heuristic execution results in table format
     *
     * Creates a formatted table showing before/after states for each candidate
     * after a heuristic has been applied. Only logs when verbosity is DEBUG.
     *
     * Table includes:
     * - Candidate names
     * - Nutrient values (protein/fiber)
     * - Scores before and after
     * - Score delta
     * - Extrapolation status
     *
     * @param method_name Name of the heuristic (e.g., "Protein Scorer")
     * @param before_list Candidate states before heuristic
     * @param after_list Candidate states after heuristic
     *
     * @note No output if verbosity level is not DEBUG
     */
    void logHeuristicExecution(const std::string& method_name,
                              const DietEstimationBase::CandidateList& before_list,
                              const DietEstimationBase::CandidateList& after_list);

    /**
     * @brief Log final results with candidate rankings
     *
     * Creates a summary table showing all candidates ranked by final score.
     * The highest scoring candidate is marked as SELECTED.
     * Only logs when verbosity is DEBUG.
     *
     * @param candidate_list Final list of all candidates with scores
     * @param selected_candidate The candidate that was selected
     * @param patient_name Patient identifier for the table title
     *
     * @note Candidates are sorted by score in descending order
     * @note Extrapolated candidates will have score 0
     */
    void logFinalResults(const DietEstimationBase::CandidateList& candidate_list,
                        const diet_estimation_skill_msgs::msg::Candidate& selected_candidate,
                        const std::string& patient_name);

    /**
     * @brief Save accumulated logs to file
     *
     * Writes the execution log to a file in the configured directory.
     * Files are named: diet_estimation_session_[timestamp].log
     * Multiple executions are appended to the same file.
     *
     * @param patient_name Patient identifier for log header
     * @param total_candidates Number of candidates evaluated
     * @param pipeline_steps Number of heuristics in pipeline
     *
     * @note Creates session header on first write
     * @note Each execution is timestamped
     * @note No action if execution_log_ is empty
     */
    void saveToFile(const std::string& patient_name,
                   size_t total_candidates,
                   size_t pipeline_steps);

    /**
     * @brief Get accumulated log as string
     *
     * Returns the complete log content for console output or testing.
     *
     * @return std::string Complete formatted log content
     */
    std::string getLogString() const { return execution_log_.str(); }

    /**
     * @brief Clear accumulated logs
     *
     * Empties the internal log buffer. Typically called at the start
     * of each new goal execution.
     */
    void clear() { execution_log_.str(""); }

    /**
     * @brief Check if detailed logging is enabled
     *
     * @return true if verbosity level is DEBUG, false otherwise
     */
    bool shouldLogDetails() const { return verbosity_level_ == "DEBUG"; }

private:
    /**
     * @brief ROS2 node reference for logging output
     */
    rclcpp::Node::SharedPtr node_;

    /**
     * @brief Full path to logs directory
     */
    std::string logs_path_;

    /**
     * @brief Unique timestamp identifier for this session
     *
     * Format: YYYY-MM-DD_HH-MM-SS
     */
    std::string node_timestamp_id_;

    /**
     * @brief Current verbosity level ("DEBUG" or "INFO")
     */
    std::string verbosity_level_;

    /**
     * @brief Accumulated execution log
     *
     * Stores formatted tables and text until saved to file
     */
    std::stringstream execution_log_;

    /**
     * @brief Create formatted table header with title
     *
     * @param ss Output stream to write to
     * @param title Title text for the table section
     */
    void logTableHeader(std::stringstream& ss, const std::string& title);

    /**
     * @brief Format a table row with aligned columns
     *
     * @param columns Column values to format
     * @param widths Width for each column (must match columns size)
     * @return Formatted row string with borders
     */
    std::string formatTableRow(const std::vector<std::string>& columns,
                              const std::vector<int>& widths);

    /**
     * @brief Create horizontal separator line for tables
     *
     * @param widths Column widths to match
     * @return Separator line string (e.g., "+------+------+")
     */
    std::string createSeparatorLine(const std::vector<int>& widths);
};

} // namespace diet_estimation_skill