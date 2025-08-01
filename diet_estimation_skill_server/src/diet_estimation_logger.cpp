/**
* @file diet_estimation_logger.cpp
 * @brief Implementation of logging system for diet estimation skill
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * Provides formatted table output and file logging for debugging
 */

#include "diet_estimation_skill_server/diet_estimation_logger.hpp"

namespace diet_estimation_skill {

/**
 * @brief Constructor for DietEstimationLogger
 *
 * Initializes the logger and generates a unique timestamp identifier
 * for this session to ensure log files are unique.
 *
 * @param node ROS2 node shared pointer for logging output
 * @param verbosity_level Logging level ("DEBUG" or "INFO")
 */
DietEstimationLogger::DietEstimationLogger(rclcpp::Node::SharedPtr node,
                                         const std::string& verbosity_level)
    : node_(node),
      verbosity_level_(verbosity_level) {

    // Generate timestamp once at creation for unique session identification
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d_%H-%M-%S");
    node_timestamp_id_ = ss.str();
}

/**
 * @brief Setup the logs directory for file output
 *
 * Creates the directory structure for log files. Uses custom path if provided,
 * otherwise creates default path: ~/.ros2/[node_name]/[timestamp]/
 *
 * @param custom_path Optional custom directory path for logs
 *
 * @throws std::runtime_error if directory creation fails
 */
void DietEstimationLogger::setupLogsDirectory(const std::string& custom_path) {
    if (!custom_path.empty()) {
        logs_path_ = custom_path;
    } else {
        // Default path construction
        std::string home = std::getenv("HOME");
        if (home.empty()) {
            home = "/tmp";  // Fallback for systems without HOME
        }
        logs_path_ = home + "/.ros2/" + node_->get_name() + "/" + node_timestamp_id_;
    }

    try {
        if (!std::filesystem::exists(logs_path_)) {
            RCLCPP_DEBUG(node_->get_logger(), "Logs directory not found. Creating: %s", logs_path_.c_str());
            std::filesystem::create_directories(logs_path_);
            RCLCPP_DEBUG(node_->get_logger(), "Logs directory created successfully: %s", logs_path_.c_str());
        } else {
            RCLCPP_DEBUG(node_->get_logger(), "Logs directory identified: %s", logs_path_.c_str());
        }
    } catch (const std::filesystem::filesystem_error& e) {
        std::string error_msg = "Failed to create logs directory at '" + logs_path_ + "': " + e.what();
        RCLCPP_ERROR(node_->get_logger(), "%s", error_msg.c_str());
        throw std::runtime_error(error_msg);
    }
}

/**
 * @brief Format a table row with proper column alignment
 *
 * Creates a formatted table row with specified column widths
 *
 * @param columns Vector of column values to display
 * @param widths Vector of column widths (must match columns size)
 * @return Formatted string representing one table row
 */
std::string DietEstimationLogger::formatTableRow(const std::vector<std::string>& columns,
                                                const std::vector<int>& widths) {
    std::stringstream ss;
    ss << "|";
    for (size_t i = 0; i < columns.size(); ++i) {
        ss << std::setw(widths[i]) << std::left << columns[i] << "|";
    }
    return ss.str();
}

/**
 * @brief Create a separator line for table formatting
 *
 * Generates a horizontal line with appropriate column divisions
 *
 * @param widths Vector of column widths
 * @return Formatted separator line string
 */
std::string DietEstimationLogger::createSeparatorLine(const std::vector<int>& widths) {
    std::stringstream ss;
    ss << "+";
    for (int width : widths) {
        ss << std::string(width, '-') << "+";
    }
    return ss.str();
}

/**
 * @brief Log a formatted table header
 *
 * Creates a visually distinct header for table sections
 *
 * @param ss Output stringstream
 * @param title Title text for the table
 */
void DietEstimationLogger::logTableHeader(std::stringstream& ss, const std::string& title) {
    ss << "\n" << std::string(60, '=') << "\n";
    ss << std::setw(60) << std::left << title << "\n";
    ss << std::string(60, '=') << "\n";
}

/**
 * @brief Log heuristic execution results in table format
 *
 * Creates a detailed table showing before/after scores for each candidate
 * after a heuristic has been applied. Only logs in DEBUG mode.
 *
 * @param method_name Name of the heuristic method
 * @param before_list Candidate list before heuristic application
 * @param after_list Candidate list after heuristic application
 *
 * @note Table includes: candidate name, nutrient value, before/after scores,
 *       score delta, and extrapolation status
 */
void DietEstimationLogger::logHeuristicExecution(const std::string& method_name,
                                                const DietEstimationBase::CandidateList& before_list,
                                                const DietEstimationBase::CandidateList& after_list) {
    if (!shouldLogDetails()) return;

    logTableHeader(execution_log_, "Heuristic: " + method_name);

    // Define column structure
    std::vector<int> widths = {25, 12, 12, 12, 12, 12};
    std::string separator = createSeparatorLine(widths);

    // Table header
    execution_log_ << separator << "\n";
    execution_log_ << formatTableRow({"Candidate", "Value", "Before", "After", "Delta", "Extrapolated"}, widths) << "\n";
    execution_log_ << separator << "\n";

    // Process each candidate
    for (size_t i = 0; i < after_list.size(); ++i) {
        const auto& [candidate_before, extrap_before, score_before] = before_list[i];
        const auto& [candidate_after, extrap_after, score_after] = after_list[i];

        // Calculate nutrient value based on heuristic type
        double value = 0.0;
        if (method_name.find("Protein") != std::string::npos) {
            value = candidate_after.protein_rate * candidate_after.gram;
        } else if (method_name.find("Fiber") != std::string::npos) {
            value = candidate_after.fiber_rate * candidate_after.gram;
        }

        double delta = score_after - score_before;

        // Format row data
        std::vector<std::string> row;
        row.push_back(candidate_after.food_name);
        row.push_back(std::to_string(value).substr(0, 8));
        row.push_back(std::to_string(score_before).substr(0, 8));
        row.push_back(std::to_string(score_after).substr(0, 8));
        row.push_back(delta > 0 ? "+" + std::to_string(delta).substr(0, 7) : std::to_string(delta).substr(0, 8));
        row.push_back(extrap_after ? "Yes" : "No");

        execution_log_ << formatTableRow(row, widths) << "\n";
    }
    execution_log_ << separator << "\n\n";
}

/**
 * @brief Log final results table with rankings
 *
 * Creates a summary table showing all candidates ranked by final score,
 * highlighting the selected candidate. Only logs in DEBUG mode.
 *
 * @param candidate_list Final list of all candidates with scores
 * @param selected_candidate The candidate that was selected
 * @param patient_name Name of the patient for table title
 */
void DietEstimationLogger::logFinalResults(const DietEstimationBase::CandidateList& candidate_list,
                                          const diet_estimation_skill_msgs::msg::Candidate& selected_candidate,
                                          const std::string& patient_name) {
    if (!shouldLogDetails()) return;

    logTableHeader(execution_log_, "FINAL RESULTS - " + patient_name);

    // Create sorted copy for ranking display
    auto sorted_list = candidate_list;
    std::sort(sorted_list.begin(), sorted_list.end(),
              [](const auto& a, const auto& b) {
                  return std::get<2>(a) > std::get<2>(b);  // Sort by score descending
              });

    // Define column structure
    std::vector<int> widths = {5, 35, 15, 12, 15};
    std::string separator = createSeparatorLine(widths);

    // Table header
    execution_log_ << separator << "\n";
    execution_log_ << formatTableRow({"Rank", "Candidate", "Final Score", "Extrapolated", "Status"}, widths) << "\n";
    execution_log_ << separator << "\n";

    // Rank each candidate
    for (size_t i = 0; i < sorted_list.size(); ++i) {
        const auto& [candidate, extrapolated, score] = sorted_list[i];

        std::vector<std::string> row;
        row.push_back(std::to_string(i + 1));
        row.push_back(candidate.food_name);
        row.push_back(std::to_string(score).substr(0, 8));
        row.push_back(extrapolated ? "Yes" : "No");
        row.push_back(i == 0 ? "SELECTED" : "");

        execution_log_ << formatTableRow(row, widths) << "\n";
    }
    execution_log_ << separator << "\n";

    // Highlight winner
    execution_log_ << "\n🏆 SELECTED CANDIDATE: " << selected_candidate.food_name << "\n";
    execution_log_ << std::string(60, '=') << "\n";
}

/**
 * @brief Save accumulated logs to file
 *
 * Writes the execution log to a file in append mode, allowing multiple
 * goals to be logged in the same session file. Creates session header
 * on first write.
 *
 * @param patient_name Name of the patient being evaluated
 * @param total_candidates Number of candidates evaluated
 * @param pipeline_steps Number of heuristics in the pipeline
 *
 * @note File format: diet_estimation_session_[timestamp].log
 *       Logs are appended to maintain history across multiple goal executions
 */
void DietEstimationLogger::saveToFile(const std::string& patient_name,
                                    size_t total_candidates,
                                    size_t pipeline_steps) {
    if (execution_log_.str().empty()) return;  // Nothing to save

    std::string log_filename = logs_path_ + "/diet_estimation_session_" +
                              node_timestamp_id_ + ".log";

    // Check if this is the first write to the file
    bool first_time = !std::filesystem::exists(log_filename);
    std::ofstream log_file(log_filename, std::ios::app);

    if (log_file.is_open()) {
        // Write session header only on first execution
        if (first_time) {
            log_file << "DIET ESTIMATION SKILL SESSION LOG\n";
            log_file << "==================================\n";
            log_file << "Session Start: " << node_timestamp_id_ << "\n";
            log_file << "==================================\n\n";
        }

        // Get current timestamp for this goal execution
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);

        // Write goal execution header
        log_file << "\n╔══════════════════════════════════════════════════════════╗\n";
        log_file << "║ Patient: " << std::setw(47) << std::left << patient_name << " ║\n";
        log_file << "╚══════════════════════════════════════════════════════════╝\n";
        log_file << "Timestamp: " << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << "\n";
        log_file << "Total Candidates: " << total_candidates << "\n";
        log_file << "Pipeline Steps: " << pipeline_steps << "\n";

        // Write accumulated execution log
        log_file << execution_log_.str();

        // Add separator for next execution
        log_file << "\n" << std::string(80, '-') << "\n\n";

        log_file.close();

        RCLCPP_DEBUG(node_->get_logger(), "Execution log saved to: %s", log_filename.c_str());
    } else {
        RCLCPP_ERROR(node_->get_logger(), "Failed to open log file: %s", log_filename.c_str());
    }
}

} // namespace diet_estimation_skill