/**
 * @file verbosity_levels.hpp
 * @brief Utility functions for handling verbosity levels in ROS2
 * @version 2025.01.10
 * @author Carlos Miguel Correia da Costa
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * Provides helper functions to get and set ROS2 node logger verbosity levels
 */

#ifndef DIET_ESTIMATION_SKILL_SERVER_COMMON_VERBOSITY_LEVELS_HPP
#define DIET_ESTIMATION_SKILL_SERVER_COMMON_VERBOSITY_LEVELS_HPP

// ROS2 includes
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/logger.hpp>

namespace diet_estimation_skill {
namespace verbosity_levels {

    /**
     * @brief Get the current logger level of a node
     *
     * @param _node Shared pointer to the ROS2 node
     * @return std::string String representation of the current logger level
     *         ("DEBUG", "INFO", "WARN", "ERROR", or "FATAL")
     * @throws std::runtime_error If an invalid logger level is retrieved
     */
    inline std::string getNodeLoggerLevel(rclcpp::Node::SharedPtr _node) {
        auto level = _node->get_logger().get_effective_level();

        switch (level) {
        case rclcpp::Logger::Level::Debug:
            return "DEBUG";
        case rclcpp::Logger::Level::Info:
            return "INFO";
        case rclcpp::Logger::Level::Warn:
            return "WARN";
        case rclcpp::Logger::Level::Error:
            return "ERROR";
        case rclcpp::Logger::Level::Fatal:
            return "FATAL";
        default:
            throw std::runtime_error("[" + std::string(_node->get_name()) +
                                   "] Invalid retrieved logger level.");
        }
    }

    /**
     * @brief Set the logger level of a node
     *
     * Changes the logger verbosity level for the specified node.
     * This affects which log messages are displayed during execution.
     *
     * @param _node Shared pointer to the ROS2 node
     * @param _level String representation of desired log level
     *               Valid values: "DEBUG", "INFO", "WARN", "ERROR", "FATAL"
     *               - "DEBUG": All messages
     *               - "INFO": Informational messages and above
     *               - "WARN": Warnings and above
     *               - "ERROR": Errors and above
     *               - "FATAL": Only fatal errors
     *
     * @throws std::runtime_error If an invalid logger level string is provided
     *
     * @note The change is logged at INFO level after successful update
     */
    inline void setNodeLoggerLevel(rclcpp::Node::SharedPtr _node, const std::string& _level) {
        rclcpp::Logger::Level level_enum;

        if (_level == "DEBUG") {
            level_enum = rclcpp::Logger::Level::Debug;
        } else if (_level == "INFO") {
            level_enum = rclcpp::Logger::Level::Info;
        } else if (_level == "WARN") {
            level_enum = rclcpp::Logger::Level::Warn;
        } else if (_level == "ERROR") {
            level_enum = rclcpp::Logger::Level::Error;
        } else if (_level == "FATAL") {
            level_enum = rclcpp::Logger::Level::Fatal;
        } else {
            throw std::runtime_error("[" + std::string(_node->get_name()) +
                                   "] Invalid logger level: " + _level);
        }

        _node->get_logger().set_level(level_enum);
        RCLCPP_INFO_STREAM(_node->get_logger(),
                          "Logger level changed to: " << verbosity_levels::getNodeLoggerLevel(_node));
    }

    /**
     * @brief Overload for backward compatibility with raw pointers
     *
     * @deprecated Use the SharedPtr version instead
     * @param _node Raw pointer to the ROS2 node
     * @return std::string String representation of the current logger level
     * @throws std::runtime_error If node is null or invalid logger level
     */
    inline std::string getNodeLoggerLevel(rclcpp::Node* _node) {
        if (!_node) {
            throw std::runtime_error("Null node pointer provided");
        }
        return getNodeLoggerLevel(_node->shared_from_this());
    }

    /**
     * @brief Overload for backward compatibility with raw pointers
     *
     * @deprecated Use the SharedPtr version instead
     * @param _node Raw pointer to the ROS2 node
     * @param _level String representation of desired log level
     * @throws std::runtime_error If node is null or invalid logger level
     */
    inline void setNodeLoggerLevel(rclcpp::Node* _node, const std::string& _level) {
        if (!_node) {
            throw std::runtime_error("Null node pointer provided");
        }
        setNodeLoggerLevel(_node->shared_from_this(), _level);
    }

} /* namespace verbosity_levels */
} /* namespace diet_estimation_skill */

#endif /* DIET_ESTIMATION_SKILL_SERVER_COMMON_VERBOSITY_LEVELS_HPP */