/**
* @file diet_estimation_skill_server_node.cpp
 * @brief DietEstimationSkill ROS2 node definition
 * @version 2025.01.10
 * @author João Pedro Carvalho de Souza
 * @date 2025-01-10
 *
 * Main entry point for the diet estimation skill server node
 */

#include "diet_estimation_skill_server/diet_estimation_skill_server.hpp"

using namespace std;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions node_options;
  node_options.allow_undeclared_parameters(true);
  node_options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<rclcpp::Node>("diet_estimation_skill_server", node_options);
  const auto skill_server = std::make_unique<diet_estimation_skill::DietEstimationSkillServer>(node);
  skill_server->start();

  rclcpp::spin(node);
  rclcpp::shutdown();

}
