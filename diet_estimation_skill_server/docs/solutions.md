
## Purpose

This assessment helps new team members verify their understanding of:
- The pipelining paradigm used in perception and manipulation projects supervised by PhD. João Pedro Carvalho de Souza
- ROS2 action server patterns we implement
- C++ design patterns adopted by the team
- Our standard implementation practices

## Instructions

1. Complete all questions before checking answers
2. This is a self-assessment tool to identify areas for further study
3. Review the codebase examples for any concepts that aren't clear
4. Discuss any questions with your mentor or team lead

---

## Score Summary

| Section | Questions | Points Earned | Points Possible |
|---------|-----------|---------------|-----------------|
| Part A: Architecture | Q1-10 | _____ | 50 |
| Part B: ROS2 | Q11-20 | _____ | 50 |
| **TOTAL** | | _____ | **100** |

---

## Pre-Answer Checklist

Before reviewing the answers:
- Have you reviewed the diet_estimation_skill and grasp_estimation_skill repositories?
- Did you attempt all questions based on the codebase?
- Have you identified which architectural patterns you need to study further?

---

## Answer Key

<br><br><br><br><br>
<br><br><br><br><br>
<br><br><br><br><br>
<br><br><br><br><br>
<br><br><br><br><br>

### Part A - Software Architecture:
1. **b** - To define a common interface and shared behavior for all pipeline stages
2. **c** - Template Method Pattern with Polymorphism
3. **b** - The `setInitialList()` and `getResultList()` methods
4. **a** - To prevent memory leaks and enable polymorphic behavior
5. **b** - It allows derived classes to override the behavior
6. **c** - Through inheritance and implementing pure virtual methods
7. **b** - To instantiate the correct heuristic type based on configuration string
8. **b** - Each stage only knows about the common interface and communicates through well-defined data structures
9. **c** - New heuristics inherit from the base class and implement pure virtual methods
10. **c** - It provides modularity, reusability, and flexibility

### Part B - ROS2 Implementation:
11. **c** - Actions with goal/feedback/result pattern
12. **b** - To send progress updates (percentage and status) to the client during execution
13. **c** - patient_name.pipeline.execution_order_method.parameter
14. **b** - To allow non-blocking execution of long-running goals
15. **c** - It logs an error with `RCLCPP_ERROR` and continues loading other methods
16. **b** - It checks if `verbosity_level_ == "DEBUG"` through the `shouldLogDetails()` method
17. **b** - `node_->get_parameter_or("parameter_name", variable, default_value)`
18. **c** - Check `is_canceling()` periodically and gracefully stop with proper result
19. **b** - Messages are in a separate `diet_estimation_skill_msgs` package for reusability
20. **c** - It's the build tool that handles dependencies and compiles ROS2 packages

---

## Key Concepts Review

### Pipeline Architecture
- Each heuristic inherits from a common base class
- The factory pattern instantiates appropriate heuristics
- Data flows through `setInitialList()` and `getResultList()`

### ROS2 Patterns
- Action servers for long-running operations
- Feedback mechanism for progress reporting
- Parameter server for configuration management

### Code Standards
- Smart pointers for memory management
- Separation of messages into dedicated packages
- Logging levels for debugging control

---

## Follow-up Actions

**Score 90-100:**
- Ready to start contributing to the codebase
- Can begin reviewing PRs from other team members

**Score 70-89:**
- Review the specific patterns in the existing code
- Pair program with a senior member on your first task

**Score Below 70:**
- Schedule a code walkthrough with your mentor
- Study the example implementations in detail
- Complete a small practice implementation first

---



**Note**: This assessment is part of the onboarding process. Your score helps us tailor your initial assignments and training. Don't hesitate to ask questions - we all started somewhere!