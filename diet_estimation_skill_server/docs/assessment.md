# ROS2 Pipeline Architecture & Implementation Assessment

**Name:** ________________________________  
**Date:** ________________________________  
**Time Limit:** 45 minutes  
**Total Points:** 100

---

## Multiple Choice Questions (100 points)
*Circle the best answer for each question. Each question is worth 5 points.*

### Part A: Software Architecture & Design Patterns

### 1. In the pipeline pattern implemented in this codebase, what is the primary purpose of the abstract base class?

a) To store all candidate data in a single location  
b) To define a common interface and shared behavior for all pipeline stages  
c) To implement the scoring algorithm directly  
d) To manage ROS2 parameters exclusively  

**Your answer:** _____

---

### 2. What design pattern is demonstrated by the relationship between `DietEstimationBase` and `ProteinSelector`?

a) Singleton Pattern  
b) Factory Pattern  
c) Template Method Pattern with Polymorphism  
d) Observer Pattern  

**Your answer:** _____

---

### 3. In the pipeline execution flow, what ensures that data flows correctly between stages?

a) Global variables shared between classes  
b) The `setInitialList()` and `getResultList()` methods  
c) Direct method calls between heuristics  
d) ROS2 topics and subscribers  

**Your answer:** _____

---

### 4. Why are the heuristics stored as `std::shared_ptr<DietEstimationBase>` in the pipeline array?

a) To prevent memory leaks and enable polymorphic behavior  
b) To make the code compile faster  
c) To avoid using virtual functions  
d) To store them in ROS parameters  

**Your answer:** _____

---

### 5. What is the significance of the `virtual` keyword in the base class methods?

a) It makes the methods run faster  
b) It allows derived classes to override the behavior  
c) It prevents the methods from being called  
d) It makes the methods static  

**Your answer:** _____

---

### 6. How does the system achieve extensibility for new heuristics?

a) By modifying the base class for each new heuristic  
b) By using conditional statements in the main server  
c) Through inheritance and implementing pure virtual methods  
d) By creating separate pipelines for each heuristic  

**Your answer:** _____

---

### 7. What is the purpose of the Factory pattern usage in `loadEstimationPipeline()`?

a) To create random heuristics  
b) To instantiate the correct heuristic type based on configuration string  
c) To delete unused heuristics  
d) To sort heuristics by name  

**Your answer:** _____

---

### 8. Which statement best describes how the pipeline architecture achieves loose coupling?

a) All stages directly call methods from other stages using friend classes  
b) Each stage only knows about the common interface and communicates through well-defined data structures  
c) Stages share global variables to pass information  
d) Each stage must include headers from all other stages  

**Your answer:** _____

---

### 9. How does polymorphism enable adding new heuristics without modifying existing code?

a) By using preprocessor macros to generate code at compile time  
b) By modifying the base class each time a new heuristic is added  
c) New heuristics inherit from the base class and implement pure virtual methods, allowing uniform treatment through base class pointers  
d) By using conditional compilation flags  

**Your answer:** _____

---

### 10. What are the main advantages of using a pipeline pattern for sequential processing?

a) It makes the code run faster by using global variables  
b) It requires all stages to be implemented in a single file  
c) It provides modularity, reusability, and flexibility - stages can be developed independently and easily modified  
d) It eliminates the need for inheritance and virtual functions  

**Your answer:** _____

---

### Part B: ROS2 Implementation & Integration

### 11. In the Diet Estimation Skill package, what type of ROS2 communication is used between client and server?

a) Topics with publish/subscribe pattern  
b) Services with request/response pattern  
c) Actions with goal/feedback/result pattern  
d) Parameters only  

**Your answer:** _____

---

### 12. What is the purpose of the `feedback()` method in the `DietEstimationSkillServer`?

a) To cancel the current goal immediately  
b) To send progress updates (percentage and status) to the client during execution  
c) To return the final result to the client  
d) To load parameters from the parameter server  

**Your answer:** _____

---

### 13. In the ROS2 parameter structure `fulano.pipeline.0_protein_scorer.weight`, what does each part represent?

a) package_name.node_name.parameter_id.value  
b) namespace.topic.message_type.field  
c) patient_name.pipeline.execution_order_method.parameter  
d) server_name.client_name.action_name.result  

**Your answer:** _____

---

### 14. Why does the server use `std::thread` with `detach()` in the `handle_accepted` method?

a) To make the parameters load faster  
b) To allow non-blocking execution of long-running goals while the server remains responsive  
c) To prevent the server from starting  
d) To communicate with multiple clients simultaneously  

**Your answer:** _____

---

### 15. What happens when `loadEstimationPipeline()` finds a method name it doesn't recognize?

a) It creates a default heuristic automatically  
b) It logs an error with `RCLCPP_ERROR` and returns false, preventing pipeline execution  
c) It skips that method and continues loading others  
d) It silently ignores the error and adds null to the pipeline  

**Your answer:** _____

---

### 16. How does the logging system decide whether to generate detailed debug tables?

a) It always generates tables regardless of settings  
b) It checks if `verbosity_level_ == "DEBUG"` through the `shouldLogDetails()` method  
c) It randomly decides based on system time  
d) It never generates tables in ROS2  

**Your answer:** _____

---

### 17. What is the correct way to read parameters in this ROS2 package?

a) `ros::param::get("parameter_name", variable)`  
b) `node_->get_parameter_or("parameter_name", variable, default_value)`  
c) `nh.getParam("parameter_name", variable)`  
d) `parameter_server->read("parameter_name")`  

**Your answer:** _____

---

### 18. When the action server receives a cancellation request, what should it do?

a) Immediately terminate the process without any cleanup  
b) Ignore the request and continue processing  
c) Check `is_canceling()` periodically and gracefully stop with proper result  
d) Crash the entire node  

**Your answer:** _____

---

### 19. How are custom messages organized in this ROS2 package?

a) All messages are defined in the main package  
b) Messages are in a separate `diet_estimation_skill_msgs` package for reusability  
c) Messages are hardcoded as C++ structs  
d) No custom messages are used  

**Your answer:** _____

---

### 20. What is the purpose of `colcon` in building this ROS2 package?

a) It's a text editor for writing code  
b) It's a debugging tool for finding errors  
c) It's the build tool that handles dependencies and compiles ROS2 packages  
d) It's only used for running tests  

**Your answer:** _____

---

## Score Summary (Instructor Use Only)

| Section | Questions | Points Earned | Points Possible |
|---------|-----------|---------------|-----------------|
| Part A: Architecture | Q1-10 | _____ | 50 |
| Part B: ROS2 | Q11-20 | _____ | 50 |
| **TOTAL** | | _____ | **100** |

**Grade:** _____  
**Instructor Signature:** ________________________________

---

## Answer Key (Instructor Copy)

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

### Grading Scale:
- 90-100: Excellent understanding of both architecture and ROS2
- 80-89: Good grasp of concepts with minor gaps
- 70-79: Satisfactory understanding
- 60-69: Basic knowledge demonstrated
- <60: Additional study recommended

### Topics Covered:
- Design patterns (50%)
- ROS2 concepts (50%)
- Pipeline architecture
- Action servers
- Parameter handling
- Threading and concurrency
- Logging systems
- Build tools
