# Diet Estimation Example Implementation

<a rel="license" href="http://creativecommons.org/licenses/by-nc-nd/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-nc-nd/4.0/88x31.png" />

**Author:** João Pedro Carvalho de Souza

# <a name="index"></a> Index
* [Overview](#overview)
* [Installation](#installation)
* [Example Overview](#overview_ex)
* [Learning Resources](#learning)


## <a name="overview"></a> 1. Overview

This package is an example package on how implement a ROS Action Skill implementation orientated to modularity and configurability.
This examples takes into consideration ros, actionlib, C++ inheritance and polymorphisms, therefore the following prerequisites should be take place before the package study:

* [ROS](http://wiki.ros.org/ROS/Tutorials)
* [ROS Action](http://wiki.ros.org/actionlib/Tutorials)
* [C++ Inheritance](https://www.tutorialspoint.com/cplusplus/cpp_inheritance.htm)
* [C++ Polymorphism](https://www.tutorialspoint.com/cplusplus/cpp_polymorphism.htm)

<a name="installation"></a> 3. Installation

Clone the repo into your ros workspace:

```
cd [YOUR_ROS_WS]
git clone https://github.com/ItzMeJP/diet_skill.git
```

Compile it:

```
cd [YOUR_ROS_WS]
colcon build --packages-select diet_estimation_skill_msgs diet_estimation_skill_server diet_estimation_skill_client
```
## <a name="overview_ex"></a> 3. Example Overview

This examples relies on help nutritionist choose the best food to a patient according to a sequence of heuristics which can be defined into a
pipeline structure.

![alt text](diet_estimation_skill_server/images/pipeline_flowchart.jpg)
<p align="center">
Diet estimation pipeline.
</p>

<div style="margin-left: 20px;">

###   3.1. Candidates dataset
The candidate.yaml is defined by patient and describes the feasible food candidate choices.
One file per patient is necessary and are provided by **/patient_name_candidates.yaml**.
The dataset file orders the candidates by suffix index, e.g., *candidate_n* is the n-th candidate. An example can be verified [here](diet_estimation_skill_server/config/fulano_candidates.yaml):


### 3.2. Pipeline definition
Definition of the diet estimation pipeline cascade.
One file per object ordering the estimation heuristics by prefix index, e.g., *n_heuristic* is the *n-th* grasp heuristic.
The prefix must be ***one  alphanumeric digit***. At least one heuristic must be defined.
The example bellow set a pipeline with Protein Scorer -> Fiber Sorer  workflow of costs:


```
fulano:
  pipeline:
    0_protein_scorer:
      weight: 1
      threshold: 10  # in grams
    1_fiber_scorer:
      weight: 3
      threshold: 1   # in grams
```
</div>

<div style="margin-left: 20px;">

### 3.3. Heuristics

<div style="margin-left: 20px;">

#### 3.3.1. Protein scorer
Select the bast candidate by amount of protein in grams. If any value is under the threshold value, the candidate is automatically removed. Parameter list:
* threshold: threshold value in grams to eliminate candidate.
* weight: a scalar value of heuristic importance. Bigger value, more this heuristic affect the overall result.

#### 3.3.2. Fiber scorer
Select the bast candidate by amount of fiber in grams. If any value is under the threshold value, the candidate is automatically removed. Parameter list:
* threshold: threshold value in grams to eliminate candidate.
* weight: a scalar value of heuristic importance. Bigger value, more this heuristic affect the overall result.

</div>
</div>

## 4. How to run
In the terminal execute the server by typing:

```
ros2 launch diet_estimation_skill_server run.launch.py
```

Call the goal to "Fulano" patient . **Go to /config folder and type**:
```
ros2 action send_goal /DietEstimationSkill diet_estimation_skill_msgs/action/DietEstimationSkill "$(cat default_goal.yaml)"
```

Check the result by:
```
rostopic echo /DietEstimationSkill/result
```

## <a name="learning"></a> 5. Learning Resources
This package includes educational materials to help you understand and extend the system:

<div style="margin-left: 20px;">

### 5.1 Assessment
A 45-minute assessment covering basic concepts and the understand. Check this [here](diet_estimation_skill_server/docs/assessment.md)

### 5.2 Implementation Project
A hands-on project to extend the system. Check this [here](diet_estimation_skill_server/docs/exercise.md)
</div>

## 6. License
This work is licensed under a Creative Commons Attribution-NonCommercial-NoDerivatives 4.0 International License.
