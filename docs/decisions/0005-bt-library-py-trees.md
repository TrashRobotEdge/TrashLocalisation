# 0005: Behaviour tree library: py_trees

- **Status:** proposed
- **Date:** 15/12/2026 · **Issue:** #18

## Context
The behaviour is a behaviour tree, no FSM (PROJECT_PLAN §7, team 09/12). The plan left the library open ("per the lecture"), with BehaviorTree.CPP + Groot2 as the likely pick because Nav2 and last year's TurtleShot use it. The tree in `trash_behaviour` was prototyped with py_trees and run in sim.

## Options
1. **BehaviorTree.CPP + Groot2**: C++ nodes, tree in XML, Groot2 to edit and monitor live. What Nav2 uses internally.
2. **py_trees** (`ros-humble-py-trees`): tree and nodes in Python, built in code.

## Decision
Option 2, py_trees.

## Because
- All our packages are `ament_python` and run in the venv (ADR 0002). BehaviorTree.CPP brings the first C++ package, its CMake build and a second language to review, for a tree of ~20 nodes.
- The tree's decisions are unit-tested with pytest without ROS or Gazebo (`trash_behaviour/test/test_tree.py`: low battery during GO TO, obstacle while charging, …). Those tests found a real bug before the sim did (problems.md, 09/12).
- `ros-humble-py-trees` is one apt package (added to `setup.sh`), nothing to build.
- Lecture reference (08/12): *to fill in: which library the lecture and its lab used.*

## Consequences
- No Groot2. The tree is printed at start-up and the running leaf is logged on each change. A live view needs `py_trees_ros` and its viewer (not added).
- Nav2 (05/01) is used through its `NavigateToPose` action from a py_trees leaf, not through Nav2's own BT XML.
- If the professor requires BehaviorTree.CPP, the tree's structure and the ROS side (`ros_robot.py`, safety filter, detector) carry over; the leaves are rewritten in C++.
