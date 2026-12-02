# BehaviorTree.ROS2
[![Test](https://github.com/BehaviorTree/BehaviorTree.ROS2/actions/workflows/test.yml/badge.svg)](https://github.com/BehaviorTree/BehaviorTree.ROS2/actions/workflows/test.yml)

This repository contains useful wrappers to use ROS2 and BehaviorTree.CPP together.

In particular, it provides a standard way to implement:

- Behavior Tree Executor with ROS Action interface.
- Action clients.
- Service Clients.
- Topic Subscribers.
- Topic Publishers.

Our main goals are:

- to minimize the amount of boilerplate.
- to make asynchronous Actions non-blocking.

# Documentation

- [ROS Behavior Wrappers](behaviortree_ros2/ros_behavior_wrappers.md)
- [TreeExecutionServer](behaviortree_ros2/tree_execution_server.md)
- [Sample Behaviors](btcpp_ros2_samples/README.md)

Note that this library is compatible **only** with:

- **BT.CPP** 4.6 or newer.
- **ROS2** Humble or newer.

Additionally, check **plugins.hpp** to see how to learn how to
wrap your Nodes into plugins that can be loaded at run-time.

## MonKey-Robotics fork

This fork of [BehaviorTree/BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2)
(branch `humble`) differs from upstream only in `RosActionNode` (`bt_action_node.hpp`):

- A node halted and re-ticked cancels only its current goal. Upstream kept the previous
  goal's handle across a resend, so a halt on the next tick cancelled the finished goal,
  rclcpp_action threw `UnknownGoalHandleError`, and the new goal kept running.
- Feedback and result callbacks of earlier goals are ignored (a per-goal sequence number
  replaces the goal-id compare that dereferenced a null or stale handle).
- `cancelGoal()` warns instead of throwing when the client no longer tracks the goal.
- The header defines `BT_ROS2_MONKEY_CANCEL_FIX`, so dependants can refuse to build
  against upstream.

Ports, virtuals and `ActionNodeErrorCode` are unchanged. The behaviour is covered by
`behaviortree_ros2/test/test_action_node_cancel.cpp`
(`colcon test --packages-select behaviortree_ros2`). Code built against the header
template (every `RosActionNode` plugin) must be recompiled to get the fix.


## Acknowledgements

A lot of code is either inspired or copied from [Nav2](https://docs.nav2.org/).

For this reason, we retain the same license and copyright.
