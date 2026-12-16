## Joint Trajectory Controller ##

Controller for executing joint-space trajectories on a group of joints.

Detailed user documentation can be found in the controller's [ROS wiki page](http://wiki.ros.org/joint_trajectory_controller).


## Overview

Controller for executing joint-space trajectories on a group of joints.
Trajectories are specified as a set of waypoints to be reached at
specific time instants, which the controller attempts to execute as well
as the mechanism allows. Waypoints consist of positions, and optionally
velocities and accelerations.

### Trajectory representation

The controller is templated to work with multiple trajectory
representations. By default, a spline interpolator is provided, but
it's possible to support other representations. The spline interpolator
uses the following interpolation strategies depending on the waypoint
specification:

- **Linear**: Only position is specified. Guarantees continuity at the
  position level. Discouraged because it yields trajectories with
  discontinuous velocities at the waypoints.

<!-- -->

- **Cubic**: Position and velocity are specified. Guarantees continuity
  at the velocity level.

<!-- -->

- **Quintic**: Position, velocity and acceleration are specified:
  Guarantees continuity at the acceleration level.

### Hardware interface type

The controller is templated to work with multiple hardware interface
types. Currently joints with **position**, **velocity** and **effort**
interfaces are supported. For position-controlled joints, desired
positions are simply forwarded to the joints; while for velocity
(effort) joints, the position+velocity trajectory following error is
mapped to velocity (effort) commands through a PID loop. Example
controller configurations can be found
[here](#controller-configuration-examples).

Similarly to the trajectory representation case above, it's possible to
support new hardware interfaces, or alternative mappings to an already
supported interface (eg. a proxy controller for generating effort
commands).

### Other features

- **Realtime-safe** implementation.
- Proper handling of **wrapping** (continuous) joints.
- **Robust to system clock changes:** Discontinuous system clock changes
  do not cause discontinuities in the execution of already queued
  trajectory segments.

## Sending trajectories

### Available interfaces

There are two mechanisms for sending trajectories to the controller: by
means of the **action interface** or the **topic interface**. Both use
the
[trajectory_msgs/msg/JointTrajectory](https://docs.ros.org/en/rolling/p/trajectory_msgs/msg/JointTrajectory.html)
message to specify trajectories, and require specifying values for *all*
the controller joints (as opposed to only a subset) if
allow_partial_joints_goal is not set to True.

The primary way to send trajectories is through the **action
interface**, and should be favored when execution monitoring is desired.
Action goals allow to specify not only the trajectory to execute, but
also (optionally) path and goal tolerances. When no tolerances are
specified, the defaults given in the parameter server are used (see
[ROS API](#ros-api) below). If
tolerances are violated during trajectory execution, the action goal is
aborted and the client is notified.

**Important note** Even when a goal has been aborted, the controller
will still attempt to execute the trajectory as best as possible.

The **topic interface** is a fire-and-forget alternative. Use this
interface if you don't care about execution monitoring. The
controller's path and goal tolerance specification is *not* used in
this case, as there is no mechanism to notify the sender about tolerance
violations. Note that although some degree of monitoring is available
through the `query_state` service and `state` topic (see
[ROS API](#ros-api) below), it is
much more cumbersome to realize than with the action interface.

### Preemption policy

Only one action goal can be active at any moment, or none if the topic
interface is used. Path and goal tolerances are checked *only* for the
trajectory segments of the active goal.

When an active action goal is preempted by another command coming from
either the action or the topic interface, the goal is canceled and the
client is notified.

Sending an **empty trajectory** message from the **topic interface**
(not the action interface) will stop the execution of all queued
trajectories and enter position hold mode. The
`stop_trajectory_duration` parameter controls the duration of the stop
motion.

### Trajectory replacement

Joint trajectory messages allow to specify the time at which a new
trajectory should start executing by means of the header timestamp,
where zero time (the default) means *"start now"*.

The arrival of a new trajectory command does *not necessarily* mean that
the controller will completely discard the currently running trajectory
and substitute it with the new one. Rather, the controller will take the
useful parts of both and combine them appropriately. Please refer to the
[understanding trajectory replacement](#understandingtrajectoryreplacement)
page for a detailed description of this behavior.

## ROS API

### Description

#### Action interface

The controller exposes a
[control_msgs::FollowJointTrajectoryAction](http://docs.ros.org/api/control_msgs/html/action/FollowJointTrajectory.html)
interface in the `follow_joint_trajectory` namespace of the
controller. See the action definition for more information on what to
send.

#### Subscribed Topics

- `command`
  ([trajectory_msgs/msg/JointTrajectory](https://docs.ros.org/en/rolling/p/trajectory_msgs/msg/JointTrajectory.html)):
  Trajectory to execute using the **topic interface**.

#### Published Topics

- `state`
  ([control_msgs/msg/JointTrajectoryControllerState](https://docs.ros.org/en/rolling/p/control_msgs/msg/JointTrajectoryControllerState.html)):
  Current controller state.

#### Services

- `query_state`
  ([control_msgs/srv/QueryTrajectoryState](https://docs.ros.org/en/rolling/p/control_msgs/srv/QueryTrajectoryState.html)):
  Query controller state at any future time.

#### Parameters

- `joints` (`string[]`): The list of joints to control.
- `constraints/goal_time` (`double`, default: `0.0`): If the timestamp
  of the goal trajectory point is t, then following the trajectory
  succeeds if it reaches the goal within t +/- goal_time, and aborts
  otherwise.
- `constraints/stopped_velocity_tolerance` (`double`, default: `0.01`):
  Velocity to be considered approximately equal to zero.
- `constraints/<joint>/goal` (`double`, default: `0.0`): Position
  tolerance for a particular joint to reach the goal. When the joint is
  within goal_position +/- goal_tolerance, than the trajectory can
  succeed.
- `constraints/<joint>/trajectory` (`double`, default: `0.0`): Position
  tolerance for a particular joint throughout the trajectory. If the
  joint position ever falls outside trajectory_position +/- tolerance,
  then the trajectory aborts.
- `gains/<joint>` (`associative array`): Key value pairs specifying a
  PID controller. This is required by the effort and velocity
  interfaces. See examples
  [here](#controller-configuration-examples).
- `velocity_ff/<joint>` (`double`, default: `0.0`): Gain for a velocity
  feed-forward term added to the PID controller output. This is optional
  and is only used by the effort and velocity interfaces. See examples
  [here](#controller-configuration-examples).
- `stop_trajectory_duration` (`double`, default: `0.0`): When starting
  the controller or canceling a trajectory, position hold mode is
  entered. This parameter specifies the time it takes to bring the
  current state (position and velocity) to a stop. Its value can be
  greater or equal than zero.
- `state_publish_rate` (`double`, default: `50`): Frequency (in Hz) at
  which the controller state is published.
- `action_monitor_rate` (`double`, default: `20`): Frequency (in Hz) at
  which the action goal status is monitored. This is an advanced
  parameter that should not require changing.
- `allow_partial_joints_goal` (`bool`, default: `False`): Enables
  sending JointTrajectory messages with a partial set of joints.

### Controller configuration examples

#### Minimal description, position interface



```yaml
head_controller:
  type: "position_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint
```



#### Minimal description, velocity interface



```yaml
head_controller:
  type: "velocity_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint

  gains: # Required because we're controlling a velocity interface
    head_1_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
    head_2_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
```



#### Velocity FF, velocity interface



```yaml
head_controller:
  type: "velocity_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint

  gains: # Required because we're controlling a velocity interface
    head_1_joint: {p: 10,  d: 1, i: 1, i_clamp: 1} # Smaller 'p' term, since ff term does most of the work
    head_2_joint: {p: 10,  d: 1, i: 1, i_clamp: 1} # Smaller 'p' term, since ff term does most of the work

  velocity_ff:
    head_1_joint: 1.0
    head_2_joint: 1.0
```



#### Minimal description, effort interface



```yaml
head_controller:
  type: "effort_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint

  gains: # Required because we're controlling an effort interface
    head_1_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
    head_2_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
```



#### Complete description, effort interface



```yaml
head_controller:
  type: "effort_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint

  constraints:
    goal_time: 0.5                   # Override default
    stopped_velocity_tolerance: 0.02 # Override default
    head_1_joint:
      trajectory: 0.05               # Not enforced if unspecified
      goal: 0.02                     # Not enforced if unspecified
    head_2_joint:
      goal: 0.01                     # Not enforced if unspecified

  gains: # Required because we're controlling an effort interface
    head_1_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
    head_2_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}

  state_publish_rate:  25            # Override default
  action_monitor_rate: 30            # Override default
  stop_trajectory_duration: 0        # Override default
```

## UnderstandingTrajectoryReplacement

### Understanding trajectory replacement

As already mentioned in the
joint trajectory controller
description, the arrival of a new trajectory command does not
necessarily mean that the controller will completely discard the
currently running trajectory and substitute it with the new one. Rather,
the controller will take the useful parts of both and combine them
appropriately, yielding a smarter **trajectory replacement** strategy.

The steps followed by the controller for trajectory replacement are as
follows:

- Get useful parts of the **new** trajectory: Preserve all waypoints
  whose time to be reached is in the future, and discard those with
  times in the past. If there are no useful parts (ie. all waypoints are
  in the past) the new trajectory is rejected and the current one
  continues execution without changes.

<!-- -->

- Get useful parts of the **current** trajectory: Preserve the current
  trajectory up to the start time of the new trajectory, discard the
  later parts.

<!-- -->

- Combine the useful parts of the **current** and **new** trajectories.

The following examples describe this behavior in detail.

#### The basics

This example shows a joint which is in hold position mode (flat grey
line labeled `pos hold` in the figure below). A new trajectory (shown
in red) arrives at the current time (`now`), which contains three
waypoints and a start time in the future (`traj start`). The time at
which waypoints should be reached (`time_from_start` member of
[trajectory_msgs/msg/JointTrajectoryPoint](https://docs.ros.org/en/rolling/p/trajectory_msgs/msg/JointTrajectoryPoint.html))
is relative to the trajectory start time.

The controller splices the current hold trajectory at time `traj
start` and appends the three waypoints. Notice that between `now` and
`traj start` the previous position hold is still maintained, as the
new trajectory is not supposed to start yet. After the last waypoint is
reached, its position is held until new commands arrive.

The controller guarantees that the transition between the current and
new trajectories will be smooth. Longer times to reach the first
waypoint mean slower transitions.

![\|width="80%"](attachment:../new_trajectory.png)

#### Effects of the trajectory start time

This example describes the effect of sending the same trajectory to the
controller with different start times. The scenario is that of a
controller executing the trajectory from the previous example (shown in
red), and receiving a new command (shown in green) with a trajectory
start time set to either zero (start now), a future time, or a time in
the past.

Of special interest is the last figure, where the new trajectory start
time and first waypoint are in the past (before `now`). In this case,
the first waypoint is discarded and only the second one is realized.



```html
  <P align='CENTER'> <b>Zero trajectory start time (start now)</b> </P>
```


![\|width="80%"](attachment:../trajectory_replacement_now.png)



```html
  <P align='CENTER'> <b>Trajectory start time in the future</b> </P>
```


![\|width="80%"](attachment:../trajectory_replacement_future.png)



```html
  <P align='CENTER'> <b>Trajectory start time in the past</b> </P>
```


![\|width="80%"](attachment:../trajectory_replacement_past.png)

## 

### Overview

Controller for executing joint-space trajectories on a group of joints.
Trajectories are specified as a set of waypoints to be reached at
specific time instants, which the controller attempts to execute as well
as the mechanism allows. Waypoints consist of positions, and optionally
velocities and accelerations.

#### Trajectory representation

The controller is templated to work with multiple trajectory
representations. By default, a spline interpolator is provided, but
it's possible to support other representations. The spline interpolator
uses the following interpolation strategies depending on the waypoint
specification:

- **Linear**: Only position is specified. Guarantees continuity at the
  position level. Discouraged because it yields trajectories with
  discontinuous velocities at the waypoints.

<!-- -->

- **Cubic**: Position and velocity are specified. Guarantees continuity
  at the velocity level.

<!-- -->

- **Quintic**: Position, velocity and acceleration are specified:
  Guarantees continuity at the acceleration level.

#### Hardware interface type

The controller is templated to work with multiple hardware interface
types. Currently joints with **position**, **velocity** and **effort**
interfaces are supported. For position-controlled joints, desired
positions are simply forwarded to the joints; while for velocity
(effort) joints, the position+velocity trajectory following error is
mapped to velocity (effort) commands through a PID loop. Example
controller configurations can be found
[here](#controller-configuration-examples-1).

Similarly to the trajectory representation case above, it's possible to
support new hardware interfaces, or alternative mappings to an already
supported interface (eg. a proxy controller for generating effort
commands).

#### Other features

- **Realtime-safe** implementation.
- Proper handling of **wrapping** (continuous) joints.
- **Robust to system clock changes:** Discontinuous system clock changes
  do not cause discontinuities in the execution of already queued
  trajectory segments.

### Sending trajectories

#### Available interfaces

There are two mechanisms for sending trajectories to the controller: by
means of the **action interface** or the **topic interface**. Both use
the
[trajectory_msgs/msg/JointTrajectory](https://docs.ros.org/en/rolling/p/trajectory_msgs/msg/JointTrajectory.html)
message to specify trajectories, and require specifying values for *all*
the controller joints (as opposed to only a subset) if
allow_partial_joints_goal is not set to True.

The primary way to send trajectories is through the **action
interface**, and should be favored when execution monitoring is desired.
Action goals allow to specify not only the trajectory to execute, but
also (optionally) path and goal tolerances. When no tolerances are
specified, the defaults given in the parameter server are used (see
[ROS API](#ros-api-1) below). If
tolerances are violated during trajectory execution, the action goal is
aborted and the client is notified.

**Important note** Even when a goal has been aborted, the controller
will still attempt to execute the trajectory as best as possible.

The **topic interface** is a fire-and-forget alternative. Use this
interface if you don't care about execution monitoring. The
controller's path and goal tolerance specification is *not* used in
this case, as there is no mechanism to notify the sender about tolerance
violations. Note that although some degree of monitoring is available
through the `query_state` service and `state` topic (see
[ROS API](#ros-api-1) below), it
is much more cumbersome to realize than with the action interface.

#### Preemption policy

Only one action goal can be active at any moment, or none if the topic
interface is used. Path and goal tolerances are checked *only* for the
trajectory segments of the active goal.

When an active action goal is preempted by another command coming from
either the action or the topic interface, the goal is canceled and the
client is notified.

Sending an **empty trajectory** message from the **topic interface**
(not the action interface) will stop the execution of all queued
trajectories and enter position hold mode. The
`stop_trajectory_duration` parameter controls the duration of the stop
motion.

#### Trajectory replacement

Joint trajectory messages allow to specify the time at which a new
trajectory should start executing by means of the header timestamp,
where zero time (the default) means *"start now"*.

The arrival of a new trajectory command does *not necessarily* mean that
the controller will completely discard the currently running trajectory
and substitute it with the new one. Rather, the controller will take the
useful parts of both and combine them appropriately. Please refer to the
[understanding trajectory replacement](https://index.ros.org/p/joint_trajectory_controller)
page for a detailed description of this behavior.

### ROS API

#### Description

##### Action interface

The controller exposes a
[control_msgs::FollowJointTrajectoryAction](http://docs.ros.org/api/control_msgs/html/action/FollowJointTrajectory.html)
interface in the `follow_joint_trajectory` namespace of the
controller. See the action definition for more information on what to
send.

##### Subscribed Topics

- `command`
  ([trajectory_msgs/msg/JointTrajectory](https://docs.ros.org/en/rolling/p/trajectory_msgs/msg/JointTrajectory.html)):
  Trajectory to execute using the **topic interface**.

##### Published Topics

- `state`
  ([control_msgs/msg/JointTrajectoryControllerState](https://docs.ros.org/en/rolling/p/control_msgs/msg/JointTrajectoryControllerState.html)):
  Current controller state.

##### Services

- `query_state`
  ([control_msgs/srv/QueryTrajectoryState](https://docs.ros.org/en/rolling/p/control_msgs/srv/QueryTrajectoryState.html)):
  Query controller state at any future time.

##### Parameters

- `joints` (`string[]`): The list of joints to control.
- `constraints/goal_time` (`double`, default: `0.0`): If the timestamp
  of the goal trajectory point is t, then following the trajectory
  succeeds if it reaches the goal within t +/- goal_time, and aborts
  otherwise.
- `constraints/stopped_velocity_tolerance` (`double`, default: `0.01`):
  Velocity to be considered approximately equal to zero.
- `constraints/<joint>/goal` (`double`, default: `0.0`): Position
  tolerance for a particular joint to reach the goal. When the joint is
  within goal_position +/- goal_tolerance, than the trajectory can
  succeed.
- `constraints/<joint>/trajectory` (`double`, default: `0.0`): Position
  tolerance for a particular joint throughout the trajectory. If the
  joint position ever falls outside trajectory_position +/- tolerance,
  then the trajectory aborts.
- `gains/<joint>` (`associative array`): Key value pairs specifying a
  PID controller. This is required by the effort and velocity
  interfaces. See examples
  [here](#controller-configuration-examples-1).
- `velocity_ff/<joint>` (`double`, default: `0.0`): Gain for a velocity
  feed-forward term added to the PID controller output. This is optional
  and is only used by the effort and velocity interfaces. See examples
  [here](#controller-configuration-examples-1).
- `stop_trajectory_duration` (`double`, default: `0.0`): When starting
  the controller or canceling a trajectory, position hold mode is
  entered. This parameter specifies the time it takes to bring the
  current state (position and velocity) to a stop. Its value can be
  greater or equal than zero.
- `state_publish_rate` (`double`, default: `50`): Frequency (in Hz) at
  which the controller state is published.
- `action_monitor_rate` (`double`, default: `20`): Frequency (in Hz) at
  which the action goal status is monitored. This is an advanced
  parameter that should not require changing.
- `allow_partial_joints_goal` (`bool`, default: `False`): Enables
  sending JointTrajectory messages with a partial set of joints.

#### Controller configuration examples

##### Minimal description, position interface



```yaml
head_controller:
  type: "position_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint
```



##### Minimal description, velocity interface



```yaml
head_controller:
  type: "velocity_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint

  gains: # Required because we're controlling a velocity interface
    head_1_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
    head_2_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
```



##### Velocity FF, velocity interface



```yaml
head_controller:
  type: "velocity_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint

  gains: # Required because we're controlling a velocity interface
    head_1_joint: {p: 10,  d: 1, i: 1, i_clamp: 1} # Smaller 'p' term, since ff term does most of the work
    head_2_joint: {p: 10,  d: 1, i: 1, i_clamp: 1} # Smaller 'p' term, since ff term does most of the work

  velocity_ff:
    head_1_joint: 1.0
    head_2_joint: 1.0
```



##### Minimal description, effort interface



```yaml
head_controller:
  type: "effort_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint

  gains: # Required because we're controlling an effort interface
    head_1_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
    head_2_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
```



##### Complete description, effort interface



```yaml
head_controller:
  type: "effort_controllers/JointTrajectoryController"
  joints:
    - head_1_joint
    - head_2_joint

  constraints:
    goal_time: 0.5                   # Override default
    stopped_velocity_tolerance: 0.02 # Override default
    head_1_joint:
      trajectory: 0.05               # Not enforced if unspecified
      goal: 0.02                     # Not enforced if unspecified
    head_2_joint:
      goal: 0.01                     # Not enforced if unspecified

  gains: # Required because we're controlling an effort interface
    head_1_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}
    head_2_joint: {p: 100,  d: 1, i: 1, i_clamp: 1}

  state_publish_rate:  25            # Override default
  action_monitor_rate: 30            # Override default
  stop_trajectory_duration: 0        # Override default
```
