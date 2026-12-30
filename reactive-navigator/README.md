# Reactive TurtleBot3 navigator

ME 48B Mobile Robotics, homework 2. ROS Noetic, Python, Gazebo.

A single node drives a TurtleBot3 out of a room, through a corridor to two fixed goals, and then
keeps chasing a goal that jumps to a new position every 50 s. It has no map or planner, only laser
range readings and odometry.

![Recorded path](docs/path.png)

**How it works:** a state machine (`EXIT_ROOM -> GOAL_1 -> GOAL_2 -> DYNAMIC`). To leave the room it
follows the wall until the side reading opens up, centres on the gap and turns through it.

**Recorded run (787 s, 99 m):** both fixed goals were reached. After that, the robot came within
0.30 m of the moving goal in all 10 complete 50 s windows. Distances are from recorded odometry.

Main code: [`scripts/hw2_navigator.py`](scripts/hw2_navigator.py). The launch file needs the course's
`turtlebot3_gazebo` simulator setup. AI assistance was used to explain ROS concepts and support
debugging and code improvements.
