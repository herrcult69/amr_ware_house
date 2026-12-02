# Autonomous Pallet Stacker AMR — Unity Warehouse Simulation (Milestone 1)

> **Status: Milestone 1 (complete).** Pairs with ROS repo branch `Milestone_1` (tag `milestone-1`). Later milestones: see the `Milestone_2` branch.
> **Unity:** 2022.3 LTS (2022.3.62f3). **Bridge:** Unity Robotics Hub ROS-TCP-Connector, port 10000.

## What is here
- `Assets/Scenes/Milestone_1.unity`: warehouse corridor with a pallet rack bay at (4.0, 5.0) and a 25 cm staging station.
- The `xstack_amr` robot (differential drive, mast lift) with `StackerController` (`/cmd_vel`, `/lift_cmd`), `PlanarOdometryPublisher` (`/odom`, `/tf`) and a lidar publisher.

## Run
1. Start the Docker container from the ROS repo and run `roslaunch amr_navigation unity_bridge.launch`.
2. Open this project in Unity Hub, open `Milestone_1.unity`, press Play.
3. In the container: `roslaunch amr_navigation milestone1.launch`.

Manual driving in Play mode: W/S forward/back, A/D turn, R/F raise/lower forks.
