### Folder
```
Experimental/
├── erl1/                        main package
│   ├── launch/                  spawn_assignment2.launch.py is yours
│   ├── src/                     PlanSys2 action nodes and planner client (C++)
│   ├── scripts/                 marker_display_node.py, treasure_finder.py
│   ├── config/  urdf/  rviz/  worlds/  models/
├── treasure_hunt_assignment2/
│   ├── treasure_hunt/           oracle, PDDL domain and problem, clues
│   └── treasure_hunt_interfaces/   GetClue service
├── ros2_navigation/             Nav2 and SLAM launch files, config, maps
├── ros_aruco_opencv/            ArUco detector and its messages
└── custom_msgs/                 Box message
```

### How to start it

Build once, from your workspace root (with the repo in src):
```
colcon build
source install/setup.bash
```

Then run these, doing source install/setup.bash in each terminal.

**Terminal 1**: simulation, Nav2, SLAM and PlanSys2
```
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$PWD/src/Experimental/erl1/models
ros2 launch erl1 spawn_assignment2.launch.py
```

**Terminal 2**: oracle (the launch file defines its path but never starts it)
```
ros2 launch treasure_hunt oracle.launch.py
```

**Terminal 3**: ArUco detector (also not started)
```
ros2 run aruco_opencv aruco_tracker_autostart --ros-args --params-file $(ros2 pkg prefix aruco_opencv)/share/aruco_opencv/config/aruco_tracker.yaml -p use_sim_time:=true
```

**Terminal 4**: planner, after the others have finished starting (it's commented out in the launch file)
```
ros2 run erl1 get_plan_and_execute --ros-args -p use_sim_time:=true
```