# Commands

## In every new terminal

```bash
source ~/Projects/lidar_sim/ros2_ws/install/setup.bash
```

## Build

```bash
~/Projects/lidar_sim/ros2_ws/build.sh
```

Needed after changing a C file. Restart the simulation afterwards.

## Start the simulation

Run one at a time. Ctrl+C stops it.

```bash
ros2 launch lidar_bot sim.launch.py                               # find objects and drive to them
ros2 launch lidar_bot sim.launch.py mode:=wander                  # only avoid obstacles
ros2 launch lidar_bot sim.launch.py mode:=explore moving:=false   # map the whole warehouse
ros2 launch lidar_bot sim.launch.py mode:=game                    # the Snake-like game
ros2 launch lidar_bot sim.launch.py mode:=manual                  # you drive
ros2 launch lidar_bot sim.launch.py rviz:=true                    # show the map while driving
ros2 launch lidar_bot sim.launch.py headless:=true                # no Gazebo window
ros2 launch lidar_bot sim.launch.py moving:=false                 # workers and cart stand still
ros2 launch lidar_bot sim.launch.py rviz:=false                   # no map view
```

The options can be combined. If no window opens on Wayland, run this first:

```bash
export QT_QPA_PLATFORM=xcb
```

## Change the top speed (second terminal)

Not for `manual`. Values are kept between 0.1 and 1.0 m/s; the default is 0.4.

```bash
ros2 topic pub --once /max_speed std_msgs/msg/Float32 "{data: 0.7}"   # faster
ros2 topic pub --once /max_speed std_msgs/msg/Float32 "{data: 0.2}"   # slower
ros2 topic pub --once /max_speed std_msgs/msg/Float32 "{data: 0.4}"   # back to the default
```

## Drive by hand (start with `mode:=manual`)

With the keyboard:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Or one move at a time. The robot keeps the last command, so finish with **stop**.

```bash
ros2 topic pub -w 1 -r 10 -t 40 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}}"    # forward
ros2 topic pub -w 1 -r 10 -t 40 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.4}}"   # backward
ros2 topic pub -w 1 -r 10 -t 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.8}}"   # turn left
ros2 topic pub -w 1 -r 10 -t 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: -0.8}}"  # turn right
ros2 topic pub -w 1 -r 10 -t 3 /cmd_vel geometry_msgs/msg/Twist "{}"                     # stop
```

## Camera follows the robot (second terminal, Gazebo window open)

```bash
gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW, follow_target: {name: "lidar_bot"}, follow_offset: {x: -1.2, z: 0.8}, follow_pgain: 0.2'   # just behind the robot
gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW, follow_target: {name: "lidar_bot"}, follow_offset: {x: -3.0, z: 2.5}, follow_pgain: 0.2'   # farther and higher
```

To get the free camera back, run **both** lines in this order (`NONE` alone leaves it following):

```bash
gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW, follow_target: {name: "none"}'
gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: NONE'
```

`x` is the distance behind the robot (negative) and `z` the height, in metres.

## Look inside a running robot

```bash
ros2 node list                                   # running programs
ros2 topic list -t                               # topics and their types
ros2 node info /object_seeker                    # what one node sends and receives
ros2 topic hz /lidar/scan                        # scan rate, about 10 Hz
ros2 topic echo /lidar/scan --once --no-arr      # one scan, without the 360 numbers
ros2 topic echo /cmd_vel                         # the commands sent to the robot
ros2 topic echo /odom --once                     # position from the wheels
ros2 topic echo /ground_truth/odom --once        # exact position from the simulator
ros2 run tf2_ros tf2_echo base_link lidar_link   # where the LiDAR sits
```

## Save the SLAM map (in every mode except `wander` and `manual`)

```bash
ros2 run nav2_map_server map_saver_cli -f ~/warehouse_map --ros-args -p use_sim_time:=true
```

## Change the warehouse

Edit `ros2_ws/src/lidar_bot/tools/generate_world.py`, then:

```bash
python3 ~/Projects/lidar_sim/ros2_ws/src/lidar_bot/tools/generate_world.py
~/Projects/lidar_sim/ros2_ws/build.sh
```

## When something is wrong

```bash
pgrep -af 'gz sim'     # is an old simulation still running?
pkill -f 'gz sim'      # stop every simulation
```
