# LiDAR object-seeking robot (ROS 2 + Gazebo, in C)

A simulated differential-drive robot in a warehouse. It finds free-standing objects with a
2D LiDAR, drives to each one and steers around obstacles, including two walking workers and
a moving cart. The robot logic is written in C with `rclc`.

**[How to run it](#how-to-run-it)** - [How it works](#how-it-works) - [Code snippets](#code-snippets)

![Follow camera beside the live LiDAR view](docs/drive.gif)

*Left: camera following the robot. Right: what the LiDAR sees. The orange ring is the current target.*

![The warehouse](docs/warehouse.png)

## The route

![Top view with the path and the objects reached](docs/route.gif)

*170 seconds of simulation, played about 12 times faster. Numbered dots are objects reached.*

## Is it working?

These indicators were measured from one recorded run (the same one as the GIFs).

![Health checks](docs/health.png)

![Run dashboard](docs/dashboard.png)

What the node prints while it runs:

![Console output](docs/console.png)

One LiDAR scan, with the target and the nearest obstacle marked:

![Annotated LiDAR scan](docs/lidar_view.png)

A longer test (8 minutes of simulation, 148 m) reported 15 objects without any contact.
Eleven were bollards, pallet stacks, drums or a barrel. Four were rack ends (see Limits).

To check a running system yourself:

```bash
ros2 node list                     # object_seeker, traffic, ros_gz_bridge, ...
ros2 topic hz /lidar/scan          # about 10 Hz when the simulation runs in real time
ros2 topic echo /cmd_vel           # changes as the robot drives and turns
```

## How to run it

### 1. Requirements

- Ubuntu 26.04 with [ROS 2 Lyrical](https://docs.ros.org/en/lyrical/Installation.html)
  installed in `/opt/ros/lyrical`
- A working graphics driver (the simulated LiDAR is rendered on the GPU)

### 2. Install the packages

```bash
sudo apt update
sudo apt install git build-essential python3-colcon-common-extensions \
  ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge ros-lyrical-rclc \
  ros-lyrical-tf2-ros ros-lyrical-teleop-twist-keyboard
```

### 3. Get the code and build it

```bash
git clone https://github.com/mressid/lidar-warehouse-robot.git
cd lidar-warehouse-robot/ros2_ws
./build.sh
```

### 4. Start the simulation

```bash
source install/setup.bash
ros2 launch lidar_bot sim.launch.py
```

The Gazebo window opens and the robot starts looking for objects by itself. The terminal prints
`Object found ...` and `REACHED object N ...`. Press **Ctrl+C** to stop everything.

In every new terminal, run `source install/setup.bash` again (from `ros2_ws`).

### 5. Other ways to run it

```bash
ros2 launch lidar_bot sim.launch.py mode:=wander      # only avoid obstacles
ros2 launch lidar_bot sim.launch.py headless:=true    # no Gazebo window
ros2 launch lidar_bot sim.launch.py moving:=false     # workers and cart stand still
ros2 launch lidar_bot sim.launch.py mode:=manual      # you drive
```

For manual driving, open a second terminal:

```bash
source /opt/ros/lyrical/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Launch option | Values | Effect |
|---|---|---|
| `mode` | `seek` (default), `wander`, `manual` | Drive to objects, only avoid obstacles, or drive it yourself |
| `moving` | `true` (default), `false` | Move the workers and the cart |
| `headless` | `false` (default), `true` | Run without the Gazebo window |

### Troubleshooting

| Problem | What to do |
|---|---|
| `No module named 'catkin_pkg'` while building | Build with `./build.sh`, which selects the system Python |
| The Gazebo window does not open on Wayland | Run `export QT_QPA_PLATFORM=xcb` first, then launch |
| The robot behaves strangely or positions jump | An old simulation is still running: `pkill -f "gz sim"` |
| `Package 'lidar_bot' not found` | Run `source install/setup.bash` in that terminal |

## How it works

```mermaid
flowchart LR
    G[Gazebo warehouse] <--> B[ros_gz_bridge]
    B -- /lidar/scan --> S[object_seeker]
    B -- /odom --> S
    S -- /cmd_vel --> B
    B -- positions --> T[traffic]
    T -- worker and cart velocities --> B
```

`object_seeker` does four things on every scan:

1. **Detect** - group neighbouring points and keep small groups with open space around them.
2. **Track** - remember where each one is and ignore those that move.
3. **Steer** - take the free heading closest to the target.
4. **Explore** - with no target in view, head for places not visited yet.

## Code snippets

### What counts as an object

[`src/object_seeker.c`](ros2_ws/src/lidar_bot/src/object_seeker.c)

```c
/* what counts as an object */
#define GAP 0.25f            /* points closer than this belong to the same group, m */
#define MIN_WIDTH 0.10f      /* m */
#define MAX_WIDTH 1.50f      /* m */
#define CLEARANCE 0.45f      /* open space needed around an object, m */
#define DEPTH_STEP 0.30f     /* the background must be this much farther, m */
#define DETECT_RANGE 6.0f    /* m */
#define CONFIRM_TIME 2.0     /* it must stand still this long, s */
#define SAME_OBJECT 1.2f     /* m; do not visit the same object twice */
/* People may stop when the robot comes close, so decide what stands still from farther away. */
#define JUDGE_DISTANCE 1.6f  /* m */
```

### Ignoring things that move

[`src/object_seeker.c`](ros2_ws/src/lidar_bot/src/object_seeker.c)

```c
    if (now - t->ref_time >= 1.5) {
        if (dist(t->pos, t->ref) / (float)(now - t->ref_time) > 0.22f) { /* it moves */
            t->moving = true;
            t->confirmed = false;
        } else if (!t->moving && now - t->first_seen >= CONFIRM_TIME &&
                   dist(t->pos, robot) > JUDGE_DISTANCE) {
            t->confirmed = true;
        }
        t->ref = t->pos;
        t->ref_time = now;
    }
```

### Measuring free space in a direction

[`src/object_seeker.c`](ros2_ws/src/lidar_bot/src/object_seeker.c)

```c
/* How far the robot can go in direction `heading` (robot frame) before it hits something. */
static float free_distance(float heading, float half_width)
{
    float c = cosf(heading), s = sinf(heading), nearest = 8.0f;
    for (int i = 0; i < beams; i++) {
        if (!valid[i])
            continue;
        float x = c * hit[i].x + s * hit[i].y;
        float y = -s * hit[i].x + c * hit[i].y;
        if (x > 0.0f && x < nearest && fabsf(y) < half_width)
            nearest = x;
    }
    return nearest;
}
```

### Choosing the heading

[`src/object_seeker.c`](ros2_ws/src/lidar_bot/src/object_seeker.c)

```c
    for (int attempt = 0; attempt < 2 && !found; attempt++) {
        width = attempt ? TIGHT_HALF_WIDTH : HALF_WIDTH;
        for (int deg = -180; deg < 180; deg += 5) {
            float h = (float)deg * PI / 180.0f;
            if (free_distance(h, width) < need)
                continue;
            float cost = fabsf(wrap(h - goal)) + 0.3f * fabsf(wrap(h - previous));
            if (cost < best_cost) {
                best_cost = cost;
                heading = h;
                found = true;
            }
        }
    }
    if (!found) { /* boxed in */
        backup_until = now + 1.5;
        return;
    }
    last_heading = wrap(robot_yaw + heading);
```

### Connecting Gazebo to ROS

[`config/bridge.yaml`](ros2_ws/src/lidar_bot/config/bridge.yaml)

```yaml
- ros_topic_name: /lidar/scan
  gz_topic_name: /lidar/scan
  ros_type_name: sensor_msgs/msg/LaserScan
  gz_type_name: gz.msgs.LaserScan
  direction: GZ_TO_ROS
```

### The LiDAR sensor

[`models/lidar_bot/model.sdf`](ros2_ws/src/lidar_bot/models/lidar_bot/model.sdf)

```xml
      <sensor name="laser" type="gpu_lidar">
        <topic>/lidar/scan</topic>
        <gz_frame_id>lidar_link</gz_frame_id>
        <update_rate>10</update_rate>
        <lidar>
          <scan>
            <horizontal>
              <samples>360</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159</min_angle>
              <max_angle>3.14159</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>0.1</min>
            <max>10.0</max>
            <resolution>0.01</resolution>
          </range>
        </lidar>
        <visualize>true</visualize>
      </sensor>
```

## Project layout

```
ros2_ws/
  build.sh                     build the workspace
  src/lidar_bot/
    src/object_seeker.c        find objects, drive to them, avoid obstacles
    src/obstacle_avoider.c     simple wander mode
    src/traffic.c              moves the workers and the cart
    launch/sim.launch.py       starts everything
    config/bridge.yaml         Gazebo <-> ROS topics
    models/lidar_bot/          robot with LiDAR
    worlds/warehouse.sdf       generated world
    tools/generate_world.py    edit the layout here, run it, then build again
docs/                          images used in this file
```

## Limits

- The LiDAR scans one flat plane at 24 cm, so anything lower is invisible to the robot.
- Seen head-on, the end of a rack looks like a free-standing box.
- Telling workers from objects relies partly on judging from more than 1.6 m away, which suits
  how these simulated workers behave.
- Visited objects are remembered only until the node stops.
- It does not build a map.
