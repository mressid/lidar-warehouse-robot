# LiDAR object-seeking robot (ROS 2 + Gazebo, in C)

A simulated differential-drive robot in a warehouse. It finds free-standing objects with a
2D LiDAR, drives to each one and steers around obstacles, including two walking workers and
a moving cart. It can also map the warehouse with SLAM, explore it alone, and play a Snake-like
game among moving walls and people. The robot logic is written in C with `rclc`; the mapping uses
`slam_toolbox`.

**[How to run it](#how-to-run-it)** - [SLAM](#map-the-warehouse-slam) - [Exploration](#explore-the-whole-warehouse) - [Game](#the-game) - [How it works](#how-it-works) - [Path planning](#how-the-robot-chooses-its-path) - [Code snippets](#code-snippets)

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
  ros-lyrical-tf2-ros ros-lyrical-teleop-twist-keyboard \
  ros-lyrical-slam-toolbox ros-lyrical-nav2-map-server ros-lyrical-rviz2 \
  ros-lyrical-ros-gz-interfaces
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
| `mode` | `seek` (default), `explore`, `game`, `wander`, `manual` | Drive to objects, map the whole warehouse, play the game, only avoid obstacles, or drive it yourself |
| `moving` | `true` (default), `false` | Move the workers and the cart |
| `headless` | `false` (default), `true` | Run without the Gazebo window |
| `slam` | `true` in `seek`, `explore` and `game`, otherwise `false` | Build a map while driving, and correct the robot's position with it |
| `rviz` | same as `slam`, but `false` in `seek` | Open the map view |

### Change the speed while it runs

The robot's top forward speed is 0.4 m/s. Change it from a second terminal:

```bash
source /opt/ros/lyrical/setup.bash
ros2 topic pub --once /max_speed std_msgs/msg/Float32 "{data: 0.7}"
```

Values are kept between 0.1 and 1.0 m/s ([limits](ros2_ws/src/lidar_bot/src/speed.h)). Only the
robot changes, not the workers, the walls or the simulation clock. The robot still slows down near
obstacles and in turns. This works in every mode except `manual`, and a restart goes back to 0.4.

### The game

```bash
ros2 launch lidar_bot sim.launch.py mode:=game
```

Like the old Snake game. A green point appears at a random place and the robot drives to it.
Red sliding walls and walking people are in the way; touching one costs a life. A new one appears
every 3 points, and after 3 lives the game starts again. The score is printed in the terminal.
In one five-minute run the robot collected 7 points, was hit 4 times and lost one game.
The rules are at the top of [game.c](ros2_ws/src/lidar_bot/src/game.c).

![The game: green point, red walls and people](docs/game.jpg)

### Explore the whole warehouse

```bash
ros2 launch lidar_bot sim.launch.py mode:=explore moving:=false
```

The robot drives to the parts of the SLAM map it has not seen yet, until the map is complete.
`moving:=false` keeps the workers and the cart still, so they leave no marks on the map.

In one headless run it finished in about 350 s (95 m driven, 257 m² mapped). It brushed against three
things on the way (a pallet stack, a rack and a standing worker), which made the wheels slip: odometry
alone was 3 m off on average, SLAM 3 cm.

![The map growing while the robot explores](docs/exploration.png)

### Map the warehouse (SLAM)

```bash
ros2 launch lidar_bot sim.launch.py rviz:=true
```

[`slam_toolbox`](https://github.com/SteveMacenski/slam_toolbox) builds the map and corrects the
robot's position while it drives ([settings](ros2_ws/src/lidar_bot/config/slam.yaml)). To save the
map, from a second terminal:

```bash
source /opt/ros/lyrical/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/warehouse_map --ros-args -p use_sim_time:=true
```

<img src="docs/slam_map.png" width="640" alt="Map of the warehouse built by SLAM">

Measured in one 270 s headless run (70 m driven), against the simulator's exact position:

| Position from | Mean error | Largest error |
|---|---|---|
| Wheel odometry alone | 27 cm | 70 cm |
| SLAM | 2 cm | 6.5 cm |

In this mode the robot still decides where to drive from odometry and the LiDAR. `mode:=explore`
is the one that plans on the map.

### Troubleshooting

| Problem | What to do |
|---|---|
| `No module named 'catkin_pkg'` while building | Build with `./build.sh`, which selects the system Python |
| The map flashes in RViz when you open RViz yourself | Put `LIBGL_DRI3_DISABLE=1` before `rviz2`; the launch file already does it |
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
    B -- /lidar/scan, /tf --> M[slam_toolbox]
    M -- /map, map to odom --> E[explorer]
    M -- map to odom --> S
    M -- /map --> R[RViz]
    E -- /cmd_vel --> B
    J[game] -- /game/goal --> E
    J -- moves walls and people --> B
```

Only one node drives the robot at a time: `object_seeker`, `explorer`, `obstacle_avoider` or you.

`object_seeker` does five things:

1. **Detect** - group neighbouring points and keep small groups with open space around them.
2. **Track** - remember where each one is and ignore those that move.
3. **Plan** - find a route around the obstacles with A*, on a grid redrawn by every scan.
4. **Move** - follow it with DWA (Dynamic Window Approach): imagine many motions, throw away those
   where the robot's real outline, rear corners included, would touch something, take the best.
5. **Explore** - with no target in view, head for places not visited yet.

If it stays in one place too long, it moves to open space and plans again. An object it could not
reach is tried again a minute later. SLAM corrects its position: after a bump the wheels slip, and
wheel odometry alone would stay wrong from then on.

`explorer` works on the SLAM map. Once per second it looks for the nearest *frontier* (free floor
next to unknown floor) with a breadth-first search, keeping 0.35 m from obstacles, then follows the
path with the same LiDAR avoidance. In the game it goes to the green point instead, and plans on its
own grid, redrawn by every scan, so a wall that has moved away is forgotten at once.

`game` is the referee: it places the points, moves the walls and people, counts hits with the
simulator's exact positions and keeps the score.

## How the robot chooses its path

This is what `object_seeker` does in `seek` mode. The code is in
[navigator.h](ros2_ws/src/lidar_bot/src/navigator.h) and is explained [below](#finding-the-route-a).

**1. Draw a grid.** The floor is divided into 10 cm squares. Every scan marks them free or blocked, so
a worker who has walked away is erased as soon as the LiDAR sees that place again.

**2. Find the route with A\*.** Starting from the robot, it looks at square after square until it is
0.8 m from the object, always continuing with the most promising one: the lowest *cost so far +
straight line left*. Near an obstacle a step costs up to 4 times more, and squares less than 0.35 m
from one are forbidden. So it prefers a slightly longer way in the open to squeezing past a rack.

<img src="docs/astar.png" width="640" alt="A* route from an aisle to a drum, around the racks and the moving workers">

**3. Follow it with DWA.** The robot aims at a point about 1 m ahead on the route. Ten times per second
it imagines 136 motions (8 speeds × 17 turn rates) over the next 1.5 s, drops those where its outline
would come too close to something, and takes the best of the rest.

<img src="docs/dwa.png" width="520" alt="The 136 imagined motions: 43 rejected near a barrel, the chosen one in orange">

The route is kept until something blocks it, the robot leaves it or the target moves; otherwise the
robot would hesitate between two similar ways. If it stays in one place too long, it moves to open
space and plans again.

*Both pictures are drawn from the data of the real code, run in a simplified simulator.*

`explorer` (exploration and game) uses a simpler method: the route with the fewest squares, then the
free heading closest to it.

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

### Finding the route (A*)

[`src/navigator.h`](ros2_ws/src/lidar_bot/src/navigator.h), `nav_search()`: this runs for each of the
eight neighbours (`next`) of the square being looked at (`c`).

```c
if (nav_room[next] < NAV_BLOCKED && dist(nav_centre(next), robot) > NAV_ESCAPE)
    continue;

/* a step costs its length, and up to four times more close to obstacles */
float tight = (NAV_COMFORT - nav_room[next]) / (NAV_COMFORT - NAV_BLOCKED);
float cost = nav_cost[c] + NAV_CELL * (dx && dy ? 1.4142f : 1.0f) * (1 + 3 * tight);
if (cost >= nav_cost[next])
    continue;
nav_cost[next] = cost;
nav_from[next] = c;

/* A*: look first where the way so far plus the straight line left is shortest */
nav_push(cost + (goal ? fmaxf(dist(nav_centre(next), *goal) - reach, 0) : 0), next);
```

- `nav_room[next]` is the distance from that square to the nearest obstacle. Under 0.35 m
  (`NAV_BLOCKED`) the square is skipped, except within 0.5 m of the robot, so that it can leave a
  tight spot.
- `tight` goes from 0 (0.70 m of room or more) to 1 (0.35 m), so a step costs 1 to 4 times its length.
- `nav_cost` is the cheapest way found so far. `nav_from` remembers where it came from;
  `nav_take_path()` follows it backwards from the object to get the route.
- `nav_push()` puts the square in a waiting list sorted by *cost so far + straight line left*. The
  second part is what makes it A*: squares toward the object are looked at first.

### Choosing the motion (DWA)

[`src/navigator.h`](ros2_ws/src/lidar_bot/src/navigator.h), `nav_choose()`: this runs for each of the
136 motions (`want`), ten times per second.

```c
/* Imagine it: speed up or slow down to it, and see where that leads. */
vec_t at = {0, 0};
float yaw = 0.0f, air = 9.0f, v = current.speed, w = current.turn;
for (float t = 0.0f; t < NAV_HORIZON && air >= limit; t += NAV_STEP) {
    v += clampf(want.speed - v, -NAV_ACCEL * NAV_STEP, NAV_ACCEL * NAV_STEP);
    w += clampf(want.turn - w, -NAV_SPIN_ACCEL * NAV_STEP, NAV_SPIN_ACCEL * NAV_STEP);
    yaw += w * NAV_STEP;
    at.x += v * cosf(yaw) * NAV_STEP;
    at.y += v * sinf(yaw) * NAV_STEP;
    air = fminf(air, nav_air(at, yaw));
}
if (air < limit)
    continue;

```

It simulates the next 1.5 s in steps of 0.15 s, with the real acceleration limits. `nav_air()` gives
the distance between the robot's outline and the nearest LiDAR point; under 6 cm (`limit`) the motion
is dropped. The others get a cost, and the lowest wins:

```c
/* Lower is better: ends near the carrot and facing it, with some air around, not
 * in reverse, and not changing its mind all the time. */
float left = dist(at, *carrot);
float facing = fabsf(wrap(atan2f(carrot->y - at.y, carrot->x - at.x) - yaw));
facing *= fminf(left / 0.4f, 1.0f); /* on top of the carrot, "facing it" means nothing */
float cost = left + 0.4f * facing +
             0.6f * fmaxf(NAV_AIR - air, 0.0f) / NAV_AIR + (i < 0 ? 0.15f : 0.0f) +
             0.06f * fabsf(want.turn - current.turn);
```

### Finding where to explore

[`src/explorer.c`](ros2_ws/src/lidar_bot/src/explorer.c)

```c
/* Free floor, far enough from obstacles, touching floor not mapped yet. */
static bool is_frontier(int cell)
{
    int w = (int)map_msg.info.width, h = (int)map_msg.info.height;
    int x = cell % w, y = cell / w;
    const int8_t *d = map_msg.data.data;

    if (d[cell] < 0 || d[cell] >= OCCUPIED || blocked[cell])
        return false;
    return (x > 0 && d[cell - 1] < 0) || (x < w - 1 && d[cell + 1] < 0) ||
           (y > 0 && d[cell - w] < 0) || (y < h - 1 && d[cell + w] < 0);
}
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
    src/navigator.h            finds routes (A*) and safe motions (DWA)
    src/obstacle_avoider.c     simple wander mode
    src/traffic.c              moves the workers and the cart
    src/explorer.c             explores with the SLAM map; drives in the game
    src/game.c                 the game: points, moving walls and people, score
    src/speed.h                the /max_speed topic and its limits
    launch/sim.launch.py       starts everything
    config/bridge.yaml         Gazebo <-> ROS topics
    config/slam.yaml           slam_toolbox settings
    rviz/slam.rviz             the map view
    models/lidar_bot/          robot with LiDAR
    models/game/               the game's wall, person and point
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
- Moving obstacles leave marks in the SLAM map and can distort it, especially in the game.
- A saved map cannot be loaded back yet.
- While exploring, the robot can brush against obstacles when it turns close to them.
- In the game the robot reacts to where walls and people are, not to where they are going.
