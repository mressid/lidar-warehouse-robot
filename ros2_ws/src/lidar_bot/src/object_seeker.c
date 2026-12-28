/*
 * Find free-standing objects with the LiDAR, drive to each one in turn and avoid
 * whatever is in the way.
 *
 *   1. detect   - group scan points; keep small groups with open space around them
 *   2. track    - remember where each one is; ignore those that move (workers, cart)
 *   3. navigate - find a route (A*) and follow it safely (DWA), see navigator.h
 *   4. explore  - with no target in view, go to places not visited yet
 *
 * The position comes from wheel odometry, corrected by SLAM when it runs: after a
 * bump the wheels slip, and odometry alone would be wrong from then on.
 */
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <tf2_msgs/msg/tf_message.h>

#include "navigator.h"
#include "speed.h"

#define PI 3.14159265f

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

/* driving */
#define MAX_TURN 0.9f        /* rad/s */
#define ARRIVE_DISTANCE 0.65f /* from the LiDAR to the object's surface, m */
#define TARGET_REACH 0.8f     /* the route ends this close to the object, then drive straight, m */
#define GIVE_UP_TIME 20.0     /* without getting closer, s */
#define TARGET_TIME 90.0      /* longest time for one object, s */
#define RETRY_TIME 60.0       /* try an object that was given up again after this, s */
#define STUCK_TIME 2.5        /* neither moving nor turning for this long means stuck, s */
#define SPIN_TIME 8.0         /* and so does turning on the spot for this long, s */

/* sizes of the fixed tables */
#define MAX_BEAMS 1440
#define MAX_TRACKS 64
#define MAX_DONE 128
#define GRID 26 /* 1 m cells, -13..13 m */

/* A "track": one object followed from scan to scan. */
typedef struct {
    bool used, confirmed, moving;
    vec_t pos, ref;        /* map frame */
    float width;
    double first_seen, last_seen, ref_time;
} track_t;

/* ROS publisher and the stop flag. */
static rcl_publisher_t cmd_pub;
static volatile sig_atomic_t stop_requested = 0;

/* The robot's pose in the map: wheel odometry, plus SLAM's correction of it (zero without SLAM). */
static vec_t robot;
static float robot_yaw;
static motion_t moving_now; /* measured speed */
static bool have_odom = false;
static vec_t odom_pos, correction_pos;
static float odom_yaw, correction_yaw;

/* The latest scan. */
static float range_of[MAX_BEAMS];  /* per beam; range_max when nothing was hit */
static vec_t hit[MAX_BEAMS];       /* hit points, robot frame */
static bool valid[MAX_BEAMS];
static int beams;

/* Memory: objects being watched, objects already dealt with, and how often each 1 m cell of the
 * floor was visited. */
static track_t tracks[MAX_TRACKS];
static vec_t done[MAX_DONE];       /* visited or given up */
static double done_until[MAX_DONE]; /* given up: when to try again */
static int done_count = 0, reached_count = 0;
static unsigned visits[GRID][GRID];

/* What the robot is doing now, with the timers and headings it needs. */
static enum { SEARCH, GOTO, PAUSE } state = SEARCH;
static int target = -1;
static vec_t target_pos;
static float best_distance;
static double best_time, target_since, pause_until;
static vec_t explore_goal;
static bool have_explore_goal = false;
static double explore_since;

/* Following the route, and noticing when it does not work. */
static vec_t planned_goal, still_pos;
static float still_yaw;
static double next_check, still_since, facing_since, escape_until;

/* Ctrl+C or a kill request: ask the main loop to finish. */
static void on_signal(int signum)
{
    (void)signum;
    stop_requested = 1;
}

/* Change of frame: from "seen from the robot" to the map. */
static vec_t to_map(vec_t p)
{
    float c = cosf(robot_yaw), s = sinf(robot_yaw);
    return (vec_t){robot.x + c * p.x - s * p.y, robot.y + s * p.x + c * p.y};
}

/* And the other way round. */
static vec_t to_robot(vec_t p)
{
    float c = cosf(robot_yaw), s = sinf(robot_yaw);
    float dx = p.x - robot.x, dy = p.y - robot.y;
    return (vec_t){c * dx + s * dy, -s * dx + c * dy};
}

/* Has this object been visited or given up already? */
static bool already_done(vec_t p, double now)
{
    for (int i = 0; i < done_count; i++)
        if (dist(done[i], p) < SAME_OBJECT && now < done_until[i])
            return true;
    return false;
}

/* Remember it, so that it is not chosen again before `until`. */
static void mark_done(vec_t p, double until)
{
    if (done_count < MAX_DONE) {
        done_until[done_count] = until;
        done[done_count++] = p;
    }
}

/* ---------------------------------------------------------------- detection */

/* An object was seen at p: update its track, or start a new one. */
static void observe(vec_t p, float width, double now)
{
    int best = -1, empty = -1;
    float best_d = 0.6f;

    /* Find the known track closest to p (within 0.6 m), noting a free slot on the way. */
    for (int i = 0; i < MAX_TRACKS; i++) {
        if (!tracks[i].used) {
            empty = i;
            continue;
        }
        float d = dist(tracks[i].pos, p);
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }

    /* Nothing close enough: this is a new object. */
    if (best < 0) {
        if (empty >= 0)
            tracks[empty] = (track_t){.used = true, .pos = p, .ref = p, .width = width,
                                      .first_seen = now, .last_seen = now, .ref_time = now};
        return;
    }

    /* Known object: update it. */
    track_t *t = &tracks[best];
    t->pos = p;
    t->width = width;
    t->last_seen = now;

    /* Every 1.5 s, compare with where it was: decide whether it moves or can be trusted as a
     * real, still object. */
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
}

/* Do two neighbouring beams hit the same thing? */
static bool linked(int a, int b)
{
    return valid[a] && valid[b] && dist(hit[a], hit[b]) < GAP;
}

/* Cut the scan into groups of points and keep those that look like a free-standing object. */
static void detect_objects(double now)
{
    /* Choose where to start reading the circle. */
    int start = 0;
    while (start < beams && linked(start, (start + beams - 1) % beams))
        start++; /* begin at a break, so no group is cut at the end of the scan */
    if (start == beams)
        return;

    /* Walk once around the scan, one group at a time. */
    for (int k = 0; k < beams;) {
        /* Collect the group: all following beams linked to each other. */
        int first = (start + k) % beams, n = 1;
        if (!valid[first]) {
            k++;
            continue;
        }
        while (k + n < beams && linked((start + k + n - 1) % beams, (start + k + n) % beams))
            n++;
        int last = (start + k + n - 1) % beams;
        int before = (first + beams - 1) % beams, after = (last + 1) % beams;
        k += n;

        /* Test 1: the size must be plausible. */
        float width = dist(hit[first], hit[last]);
        if (n < 3 || width < MIN_WIDTH || width > MAX_WIDTH)
            continue;
        /* a nearer neighbour means part of it is hidden, so its size is unknown */
        if (range_of[before] < range_of[first] + DEPTH_STEP ||
            range_of[after] < range_of[last] + DEPTH_STEP)
            continue;

        /* Centre of the group, ignored if too far to be judged. */
        vec_t centre = {0, 0};
        for (int j = 0; j < n; j++) {
            centre.x += hit[(first + j) % beams].x / (float)n;
            centre.y += hit[(first + j) % beams].y / (float)n;
        }
        if (hypotf(centre.x, centre.y) > DETECT_RANGE)
            continue;

        /* Test 2: no other point may be near it (a wall or rack corner is not an object). */
        bool alone = true;
        for (int other = 0; other < beams && alone; other++) {
            if (!valid[other] || (other - first + beams) % beams < n)
                continue;
            for (int j = 0; j < n; j++) {
                if (dist(hit[other], hit[(first + j) % beams]) < CLEARANCE) {
                    alone = false;
                    break;
                }
            }
        }

        /* It passed: record it in the map frame. */
        if (alone)
            observe(to_map(centre), width, now);
    }

    /* Forget tracks not seen for 1.5 s, except the current target. */
    for (int i = 0; i < MAX_TRACKS; i++)
        if (tracks[i].used && i != target && now - tracks[i].last_seen > 1.5)
            tracks[i].used = false;
}

/* ------------------------------------------------------------------ driving */

/* Publish one drive command: forward speed (m/s) and turn rate (rad/s). */
static void send_velocity(float linear, float angular)
{
    geometry_msgs__msg__Twist cmd = {0};
    cmd.linear.x = linear;
    cmd.angular.z = angular;
    if (rcl_publish(&cmd_pub, &cmd, NULL) != RCL_RET_OK)
        rcl_reset_error();
}

/* Make the best safe motion toward a point of the map. */
static void drive_at(vec_t point, float speed_limit)
{
    vec_t carrot = to_robot(point);
    motion_t m = nav_choose(&carrot, moving_now, speed_limit, MAX_TURN);
    send_velocity(m.speed, m.turn);
}

/* Has the robot been in the same place for too long? Then head for open space for 3 s. */
static bool escape(double now)
{
    if (dist(robot, still_pos) > 0.15f || still_since == 0.0) { /* it moved, or just started */
        still_pos = robot;
        still_since = facing_since = now;
    }
    if (fabsf(wrap(robot_yaw - still_yaw)) > 0.3f) {
        still_yaw = robot_yaw;
        facing_since = now;
    }
    if (now >= escape_until && (now - facing_since > STUCK_TIME || now - still_since > SPIN_TIME)) {
        printf("Stuck at (%.1f, %.1f): moving away and planning again.\n", robot.x, robot.y);
        escape_until = now + 3.0;
        still_since = facing_since = escape_until;
        nav_path_length = 0;
    }
    if (now >= escape_until)
        return false;

    /* Often the way out is not where the robot wants to go: right beside a rack, turning away
     * would swing the rear into it, and it must first drive straight on. */
    motion_t m = nav_choose(NULL, moving_now, max_speed, MAX_TURN);
    send_velocity(m.speed, m.turn);
    return true;
}

/* Follow a route to `goal`, making a new one when needed. False if there is no way. */
static bool navigate(vec_t goal, float reach, double now)
{
    /* Keep the route while it is free: changing it all the time would make the robot dither. */
    if (now >= next_check || dist(goal, planned_goal) > 0.4f) {
        next_check = now + 0.5;
        if (dist(goal, planned_goal) > 0.4f || !nav_path_ok(robot, now)) {
            nav_path_length = 0;
            planned_goal = goal;
            int end = nav_search(robot, &goal, reach, now);
            if (end >= 0)
                nav_take_path(end);
        }
    }
    if (nav_path_length == 0) {
        send_velocity(0.0f, 0.0f);
        return false;
    }
    drive_at(nav_carrot(robot, 0.8f + 0.8f * max_speed), max_speed);
    return true;
}

/* Go where the robot has been least, nearest places first. */
static void explore(double now)
{
    /* Arrived, or it takes too long: count it as visited and choose another place. */
    if (have_explore_goal && (dist(robot, explore_goal) < 0.7f || now - explore_since > 40.0)) {
        visits[(int)clampf(explore_goal.x + GRID / 2, 0, GRID - 1)]
              [(int)clampf(explore_goal.y + GRID / 2, 0, GRID - 1)] += 50;
        have_explore_goal = false;
    }

    if (!have_explore_goal) {
        float best = INFINITY;
        nav_search(robot, NULL, 0, now); /* the way to everywhere */
        for (int x = 0; x < GRID; x++)
            for (int y = 0; y < GRID; y++) {
                vec_t p = {(float)(x - GRID / 2) + 0.5f, (float)(y - GRID / 2) + 0.5f};
                int cell = nav_cell(p);
                if (cell < 0 || !nav_known[cell] || nav_room[cell] < 0.5f ||
                    nav_cost[cell] == INFINITY || dist(p, robot) < 1.5f)
                    continue;
                float cost = 2.0f * logf(1.0f + (float)visits[x][y]) + 0.3f * nav_cost[cell] +
                             0.5f * (float)(rand() % 100) / 100.0f;
                if (cost < best) {
                    best = cost;
                    explore_goal = p;
                    have_explore_goal = true;
                }
            }
        explore_since = now;
    }

    /* No way there after all: choose again next time. */
    if (!have_explore_goal)
        send_velocity(0.0f, 0.0f);
    else if (!navigate(explore_goal, 0.3f, now)) {
        visits[(int)clampf(explore_goal.x + GRID / 2, 0, GRID - 1)]
              [(int)clampf(explore_goal.y + GRID / 2, 0, GRID - 1)] += 20;
        have_explore_goal = false;
    }
}

/* ----------------------------------------------------------------- behaviour */

/* Pick the nearest confirmed object not yet dealt with. */
static void choose_target(double now)
{
    float nearest = 1e9f;
    for (int i = 0; i < MAX_TRACKS; i++) {
        track_t *t = &tracks[i];
        if (!t->used || !t->confirmed || already_done(t->pos, now) || dist(t->pos, robot) >= nearest)
            continue;
        nearest = dist(t->pos, robot);
        target = i;
    }

    /* Found one: switch to driving toward it. */
    if (target >= 0) {
        state = GOTO;
        target_pos = tracks[target].pos;
        best_distance = INFINITY;
        best_time = target_since = now;
        printf("Object found at (%.1f, %.1f), %.2f m wide, %.1f m away. Driving to it.\n",
               target_pos.x, target_pos.y, tracks[target].width, nearest);
    }
}

/* Forget the current target and go back to searching. */
static void drop_target(const char *why)
{
    if (why) {
        printf("Leaving object at (%.1f, %.1f): %s.\n", target_pos.x, target_pos.y, why);
    }
    if (target >= 0)
        tracks[target].used = false;
    target = -1;
    state = SEARCH;
    have_explore_goal = false;
}

/* Drive to the chosen object and decide when it is reached or hopeless. */
static void go_to_target(double now)
{
    /* While it is still visible, refresh its position. */
    track_t *t = &tracks[target];
    if (now - t->last_seen < 0.5) {
        if (!t->confirmed) {
            drop_target("it is moving");
            return;
        }
        target_pos = t->pos;
    }

    /* Where it is, seen from the robot. */
    vec_t rel = to_robot(target_pos);
    float centre = hypotf(rel.x, rel.y);
    float bearing = atan2f(rel.y, rel.x);

    /* distance to its surface: the nearest hit close to where it should be */
    float surface = 1e9f;
    for (int i = 0; i < beams; i++)
        if (valid[i] && dist(hit[i], rel) < 0.7f)
            surface = fminf(surface, hypotf(hit[i].x, hit[i].y));

    /* Nothing detected there: drop it if we are close, else aim for its centre. */
    if (surface > 1e8f) {
        if (centre < 1.2f) {
            drop_target("nothing is there any more");
            return;
        }
        surface = centre;
    }

    /* Arrived: face it, record the visit, then pause for 2 s. */
    if (surface <= ARRIVE_DISTANCE) {
        if (fabsf(bearing) > 0.35f) {
            drive_at(target_pos, 0.0f); /* turn only */
            return;
        }
        mark_done(target_pos, INFINITY);
        printf("REACHED object %d at (%.1f, %.1f).\n", ++reached_count, target_pos.x, target_pos.y);
        drop_target(NULL);
        state = PAUSE;
        pause_until = now + 2.0;
        send_velocity(0.0f, 0.0f);
        return;
    }

    /* Far away: follow a route. Close to it: drive straight at it. */
    bool close = centre < TARGET_REACH + 0.1f, way = true;
    if (close)
        drive_at(target_pos, max_speed);
    else
        way = navigate(target_pos, TARGET_REACH, now);

    /* Is it working? What counts is the route left, not the straight line: going around a rack
     * leads away from the object at first. A much longer route means that a way turned out to
     * be closed, so start counting again. */
    float left = close ? surface : (way ? nav_left(robot) + TARGET_REACH : INFINITY);
    if (left < best_distance - 0.25f || (way && left > best_distance + 1.0f)) {
        best_distance = left;
        best_time = now;
    }
    if (now - best_time > (way ? GIVE_UP_TIME : 5.0) || now - target_since > TARGET_TIME) {
        mark_done(target_pos, now + RETRY_TIME);
        drop_target(way ? "cannot get closer, will try again later" : "no way there, will try again later");
    }
}

/* Called for every scan: this is the heartbeat of the robot. */
static void on_scan(const void *msgin)
{
    const sensor_msgs__msg__LaserScan *scan = msgin;
    if (!have_odom)
        return;
    double now = scan->header.stamp.sec + scan->header.stamp.nanosec * 1e-9;

    /* Convert the distances into points, marking which beams hit something. */
    beams = scan->ranges.size < MAX_BEAMS ? (int)scan->ranges.size : MAX_BEAMS;
    for (int i = 0; i < beams; i++) {
        float r = scan->ranges.data[i];
        float a = scan->angle_min + (float)i * scan->angle_increment;
        if (isnan(r))
            r = scan->range_max;
        if (r < scan->range_min) /* -inf: closer than the sensor can measure */
            r = scan->range_min;
        valid[i] = r < scan->range_max;
        range_of[i] = valid[i] ? r : scan->range_max;
        hit[i] = (vec_t){range_of[i] * cosf(a), range_of[i] * sinf(a)};
    }

    /* Keep the hits near enough to be touched soon, and draw the scan on the route grid. */
    nav_keep_near(max_speed * NAV_HORIZON + BODY_BACK + 0.6f, hit, valid, beams);
    nav_remember(robot, robot_yaw, hit, valid, beams, now);

    /* Count a visit to the cell the robot is in. */
    int cx = (int)clampf(robot.x + GRID / 2, 0, GRID - 1);
    int cy = (int)clampf(robot.y + GRID / 2, 0, GRID - 1);
    visits[cx][cy]++;

    /* Look for objects, then act according to the current state. */
    detect_objects(now);

    if (state == PAUSE) {
        if (now < pause_until) {
            send_velocity(0.0f, 0.0f);
            still_since = facing_since = now;
            return;
        }
        state = SEARCH;
    }
    if (escape(now))
        return;
    if (state == SEARCH)
        choose_target(now);
    if (state == GOTO)
        go_to_target(now);
    else
        explore(now);
}

/* The pose in the map: the correction applied to the odometry. */
static void update_pose(void)
{
    float c = cosf(correction_yaw), s = sinf(correction_yaw);
    robot = (vec_t){correction_pos.x + c * odom_pos.x - s * odom_pos.y,
                    correction_pos.y + s * odom_pos.x + c * odom_pos.y};
    robot_yaw = wrap(correction_yaw + odom_yaw);
}

/* Store position, heading (for a flat robot, the yaw comes from z and w) and speed. */
static void on_odom(const void *msgin)
{
    const nav_msgs__msg__Odometry *odom = msgin;
    odom_pos.x = (float)odom->pose.pose.position.x;
    odom_pos.y = (float)odom->pose.pose.position.y;
    odom_yaw = 2.0f * atan2f((float)odom->pose.pose.orientation.z,
                             (float)odom->pose.pose.orientation.w);
    moving_now.speed = (float)odom->twist.twist.linear.x;
    moving_now.turn = (float)odom->twist.twist.angular.z;
    update_pose();
    have_odom = true;
}

/* Keep only the map -> odom transform: SLAM's correction of the odometry. */
static void on_tf(const void *msgin)
{
    const tf2_msgs__msg__TFMessage *tf = msgin;
    for (size_t i = 0; i < tf->transforms.size; i++) {
        const geometry_msgs__msg__TransformStamped *t = &tf->transforms.data[i];
        if (strcmp(t->header.frame_id.data, "map") || strcmp(t->child_frame_id.data, "odom"))
            continue;
        vec_t before = robot;
        float yaw_before = robot_yaw;
        correction_pos.x = (float)t->transform.translation.x;
        correction_pos.y = (float)t->transform.translation.y;
        correction_yaw = 2.0f * atan2f((float)t->transform.rotation.z,
                                       (float)t->transform.rotation.w);
        update_pose();

        /* A big jump: what was drawn from the wrong place is useless. */
        if (have_odom && (dist(before, robot) > 0.2f || fabsf(wrap(robot_yaw - yaw_before)) > 0.1f)) {
            nav_clear();
            nav_path_length = 0;
        }
    }
}

/* Stop main() with a message if an rcl call fails. */
#define CHECK(call)                                                          \
    do {                                                                     \
        if ((call) != RCL_RET_OK) {                                          \
            fprintf(stderr, "%s:%d failed: %s\n", __FILE__, __LINE__,        \
                    rcl_get_error_string().str);                             \
            return 1;                                                        \
        }                                                                    \
    } while (0)

int main(int argc, char **argv)
{
    /* ROS handles, all empty until initialised below. */
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_subscription_t scan_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t odom_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t tf_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t speed_sub = rcl_get_zero_initialized_subscription();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    sensor_msgs__msg__LaserScan scan_msg;
    nav_msgs__msg__Odometry odom_msg;
    tf2_msgs__msg__TFMessage tf_msg;
    rmw_qos_profile_t tf_qos = rmw_qos_profile_default;
    tf_qos.depth = 100;

    /* Set up output and catch Ctrl+C. */
    setvbuf(stdout, NULL, _IOLBF, 0); /* show messages at once under ros2 launch */
    cmd_pub = rcl_get_zero_initialized_publisher();
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* Start ROS and create the node. */
    CHECK(rclc_support_init(&support, argc, (const char *const *)argv, &allocator));
    CHECK(rclc_node_init_default(&node, "object_seeker", "", &support));

    /* Publish /cmd_vel; listen to the LiDAR, the odometry and SLAM's correction. */
    CHECK(rclc_publisher_init_default(
        &cmd_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
    CHECK(rclc_subscription_init_default(
        &scan_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
        "/lidar/scan"));
    CHECK(rclc_subscription_init_default(
        &odom_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom"));
    CHECK(rclc_subscription_init(
        &tf_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage), "/tf", &tf_qos));

    /* Prepare the memory for incoming messages. */
    if (!sensor_msgs__msg__LaserScan__init(&scan_msg) || !nav_msgs__msg__Odometry__init(&odom_msg) ||
        !tf2_msgs__msg__TFMessage__init(&tf_msg))
        return 1;

    /* Register the callbacks: transforms, odometry, scan and speed limit. */
    CHECK(rclc_executor_init(&executor, &support.context, 4, &allocator));
    CHECK(rclc_executor_add_subscription(&executor, &tf_sub, &tf_msg, on_tf, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&executor, &odom_sub, &odom_msg, on_odom, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&executor, &scan_sub, &scan_msg, on_scan, ON_NEW_DATA));
    CHECK(speed_subscribe(&speed_sub, &node, &executor));

    /* Main loop: handle messages until asked to stop. */
    while (!stop_requested && rcl_context_is_valid(&support.context))
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));

    /* The drive keeps the last command, so stop the robot. */
    send_velocity(0.0f, 0.0f);

    /* Release everything. */
    CHECK(rclc_executor_fini(&executor));
    CHECK(rcl_subscription_fini(&scan_sub, &node));
    CHECK(rcl_subscription_fini(&odom_sub, &node));
    CHECK(rcl_subscription_fini(&tf_sub, &node));
    CHECK(rcl_subscription_fini(&speed_sub, &node));
    CHECK(rcl_publisher_fini(&cmd_pub, &node));
    CHECK(rcl_node_fini(&node));
    CHECK(rclc_support_fini(&support));
    sensor_msgs__msg__LaserScan__fini(&scan_msg);
    nav_msgs__msg__Odometry__fini(&odom_msg);
    tf2_msgs__msg__TFMessage__fini(&tf_msg);
    return 0;
}
