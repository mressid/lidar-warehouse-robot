/*
 * Find free-standing objects with the LiDAR, drive to each one in turn and avoid
 * whatever is in the way. Only /lidar/scan and wheel odometry are used.
 *
 *   1. detect   - group scan points; keep small groups with open space around them
 *   2. track    - remember where each one is; ignore those that move (workers, cart)
 *   3. steer    - take the free heading closest to the direction of the target
 *   4. explore  - with no target in view, head for places not visited yet
 */
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/laser_scan.h>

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
#define HALF_WIDTH 0.32f     /* half width of the path that must be free, m */
#define TIGHT_HALF_WIDTH 0.27f
#define ARRIVE_DISTANCE 0.65f /* from the LiDAR to the object's surface, m */
#define GIVE_UP_TIME 20.0     /* without getting closer, s */

#define MAX_BEAMS 1440
#define MAX_TRACKS 64
#define MAX_DONE 128
#define GRID 26 /* 1 m cells, -13..13 m */

typedef struct { float x, y; } vec_t;

typedef struct {
    bool used, confirmed, moving;
    vec_t pos, ref;        /* odometry frame */
    float width;
    double first_seen, last_seen, ref_time;
} track_t;

static rcl_publisher_t cmd_pub;
static volatile sig_atomic_t stop_requested = 0;

static vec_t robot;       /* odometry frame */
static float robot_yaw;
static bool have_odom = false;

static float range_of[MAX_BEAMS];  /* per beam; range_max when nothing was hit */
static vec_t hit[MAX_BEAMS];       /* hit points, robot frame */
static bool valid[MAX_BEAMS];
static int beams;

static track_t tracks[MAX_TRACKS];
static vec_t done[MAX_DONE];       /* visited or given up */
static int done_count = 0, reached_count = 0;
static unsigned visits[GRID][GRID];

static enum { SEARCH, GOTO, PAUSE } state = SEARCH;
static int target = -1;
static vec_t target_pos;
static float best_distance;
static double best_time, pause_until, explore_until, backup_until;
static float explore_heading; /* odometry frame */
static float last_heading;    /* odometry frame */

static void on_signal(int signum)
{
    (void)signum;
    stop_requested = 1;
}

static float wrap(float a)
{
    return atan2f(sinf(a), cosf(a));
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float dist(vec_t a, vec_t b)
{
    return hypotf(a.x - b.x, a.y - b.y);
}

static vec_t to_odom(vec_t p)
{
    float c = cosf(robot_yaw), s = sinf(robot_yaw);
    return (vec_t){robot.x + c * p.x - s * p.y, robot.y + s * p.x + c * p.y};
}

static vec_t to_robot(vec_t p)
{
    float c = cosf(robot_yaw), s = sinf(robot_yaw);
    float dx = p.x - robot.x, dy = p.y - robot.y;
    return (vec_t){c * dx + s * dy, -s * dx + c * dy};
}

static bool already_done(vec_t p)
{
    for (int i = 0; i < done_count; i++)
        if (dist(done[i], p) < SAME_OBJECT)
            return true;
    return false;
}

static void mark_done(vec_t p)
{
    if (done_count < MAX_DONE)
        done[done_count++] = p;
}

/* ---------------------------------------------------------------- detection */

static void observe(vec_t p, float width, double now)
{
    int best = -1, empty = -1;
    float best_d = 0.6f;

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
    if (best < 0) {
        if (empty >= 0)
            tracks[empty] = (track_t){.used = true, .pos = p, .ref = p, .width = width,
                                      .first_seen = now, .last_seen = now, .ref_time = now};
        return;
    }
    track_t *t = &tracks[best];
    t->pos = p;
    t->width = width;
    t->last_seen = now;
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

static bool linked(int a, int b)
{
    return valid[a] && valid[b] && dist(hit[a], hit[b]) < GAP;
}

static void detect_objects(double now)
{
    int start = 0;
    while (start < beams && linked(start, (start + beams - 1) % beams))
        start++; /* begin at a break, so no group is cut at the end of the scan */
    if (start == beams)
        return;

    for (int k = 0; k < beams;) {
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

        float width = dist(hit[first], hit[last]);
        if (n < 3 || width < MIN_WIDTH || width > MAX_WIDTH)
            continue;
        /* a nearer neighbour means part of it is hidden, so its size is unknown */
        if (range_of[before] < range_of[first] + DEPTH_STEP ||
            range_of[after] < range_of[last] + DEPTH_STEP)
            continue;

        vec_t centre = {0, 0};
        for (int j = 0; j < n; j++) {
            centre.x += hit[(first + j) % beams].x / (float)n;
            centre.y += hit[(first + j) % beams].y / (float)n;
        }
        if (hypotf(centre.x, centre.y) > DETECT_RANGE)
            continue;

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
        if (alone)
            observe(to_odom(centre), width, now);
    }

    for (int i = 0; i < MAX_TRACKS; i++)
        if (tracks[i].used && i != target && now - tracks[i].last_seen > 1.5)
            tracks[i].used = false;
}

/* ----------------------------------------------------------------- steering */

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

static void send_velocity(float linear, float angular)
{
    geometry_msgs__msg__Twist cmd = {0};
    cmd.linear.x = linear;
    cmd.angular.z = angular;
    if (rcl_publish(&cmd_pub, &cmd, NULL) != RCL_RET_OK)
        rcl_reset_error();
}

/* Drive toward `goal` (robot frame angle), going around obstacles. */
static void steer(float goal, float need, double now)
{
    if (now < backup_until) {
        float behind = free_distance(PI, TIGHT_HALF_WIDTH);
        send_velocity(behind > 0.55f ? -0.15f : 0.0f, 0.3f);
        return;
    }

    float previous = wrap(last_heading - robot_yaw);
    float best_cost = 1e9f, heading = 0.0f, width = HALF_WIDTH;
    bool found = false;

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

    float turn = clampf(1.8f * heading, -MAX_TURN, MAX_TURN);
    float speed = 0.0f;
    if (fabsf(heading) < 0.5f) {
        speed = clampf(0.7f * (free_distance(0.0f, TIGHT_HALF_WIDTH) - 0.3f), 0.0f, max_speed);
        speed *= 1.0f - fabsf(heading);
    }
    send_velocity(speed, turn);
}

/* Pick a direction that is open and leads where the robot has been least. */
static void explore(double now)
{
    bool blocked = free_distance(wrap(explore_heading - robot_yaw), HALF_WIDTH) < 0.8f;

    if (now >= explore_until || blocked) {
        float best_cost = 1e9f;
        for (int deg = -180; deg < 180; deg += 15) {
            float h = (float)deg * PI / 180.0f;
            float free = free_distance(h, HALF_WIDTH);
            if (free < 1.2f)
                continue;
            float seen = 0.0f;
            for (float d = 1.0f; d <= fminf(free, 5.0f); d += 1.0f) {
                vec_t p = to_odom((vec_t){d * cosf(h), d * sinf(h)});
                int cx = (int)clampf(p.x + GRID / 2, 0, GRID - 1);
                int cy = (int)clampf(p.y + GRID / 2, 0, GRID - 1);
                seen += logf(1.0f + (float)visits[cx][cy]) / d;
            }
            float cost = seen + 0.5f * fabsf(h) - 0.3f * fminf(free, 5.0f) +
                         0.3f * (float)(rand() % 100) / 100.0f;
            if (cost < best_cost) {
                best_cost = cost;
                explore_heading = wrap(robot_yaw + h);
            }
        }
        explore_until = now + 4.0;
    }
    steer(wrap(explore_heading - robot_yaw), 0.8f, now);
}

/* ----------------------------------------------------------------- behaviour */

static void choose_target(double now)
{
    float nearest = 1e9f;
    for (int i = 0; i < MAX_TRACKS; i++) {
        track_t *t = &tracks[i];
        if (!t->used || !t->confirmed || already_done(t->pos) || dist(t->pos, robot) >= nearest)
            continue;
        nearest = dist(t->pos, robot);
        target = i;
    }
    if (target >= 0) {
        state = GOTO;
        target_pos = tracks[target].pos;
        best_distance = nearest;
        best_time = now;
        printf("Object found at (%.1f, %.1f), %.2f m wide, %.1f m away. Driving to it.\n",
               target_pos.x, target_pos.y, tracks[target].width, nearest);
    }
}

static void drop_target(const char *why)
{
    if (why) {
        printf("Leaving object at (%.1f, %.1f): %s.\n", target_pos.x, target_pos.y, why);
    }
    if (target >= 0)
        tracks[target].used = false;
    target = -1;
    state = SEARCH;
    explore_until = 0;
}

static void go_to_target(double now)
{
    track_t *t = &tracks[target];
    if (now - t->last_seen < 0.5) {
        if (!t->confirmed) {
            drop_target("it is moving");
            return;
        }
        target_pos = t->pos;
    }

    vec_t rel = to_robot(target_pos);
    float centre = hypotf(rel.x, rel.y);
    float bearing = atan2f(rel.y, rel.x);

    /* distance to its surface: the nearest hit close to where it should be */
    float surface = 1e9f;
    for (int i = 0; i < beams; i++)
        if (valid[i] && dist(hit[i], rel) < 0.7f)
            surface = fminf(surface, hypotf(hit[i].x, hit[i].y));

    if (surface > 1e8f) {
        if (centre < 1.2f) {
            drop_target("nothing is there any more");
            return;
        }
        surface = centre;
    }

    if (surface <= ARRIVE_DISTANCE) {
        if (fabsf(bearing) > 0.35f) {
            send_velocity(0.0f, clampf(1.8f * bearing, -MAX_TURN, MAX_TURN));
            return;
        }
        mark_done(target_pos);
        printf("REACHED object %d at (%.1f, %.1f).\n", ++reached_count, target_pos.x, target_pos.y);
        drop_target(NULL);
        state = PAUSE;
        pause_until = now + 2.0;
        send_velocity(0.0f, 0.0f);
        return;
    }

    if (surface < best_distance - 0.25f) {
        best_distance = surface;
        best_time = now;
    } else if (now - best_time > GIVE_UP_TIME) {
        mark_done(target_pos);
        drop_target("cannot get closer");
        return;
    }
    steer(bearing, clampf(surface - 0.3f, 0.35f, 1.0f), now);
}

static void on_scan(const void *msgin)
{
    const sensor_msgs__msg__LaserScan *scan = msgin;
    if (!have_odom)
        return;
    double now = scan->header.stamp.sec + scan->header.stamp.nanosec * 1e-9;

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

    int cx = (int)clampf(robot.x + GRID / 2, 0, GRID - 1);
    int cy = (int)clampf(robot.y + GRID / 2, 0, GRID - 1);
    visits[cx][cy]++;

    detect_objects(now);

    if (state == PAUSE) {
        if (now < pause_until) {
            send_velocity(0.0f, 0.0f);
            return;
        }
        state = SEARCH;
    }
    if (state == SEARCH)
        choose_target(now);
    if (state == GOTO)
        go_to_target(now);
    else
        explore(now);
}

static void on_odom(const void *msgin)
{
    const nav_msgs__msg__Odometry *odom = msgin;
    robot.x = (float)odom->pose.pose.position.x;
    robot.y = (float)odom->pose.pose.position.y;
    robot_yaw = 2.0f * atan2f((float)odom->pose.pose.orientation.z,
                              (float)odom->pose.pose.orientation.w);
    have_odom = true;
}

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
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_subscription_t scan_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t odom_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t speed_sub = rcl_get_zero_initialized_subscription();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    sensor_msgs__msg__LaserScan scan_msg;
    nav_msgs__msg__Odometry odom_msg;

    setvbuf(stdout, NULL, _IOLBF, 0); /* show messages at once under ros2 launch */
    cmd_pub = rcl_get_zero_initialized_publisher();
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    CHECK(rclc_support_init(&support, argc, (const char *const *)argv, &allocator));
    CHECK(rclc_node_init_default(&node, "object_seeker", "", &support));
    CHECK(rclc_publisher_init_default(
        &cmd_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
    CHECK(rclc_subscription_init_default(
        &scan_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
        "/lidar/scan"));
    CHECK(rclc_subscription_init_default(
        &odom_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom"));
    if (!sensor_msgs__msg__LaserScan__init(&scan_msg) || !nav_msgs__msg__Odometry__init(&odom_msg))
        return 1;
    CHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
    CHECK(rclc_executor_add_subscription(&executor, &odom_sub, &odom_msg, on_odom, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&executor, &scan_sub, &scan_msg, on_scan, ON_NEW_DATA));
    CHECK(speed_subscribe(&speed_sub, &node, &executor));

    while (!stop_requested && rcl_context_is_valid(&support.context))
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));

    send_velocity(0.0f, 0.0f);

    CHECK(rclc_executor_fini(&executor));
    CHECK(rcl_subscription_fini(&scan_sub, &node));
    CHECK(rcl_subscription_fini(&odom_sub, &node));
    CHECK(rcl_subscription_fini(&speed_sub, &node));
    CHECK(rcl_publisher_fini(&cmd_pub, &node));
    CHECK(rcl_node_fini(&node));
    CHECK(rclc_support_fini(&support));
    sensor_msgs__msg__LaserScan__fini(&scan_msg);
    nav_msgs__msg__Odometry__fini(&odom_msg);
    return 0;
}
