/* Explore the warehouse until the SLAM map is complete, avoiding obstacles.
 *
 * The goal is the nearest "frontier": free floor next to floor that is not mapped
 * yet. A breadth-first search on the map finds a way there, and the LiDAR steers
 * around whatever is in front, moving things included.
 *
 * With --follow (the game), it drives to the point published on /game/goal
 * instead. Walls and people move there, so it does not use the SLAM map but its
 * own memory of what the LiDAR sees, redrawn by every scan.
 */
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <geometry_msgs/msg/point.h>
#include <geometry_msgs/msg/pose_stamped.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/occupancy_grid.h>
#include <nav_msgs/msg/odometry.h>
#include <nav_msgs/msg/path.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <rosidl_runtime_c/string_functions.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <tf2_msgs/msg/tf_message.h>

#include "speed.h"

#define PI 3.14159265f

#define ROBOT_RADIUS 0.35f   /* paths keep this far from mapped obstacles, m */
#define LOOK_AHEAD 0.8f      /* steer to the path point this far away, m */
#define MIN_FRONTIER 12      /* smaller unknown edges are ignored, cells */
#define GOAL_REACHED 0.6f    /* m */
#define GIVE_UP_TIME 15.0    /* without getting closer, s */
#define OCCUPIED 50          /* map value from which a cell is an obstacle */

#define MAX_TURN 0.9f          /* rad/s */
#define HALF_WIDTH 0.32f       /* half width of the path that must be free, m */
#define TIGHT_HALF_WIDTH 0.27f /* used when nothing wider is free, m */

#define MAX_BEAMS 1440
#define MAX_SKIPPED 256
#define MAX_PATH_POINTS 400

/* the follow mode's own map */
#define MEMORY_CELL 0.1f    /* m */
#define MEMORY_WIDTH 220    /* cells: 22 m */
#define MEMORY_HEIGHT 160   /* cells: 16 m */
#define MEMORY_RANGE 6.0f   /* how far a scan redraws it, m */
#define TOO_CLOSE 0.45f     /* back away from anything this near, m */

/* A 2D point, in metres. */
typedef struct {
    float x, y;
} vec_t;

/* Stop flag and publishers (drive command, path shown in RViz). */
static volatile sig_atomic_t stop_requested = 0;
static rcl_publisher_t cmd_pub, path_pub;

/* latest scan, robot frame */
static vec_t hit[MAX_BEAMS];
static bool valid[MAX_BEAMS];
static int beams;

/* pose: odometry, and SLAM's correction of it (map -> odom) */
static vec_t odom_pos, correction_pos;
static float odom_yaw, correction_yaw;
static bool have_odom, have_correction;

/* the map, and the working arrays of the search (same size) */
static nav_msgs__msg__OccupancyGrid map_msg;
static bool have_map;
static uint8_t *blocked, *seen;
static int *parent, *queue, *cluster;
static size_t cells;

/* current goal and path, map frame */
static vec_t goal, path[MAX_PATH_POINTS];
static bool have_goal;
static int path_length;
static float best_distance;
static double best_time, next_plan, start_time;
static vec_t skipped[MAX_SKIPPED];
static int skipped_count, nothing_left;
static bool done;

static bool follow, have_wanted;
static vec_t wanted; /* follow mode: where to go, map frame */

/* Steering memory, and the path message that is reused for publishing. */
static float last_heading; /* map frame */
static double backup_until;
static nav_msgs__msg__Path path_msg;

/* Ctrl+C or a kill request: ask the main loop to finish. */
static void on_signal(int signum)
{
    (void)signum;
    stop_requested = 1;
}

/* Small maths helpers: angle kept in -pi..pi, value kept in lo..hi, distance. */
static float wrap(float a) { return atan2f(sinf(a), cosf(a)); }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float dist(vec_t a, vec_t b) { return hypotf(a.x - b.x, a.y - b.y); }

/* Robot pose in the map: the correction applied to the odometry pose. */
static vec_t robot_position(void)
{
    float c = cosf(correction_yaw), s = sinf(correction_yaw);
    return (vec_t){correction_pos.x + c * odom_pos.x - s * odom_pos.y,
                   correction_pos.y + s * odom_pos.x + c * odom_pos.y};
}

static float robot_yaw(void) { return wrap(correction_yaw + odom_yaw); }

/* ----------------------------------------------------------------- map cells */

/* Grid cell containing a point, or -1 if the point is off the map. */
static int cell_of(vec_t p)
{
    const nav_msgs__msg__MapMetaData *info = &map_msg.info;
    int x = (int)floorf((p.x - (float)info->origin.position.x) / info->resolution);
    int y = (int)floorf((p.y - (float)info->origin.position.y) / info->resolution);
    if (x < 0 || y < 0 || x >= (int)info->width || y >= (int)info->height)
        return -1;
    return y * (int)info->width + x;
}

/* The reverse: the point at the middle of a cell. */
static vec_t centre_of(int cell)
{
    const nav_msgs__msg__MapMetaData *info = &map_msg.info;
    int w = (int)info->width;
    return (vec_t){(float)info->origin.position.x + ((float)(cell % w) + 0.5f) * info->resolution,
                   (float)info->origin.position.y + ((float)(cell / w) + 0.5f) * info->resolution};
}

/* The map grows while exploring: enlarge the search arrays when needed. */
static bool resize(size_t n)
{
    if (n <= cells)
        return true;
    free(blocked);
    free(seen);
    free(parent);
    free(queue);
    free(cluster);
    blocked = malloc(n);
    seen = malloc(n);
    parent = malloc(n * sizeof(*parent));
    queue = malloc(n * sizeof(*queue));
    cluster = malloc(n * sizeof(*cluster));
    cells = blocked && seen && parent && queue && cluster ? n : 0;
    return cells != 0;
}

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

/* How many connected frontier cells contain `first` (stops counting at MIN_FRONTIER). */
static int frontier_size(int first)
{
    int w = (int)map_msg.info.width, h = (int)map_msg.info.height;
    int head = 0, count = 0;

    cluster[count++] = first;
    seen[first] = 2;
    while (head < count && count < MIN_FRONTIER) {
        int c = cluster[head++];
        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++) {
                int x = c % w + dx, y = c / w + dy;
                if (x < 0 || y < 0 || x >= w || y >= h)
                    continue;
                int n = y * w + x;
                if (seen[n] == 1 && is_frontier(n)) {
                    seen[n] = 2;
                    cluster[count++] = n;
                }
            }
    }
    return count;
}

/* Was a goal near here already visited or abandoned? */
static bool is_skipped(vec_t p)
{
    for (int i = 0; i < skipped_count; i++)
        if (dist(skipped[i], p) < 0.8f)
            return true;
    return false;
}

/* Add a goal to that list (the oldest entry is overwritten when full). */
static void skip(vec_t p)
{
    skipped[skipped_count % MAX_SKIPPED] = p;
    if (skipped_count < MAX_SKIPPED)
        skipped_count++;
    have_goal = false;
}

/* Is there still something unknown around this point? */
static bool unknown_near(vec_t p)
{
    float r = 0.4f, step = map_msg.info.resolution;
    for (float dy = -r; dy <= r; dy += step)
        for (float dx = -r; dx <= r; dx += step) {
            int c = cell_of((vec_t){p.x + dx, p.y + dy});
            if (c >= 0 && map_msg.data.data[c] < 0)
                return true;
        }
    return false;
}

/* ------------------------------------------------------------------ planning */

/* Publish the path so that RViz can draw it. */
static void publish_path(void)
{
    path_msg.poses.size = (size_t)path_length;
    for (int i = 0; i < path_length; i++) {
        geometry_msgs__msg__Pose *pose = &path_msg.poses.data[i].pose;
        pose->position.x = path[i].x;
        pose->position.y = path[i].y;
        pose->orientation.w = 1.0;
    }
    if (rcl_publish(&path_pub, &path_msg, NULL) != RCL_RET_OK)
        rcl_reset_error();
}

/* Search the map outward from the robot: choose a goal and the way to it. */
static void plan(double now)
{
    /* Read the map and locate the robot on it. */
    int w = (int)map_msg.info.width, h = (int)map_msg.info.height;
    size_t n = (size_t)w * (size_t)h;
    const int8_t *d = map_msg.data.data;
    vec_t robot = robot_position();
    int start = cell_of(robot);

    path_length = 0;
    if (start < 0 || map_msg.data.size < n || !resize(n))
        return;

    /* grow every obstacle by the robot's radius */
    int r = (int)ceilf(ROBOT_RADIUS / map_msg.info.resolution);
    memset(blocked, 0, n);
    for (int c = 0; c < (int)n; c++) {
        if (d[c] < OCCUPIED)
            continue;
        for (int dy = -r; dy <= r; dy++)
            for (int dx = -r; dx <= r; dx++) {
                int x = c % w + dx, y = c / w + dy;
                if (dx * dx + dy * dy <= r * r && x >= 0 && y >= 0 && x < w && y < h)
                    blocked[y * w + x] = 1;
            }
    }

    /* breadth-first search: `queue` ends up ordered from near to far */
    int head = 0, tail = 0;
    memset(seen, 0, n);
    queue[tail++] = start;
    seen[start] = 1;
    parent[start] = start;
    while (head < tail) {
        int c = queue[head++];
        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++) {
                int x = c % w + dx, y = c / w + dy;
                if (x < 0 || y < 0 || x >= w || y >= h)
                    continue;
                int next = y * w + x;
                if (seen[next] || d[next] >= OCCUPIED)
                    continue;
                /* close to the robot, allow leaving a blocked area */
                bool escaping = dist(centre_of(next), robot) < 0.5f;
                if (!escaping && (d[next] < 0 || blocked[next]))
                    continue;
                seen[next] = 1;
                parent[next] = c;
                queue[tail++] = next;
            }
    }

    /* Choose the goal among the cells the search could reach. */
    int target = -1;
    if (follow) { /* as near to the wanted point as the robot can get */
        float nearest = 1e9f;
        for (int i = 0; i < tail; i++) {
            float away = dist(centre_of(queue[i]), wanted);
            if (away < nearest) {
                nearest = away;
                target = queue[i];
            }
        }
        goal = centre_of(target);
    } else if (have_goal) { /* keep the goal while it can still teach something */
        int c = cell_of(goal);
        if (c >= 0 && seen[c] && unknown_near(goal))
            target = c;
        else
            have_goal = false;
    }
    for (int i = 0; i < tail && target < 0; i++) { /* else take the nearest frontier */
        int c = queue[i];
        if (seen[c] != 1 || !is_frontier(c) || frontier_size(c) < MIN_FRONTIER)
            continue;
        vec_t p = centre_of(c);
        if (dist(p, robot) < GOAL_REACHED || is_skipped(p))
            continue;
        target = c;
        goal = p;
        have_goal = true;
        best_distance = 1e9f;
        best_time = now;
    }
    if (target < 0)
        return;

    /* walk back from the goal to the robot */
    int length = 0;
    for (int c = target; c != start; c = parent[c])
        cluster[length++] = c;
    int stride = length / MAX_PATH_POINTS + 1;
    for (int i = length - 1; i >= 0 && path_length < MAX_PATH_POINTS; i -= stride)
        path[path_length++] = centre_of(cluster[i]);
    if (path_length > 0)
        path[path_length - 1] = goal;
}

/* ------------------------------------------------------------------ steering */

/* How far the robot can go in direction `heading` (robot frame) before it hits something. */
static float free_distance(float heading, float half_width)
{
    /* Rotate every hit so that `heading` becomes the x axis, then keep the nearest point lying
     * inside a corridor of the given half width. */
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

/* Publish one drive command: forward speed (m/s) and turn rate (rad/s). */
static void send_velocity(float linear, float angular)
{
    geometry_msgs__msg__Twist cmd = {0};
    cmd.linear.x = linear;
    cmd.angular.z = angular;
    if (rcl_publish(&cmd_pub, &cmd, NULL) != RCL_RET_OK)
        rcl_reset_error();
}

/* Drive toward `bearing` (robot frame angle), going around obstacles. */
static void steer(float bearing, float need, double now)
{
    /* Recovering from a dead end: reverse (if there is room) while turning. */
    if (now < backup_until) {
        float behind = free_distance(PI, TIGHT_HALF_WIDTH);
        send_velocity(behind > 0.55f ? -0.15f : 0.0f, 0.3f);
        return;
    }

    /* Try every heading, 5 degrees apart, and keep the clear one nearest to the goal. A second,
     * narrower pass is used only if the first finds nothing. */
    float previous = wrap(last_heading - robot_yaw());
    float best_cost = 1e9f, heading = 0.0f;
    bool found = false;

    for (int attempt = 0; attempt < 2 && !found; attempt++) {
        float width = attempt ? TIGHT_HALF_WIDTH : HALF_WIDTH;
        for (int deg = -180; deg < 180; deg += 5) {
            float h = (float)deg * PI / 180.0f;
            if (free_distance(h, width) < need)
                continue;
            float cost = fabsf(wrap(h - bearing)) + 0.3f * fabsf(wrap(h - previous));
            if (cost < best_cost) {
                best_cost = cost;
                heading = h;
                found = true;
            }
        }
    }

    /* No way out in any direction: start backing up. */
    if (!found) { /* boxed in */
        backup_until = now + 1.5;
        return;
    }
    last_heading = wrap(robot_yaw() + heading);

    /* Drive forward only when roughly facing the heading, slower near obstacles. */
    float speed = 0.0f;
    if (fabsf(heading) < 0.5f) {
        speed = clampf(0.7f * (free_distance(0.0f, TIGHT_HALF_WIDTH) - 0.3f), 0.0f, max_speed);
        speed *= 1.0f - fabsf(heading);
    }
    send_velocity(speed, clampf(1.8f * heading, -MAX_TURN, MAX_TURN));
}

/* ----------------------------------------------------------------- behaviour */

/* Surface of the cells whose content is known, in square metres. */
static float mapped_area(void)
{
    size_t known = 0;
    for (size_t i = 0; i < map_msg.data.size; i++)
        known += map_msg.data.data[i] >= 0;
    return (float)known * map_msg.info.resolution * map_msg.info.resolution;
}

/* Exploration behaviour, run on every scan. */
static void explore(double now)
{
    vec_t robot = robot_position();

    /* Finished: stay still. */
    if (done) {
        send_velocity(0.0f, 0.0f);
        return;
    }

    /* Replan once per second; after 5 plans with no goal, the map is complete. */
    if (now >= next_plan) {
        next_plan = now + 1.0;
        plan(now);
        publish_path();
        nothing_left = have_goal ? 0 : nothing_left + 1;
        if (nothing_left >= 5) {
            done = true;
            printf("MAP COMPLETE: %.0f m2 mapped in %.0f s.\n", mapped_area(), now - start_time);
        }
    }

    /* Nowhere to go yet: wait. */
    if (!have_goal || path_length == 0) {
        send_velocity(0.0f, 0.0f);
        return;
    }

    /* Goal reached, or no progress for too long: move on to another one. */
    float left = dist(goal, robot);
    if (left < GOAL_REACHED) {
        printf("Explored (%.1f, %.1f), %.0f m2 mapped so far.\n", goal.x, goal.y, mapped_area());
        skip(goal);
        next_plan = now;
        return;
    }
    if (left < best_distance - 0.3f) {
        best_distance = left;
        best_time = now;
    } else if (now - best_time > GIVE_UP_TIME) {
        printf("Cannot get closer to (%.1f, %.1f), going elsewhere.\n", goal.x, goal.y);
        skip(goal);
        next_plan = now;
        return;
    }

    /* Steer toward the first path point that is at least LOOK_AHEAD away. */
    vec_t next = goal;
    for (int i = 0; i < path_length; i++)
        if (dist(path[i], robot) >= LOOK_AHEAD) {
            next = path[i];
            break;
        }
    float bearing = wrap(atan2f(next.y - robot.y, next.x - robot.x) - robot_yaw());
    steer(bearing, clampf(dist(next, robot), 0.35f, 0.7f), now);
}

/* ---------------------------------------------------------------- follow mode */

/* Create the grid that follow mode draws itself (centred on the start). */
static bool make_memory(void)
{
    map_msg.info.resolution = MEMORY_CELL;
    map_msg.info.width = MEMORY_WIDTH;
    map_msg.info.height = MEMORY_HEIGHT;
    map_msg.info.origin.position.x = -0.5 * MEMORY_WIDTH * MEMORY_CELL;
    map_msg.info.origin.position.y = -0.5 * MEMORY_HEIGHT * MEMORY_CELL;
    if (!rosidl_runtime_c__int8__Sequence__init(&map_msg.data, MEMORY_WIDTH * MEMORY_HEIGHT))
        return false;
    memset(map_msg.data.data, 0, map_msg.data.size); /* all free until seen otherwise */
    have_map = true;
    return true;
}

/* Erase what the beams pass through, then draw what they end on. */
static void remember_scan(void)
{
    /* Robot pose used to place the hits on the grid. */
    vec_t robot = robot_position();
    float c = cosf(robot_yaw()), s = sinf(robot_yaw());

    /* Two passes: first clear along every beam, then mark every hit, so that one beam cannot
     * erase what another one saw. */
    for (int drawing = 0; drawing < 2; drawing++)
        for (int i = 0; i < beams; i++) {
            float r = hypotf(hit[i].x, hit[i].y);
            vec_t end = {robot.x + c * hit[i].x - s * hit[i].y,
                         robot.y + s * hit[i].x + c * hit[i].y};
            if (drawing) {
                int cell = valid[i] && r < MEMORY_RANGE ? cell_of(end) : -1;
                if (cell >= 0)
                    map_msg.data.data[cell] = 100;
                continue;
            }
            float reach = fminf(r, MEMORY_RANGE) - MEMORY_CELL;
            for (float d = 0.0f; d < reach; d += MEMORY_CELL) {
                int cell = cell_of((vec_t){robot.x + d / r * (end.x - robot.x),
                                           robot.y + d / r * (end.y - robot.y)});
                if (cell >= 0)
                    map_msg.data.data[cell] = 0;
            }
        }
}

/* Something is about to touch the front or the back: move straight away from it. */
static bool dodge(void)
{
    /* Find the closest point straight ahead or behind. */
    vec_t near = {0, 0};
    float nearest = TOO_CLOSE;
    for (int i = 0; i < beams; i++)
        if (valid[i] && fabsf(hit[i].y) < 0.3f && hypotf(hit[i].x, hit[i].y) < nearest) {
            nearest = hypotf(hit[i].x, hit[i].y);
            near = hit[i];
        }
    if (nearest >= TOO_CLOSE)
        return false;

    /* In front: reverse while turning away. Behind: move forward. */
    if (near.x > 0.0f && free_distance(PI, TIGHT_HALF_WIDTH) > 0.6f) {
        send_velocity(-0.3f, near.y > 0.0f ? -0.6f : 0.6f);
        return true;
    }
    if (near.x <= 0.0f && free_distance(0.0f, TIGHT_HALF_WIDTH) > 0.6f) {
        send_velocity(max_speed, 0.0f);
        return true;
    }
    return false;
}

/* Game behaviour, run on every scan. */
static void chase(double now)
{
    vec_t robot = robot_position();

    /* Update the grid, and replan about three times a second. */
    remember_scan();
    if (now >= next_plan) {
        next_plan = now + 0.3;
        plan(now);
        publish_path();
    }

    /* Safety first: get out of the way of anything very close. */
    if (dodge())
        return;

    /* Steer toward the path point LOOK_AHEAD away. */
    vec_t next = path_length > 0 ? goal : wanted;
    for (int i = 0; i < path_length; i++)
        if (dist(path[i], robot) >= LOOK_AHEAD) {
            next = path[i];
            break;
        }
    float bearing = wrap(atan2f(next.y - robot.y, next.x - robot.x) - robot_yaw());
    steer(bearing, clampf(dist(next, robot), 0.35f, 0.7f), now);
}

/* ----------------------------------------------------------------- callbacks */

/* Called for every scan: this is the heartbeat of the robot. */
static void on_scan(const void *msgin)
{
    const sensor_msgs__msg__LaserScan *scan = msgin;
    double now = scan->header.stamp.sec + scan->header.stamp.nanosec * 1e-9;

    /* Convert the distances into points in the robot frame. */
    beams = scan->ranges.size < MAX_BEAMS ? (int)scan->ranges.size : MAX_BEAMS;
    for (int i = 0; i < beams; i++) {
        float r = scan->ranges.data[i];
        float a = scan->angle_min + (float)i * scan->angle_increment;
        if (isnan(r))
            r = scan->range_max;
        if (r < scan->range_min) /* -inf: closer than the sensor can measure */
            r = scan->range_min;
        valid[i] = r < scan->range_max;
        hit[i] = (vec_t){r * cosf(a), r * sinf(a)};
    }

    /* Game mode only needs odometry and a point to reach. */
    if (follow) {
        if (have_odom && have_wanted)
            chase(now);
        return;
    }

    /* Exploring needs odometry, the SLAM correction and a map. */
    if (!have_odom || !have_correction || !have_map) {
        send_velocity(0.0f, 0.0f);
        return;
    }

    /* Note when exploring began, for the final report. */
    if (start_time == 0.0) {
        start_time = now;
        printf("Map received. Exploring.\n");
    }
    explore(now);
}

/* Store position and heading from wheel odometry. */
static void on_odom(const void *msgin)
{
    const nav_msgs__msg__Odometry *odom = msgin;
    odom_pos.x = (float)odom->pose.pose.position.x;
    odom_pos.y = (float)odom->pose.pose.position.y;
    odom_yaw = 2.0f * atan2f((float)odom->pose.pose.orientation.z,
                             (float)odom->pose.pose.orientation.w);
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
        correction_pos.x = (float)t->transform.translation.x;
        correction_pos.y = (float)t->transform.translation.y;
        correction_yaw = 2.0f * atan2f((float)t->transform.rotation.z,
                                       (float)t->transform.rotation.w);
        have_correction = true;
    }
}

/* A point to reach, sent by the game. */
static void on_goal(const void *msgin)
{
    const geometry_msgs__msg__Point *point = msgin;
    vec_t p = {(float)point->x, (float)point->y};
    if (!have_wanted || dist(p, wanted) > 0.1f)
        next_plan = 0.0; /* a new point: plan at once */
    wanted = p;
    have_wanted = true;
}

/* A new SLAM map arrived. */
static void on_map(const void *msgin)
{
    (void)msgin; /* the executor already wrote it into map_msg */
    have_map = true;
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
    /* ROS handles and message buffers, all empty until initialised below. */
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_subscription_t scan_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t odom_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t tf_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t map_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t goal_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t speed_sub = rcl_get_zero_initialized_subscription();
    geometry_msgs__msg__Point goal_msg;
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    sensor_msgs__msg__LaserScan scan_msg;
    nav_msgs__msg__Odometry odom_msg;
    tf2_msgs__msg__TFMessage tf_msg;

    /* the map is published once per update and kept for late subscribers */
    rmw_qos_profile_t map_qos = rmw_qos_profile_default;
    map_qos.depth = 1;
    map_qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    rmw_qos_profile_t tf_qos = rmw_qos_profile_default;
    tf_qos.depth = 100;

    /* Set up output, catch Ctrl+C and read the --follow option. */
    setvbuf(stdout, NULL, _IOLBF, 0); /* show messages at once under ros2 launch */
    cmd_pub = rcl_get_zero_initialized_publisher();
    path_pub = rcl_get_zero_initialized_publisher();
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    for (int i = 1; i < argc; i++)
        follow = follow || strcmp(argv[i], "--follow") == 0;

    /* Start ROS and create the node. */
    CHECK(rclc_support_init(&support, argc, (const char *const *)argv, &allocator));
    CHECK(rclc_node_init_default(&node, "explorer", "", &support));

    /* Outputs: drive command and path. */
    CHECK(rclc_publisher_init_default(
        &cmd_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
    CHECK(rclc_publisher_init_default(
        &path_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Path), "/explorer/path"));

    /* Inputs: scan, odometry, transforms, map and game goal. */
    CHECK(rclc_subscription_init_default(
        &scan_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
        "/lidar/scan"));
    CHECK(rclc_subscription_init_default(
        &odom_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom"));
    CHECK(rclc_subscription_init(
        &tf_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage), "/tf", &tf_qos));
    CHECK(rclc_subscription_init( /* follow mode draws its own map instead */
        &map_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, OccupancyGrid),
        follow ? "/unused_map" : "/map", &map_qos));
    CHECK(rclc_subscription_init_default(
        &goal_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Point), "/game/goal"));

    /* Prepare the memory for all messages. */
    if (!sensor_msgs__msg__LaserScan__init(&scan_msg) || !nav_msgs__msg__Odometry__init(&odom_msg) ||
        !tf2_msgs__msg__TFMessage__init(&tf_msg) || !nav_msgs__msg__OccupancyGrid__init(&map_msg) ||
        !nav_msgs__msg__Path__init(&path_msg) ||
        !geometry_msgs__msg__PoseStamped__Sequence__init(&path_msg.poses, MAX_PATH_POINTS) ||
        !rosidl_runtime_c__String__assign(&path_msg.header.frame_id, "map") ||
        !geometry_msgs__msg__Point__init(&goal_msg) || (follow && !make_memory()))
        return 1;

    /* Register the callbacks with the executor. */
    CHECK(rclc_executor_init(&executor, &support.context, 6, &allocator));
    CHECK(rclc_executor_add_subscription(&executor, &tf_sub, &tf_msg, on_tf, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&executor, &odom_sub, &odom_msg, on_odom, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&executor, &map_sub, &map_msg, on_map, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&executor, &scan_sub, &scan_msg, on_scan, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&executor, &goal_sub, &goal_msg, on_goal, ON_NEW_DATA));
    CHECK(speed_subscribe(&speed_sub, &node, &executor));
    printf(follow ? "Chasing the points of the game.\n"
                  : "Waiting for the SLAM map (needs slam:=true).\n");

    /* Main loop: handle messages until asked to stop. */
    while (!stop_requested && rcl_context_is_valid(&support.context))
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));

    send_velocity(0.0f, 0.0f); /* the drive keeps the last command, so stop it */

    /* Release the ROS objects, the messages and the search arrays. */
    CHECK(rclc_executor_fini(&executor));
    CHECK(rcl_subscription_fini(&scan_sub, &node));
    CHECK(rcl_subscription_fini(&odom_sub, &node));
    CHECK(rcl_subscription_fini(&tf_sub, &node));
    CHECK(rcl_subscription_fini(&map_sub, &node));
    CHECK(rcl_subscription_fini(&goal_sub, &node));
    CHECK(rcl_subscription_fini(&speed_sub, &node));
    CHECK(rcl_publisher_fini(&cmd_pub, &node));
    CHECK(rcl_publisher_fini(&path_pub, &node));
    CHECK(rcl_node_fini(&node));
    CHECK(rclc_support_fini(&support));
    sensor_msgs__msg__LaserScan__fini(&scan_msg);
    nav_msgs__msg__Odometry__fini(&odom_msg);
    tf2_msgs__msg__TFMessage__fini(&tf_msg);
    nav_msgs__msg__OccupancyGrid__fini(&map_msg);
    nav_msgs__msg__Path__fini(&path_msg);
    free(blocked);
    free(seen);
    free(parent);
    free(queue);
    free(cluster);
    return 0;
}
