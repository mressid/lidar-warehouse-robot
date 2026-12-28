/* A Snake-like game for the robot.
 *
 * A point appears at a random place and the robot drives to it. Sliding walls and
 * walking people are in the way; touching one costs a life. The more points, the
 * more of them appear. This node is the referee: it moves the pieces, checks for
 * hits with the simulator's exact positions, and keeps the score.
 */
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include <geometry_msgs/msg/point.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <ros_gz_interfaces/msg/entity.h>
#include <ros_gz_interfaces/srv/set_entity_pose.h>
#include <rosidl_runtime_c/string_functions.h>

#define PI 3.14159265

/* how many pieces, and the rules */
#define WALLS 4
#define PEOPLE 5
#define MOVERS (WALLS + PEOPLE)
#define START_WALLS 2
#define START_PEOPLE 2
#define POINTS_PER_PIECE 3 /* a new wall or person every this many points */
#define LIVES 3

/* speeds and sizes of the pieces */
#define WALL_SPEED 0.2    /* m/s */
#define PERSON_SPEED 0.3  /* m/s */
#define WALL_HALF_LONG 0.7
#define WALL_HALF_THIN 0.075
#define PERSON_RADIUS 0.22
#define COLLECT_DISTANCE 0.45 /* m */
#define POINT_TIMEOUT 90.0    /* move a point nobody reaches, s */

/* A point, and a rectangle given by its centre and half sizes. */
typedef struct {
    double x, y;
} vec_t;

/* One wall or person: where it is, where it is going and its ROS connections. */
typedef struct {
    double cx, cy, hx, hy; /* centre and half sizes */
} rect_t;

/* Where nothing may be put: the racks and props of the warehouse world, and the
 * lanes of its two workers and cart. */
static const rect_t fixed[] = {
    {-3.6, -4.6, 2.3, 0.45}, {-3.6, -2.2, 2.3, 0.45}, {-3.6, 2.2, 2.3, 0.45}, {-3.6, 4.6, 2.3, 0.45},
    {3.6, -4.6, 2.3, 0.45},  {3.6, -2.2, 2.3, 0.45},  {3.6, 2.2, 2.3, 0.45},  {3.6, 4.6, 2.3, 0.45},
    {-6.5, -1.95, 0.1, 0.1}, {-6.5, 1.95, 0.1, 0.1},  {6.5, -1.95, 0.1, 0.1}, {6.5, 1.95, 0.1, 0.1},
    {8.4, 3.0, 0.65, 0.55},  {8.6, 4.4, 0.65, 0.55},  {-8.2, -4.6, 0.7, 0.65}, {-8.4, 4.8, 0.5, 0.65},
    {8.2, 6.2, 1.1, 0.35},   {7.9, -4.6, 1.6, 1.3},   {0.0, 5.6, 0.35, 0.35},  {0.0, -5.6, 0.35, 0.35},
    {-9.7, 0.0, 0.3, 0.5},
};
static const double lanes[] = {-1.0, 1.0, 3.4};

typedef struct {
    char name[16];
    bool wall, active;
    bool along_x;    /* walls: direction they slide */
    double heading;  /* world direction of travel, rad */
    vec_t pos;
    double yaw;      /* measured */
    bool have_odom;
    double settled;  /* ignore odometry and hits until then: just teleported */
    double turn_at;  /* when to change direction */
    rcl_publisher_t cmd_pub;
    rcl_subscription_t odom_sub;
    nav_msgs__msg__Odometry odom;
} mover_t;

/* ROS objects and the state of all pieces. */
static volatile sig_atomic_t stop_requested = 0;
static mover_t movers[MOVERS];
static rcl_publisher_t goal_pub;
static rcl_client_t pose_client;
static rcl_node_t node;

/* The robot and the point it must reach. */
static vec_t robot, point;

/* Moves waiting to be sent, one per piece and one for the point. Gazebo drops
 * requests that arrive all at once, so the next goes when the last is answered. */
static struct {
    bool waiting;
    vec_t p;
    double z, yaw;
} moves[MOVERS + 1];

/* Progress of the game: pending request, clock, score and lives. */
static bool request_open;
static double request_sent;
static double robot_yaw, now, point_since, next_tick, next_marker;
static bool have_robot, started;
static int score, best, lives = LIVES, active_walls, active_people;

/* Ctrl+C or a kill request: ask the main loop to finish. */
static void on_signal(int signum)
{
    (void)signum;
    stop_requested = 1;
}

/* Small maths helpers: random number, distance, yaw from a quaternion. */
static double uniform(double lo, double hi) { return lo + (hi - lo) * rand() / RAND_MAX; }
static double dist(vec_t a, vec_t b) { return hypot(a.x - b.x, a.y - b.y); }
static double yaw_of(const geometry_msgs__msg__Quaternion *q) { return 2.0 * atan2(q->z, q->w); }

/* ------------------------------------------------------------------ geometry */

/* Is a box of half sizes (hx, hy) at p clear of the walls, racks and props? */
static bool clear_of_world(vec_t p, double hx, double hy, double margin)
{
    /* Inside the outer walls? */
    if (fabs(p.x) + hx + margin > 9.9 || fabs(p.y) + hy + margin > 6.9)
        return false;

    /* And not overlapping any rack or prop? */
    for (size_t i = 0; i < sizeof(fixed) / sizeof(fixed[0]); i++)
        if (fabs(p.x - fixed[i].cx) < fixed[i].hx + hx + margin &&
            fabs(p.y - fixed[i].cy) < fixed[i].hy + hy + margin)
            return false;
    return true;
}

/* Is the point in one of the lanes used by the workers and the cart? */
static bool on_lane(vec_t p, double reach)
{
    for (size_t i = 0; i < sizeof(lanes) / sizeof(lanes[0]); i++)
        if (fabs(p.x) < 5.6 && fabs(p.y - lanes[i]) < reach)
            return true;
    return false;
}

/* Footprint of a piece; a wall depends on the direction it slides. */
static void half_sizes(const mover_t *m, double *hx, double *hy)
{
    if (!m->wall) {
        *hx = *hy = PERSON_RADIUS;
        return;
    }
    *hx = m->along_x ? WALL_HALF_THIN : WALL_HALF_LONG;
    *hy = m->along_x ? WALL_HALF_LONG : WALL_HALF_THIN;
}

/* A point of the world seen from the robot. */
static vec_t from_robot(vec_t p)
{
    double c = cos(robot_yaw), s = sin(robot_yaw), dx = p.x - robot.x, dy = p.y - robot.y;
    return (vec_t){c * dx + s * dy, -s * dx + c * dy};
}

/* Distance to the robot's outline (x -0.33..0.17, y -0.225..0.225). */
static double to_body(vec_t p)
{
    /* How far the point lies outside the robot rectangle, on each axis. */
    vec_t q = from_robot(p);
    double dx = fmax(fmax(-0.33 - q.x, q.x - 0.17), 0.0);
    double dy = fmax(fabs(q.y) - 0.225, 0.0);
    return hypot(dx, dy);
}

/* Does this piece hit the robot? */
static bool touches(const mover_t *m)
{
    /* A person is a circle. */
    if (!m->wall)
        return to_body(m->pos) < PERSON_RADIUS + 0.02;

    /* A wall is a thin box: test points spread all over it. */
    double hx, hy;
    half_sizes(m, &hx, &hy);
    for (double x = -hx; x <= hx + 1e-6; x += 2 * hx / ceil(2 * hx / 0.07))
        for (double y = -hy; y <= hy + 1e-6; y += 2 * hy / ceil(2 * hy / 0.07))
            if (to_body((vec_t){m->pos.x + x, m->pos.y + y}) < 0.02)
                return true;
    return false;
}

/* ------------------------------------------------------------------ teleport */

/* Index MOVERS stands for the green point. */
static const char *piece_name(int i) { return i < MOVERS ? movers[i].name : "point"; }

static void send_next_move(void)
{
    /* Wait for the previous reply (but no longer than 1 s). */
    if (request_open && now - request_sent < 1.0)
        return;

    /* Find the next piece waiting to be moved. */
    int i = 0;
    while (i <= MOVERS && !moves[i].waiting)
        i++;
    if (i > MOVERS)
        return;

    /* Build the request: which model, and its new position and heading. */
    ros_gz_interfaces__srv__SetEntityPose_Request request;
    int64_t sequence;
    if (!ros_gz_interfaces__srv__SetEntityPose_Request__init(&request))
        return;
    rosidl_runtime_c__String__assign(&request.entity.name, piece_name(i));
    request.entity.id = 0; /* not set by __init, and Gazebo trusts it over the name */
    request.entity.type = ros_gz_interfaces__msg__Entity__MODEL;
    request.pose.position.x = moves[i].p.x;
    request.pose.position.y = moves[i].p.y;
    request.pose.position.z = moves[i].z;
    request.pose.orientation.z = sin(moves[i].yaw / 2);
    request.pose.orientation.w = cos(moves[i].yaw / 2);

    /* Send it; after a move, ignore that piece for a second. */
    if (rcl_send_request(&pose_client, &request, &sequence) != RCL_RET_OK) {
        rcl_reset_error();
    } else {
        moves[i].waiting = false;
        request_open = true;
        request_sent = now;
        if (i < MOVERS)
            movers[i].settled = now + 1.0;
    }
    ros_gz_interfaces__srv__SetEntityPose_Request__fini(&request);
}

/* Queue a move; send_next_move() does the actual request. */
static void set_pose(int i, vec_t p, double z, double yaw)
{
    moves[i].waiting = true;
    moves[i].p = p;
    moves[i].z = z;
    moves[i].yaw = yaw;
}

/* Gazebo answered: send the next queued move. */
static void on_pose_reply(const void *msgin)
{
    const ros_gz_interfaces__srv__SetEntityPose_Response *reply = msgin;
    if (!reply->success)
        fprintf(stderr, "Gazebo could not move a piece.\n");
    request_open = false;
    send_next_move();
}

/* Drive a piece, in the piece's own frame. */
static void send_velocity(mover_t *m, double forward, double sideways, double turn)
{
    geometry_msgs__msg__Twist cmd = {0};
    cmd.linear.x = forward;
    cmd.linear.y = sideways;
    cmd.angular.z = turn;
    if (rcl_publish(&m->cmd_pub, &cmd, NULL) != RCL_RET_OK)
        rcl_reset_error();
}

/* ------------------------------------------------------------------- placing */

/* Put a wall or person somewhere new, often between the robot and its point. */
static void appear(mover_t *m)
{
    /* Try random places until one is allowed. */
    for (int attempt = 0; attempt < 60; attempt++) {
        /* Half of the early attempts aim between the robot and its point, to be in the way. */
        vec_t p;
        m->along_x = rand() % 2;
        if (attempt < 20 && rand() % 2) {
            double t = uniform(0.3, 0.8);
            p = (vec_t){robot.x + t * (point.x - robot.x) + uniform(-0.6, 0.6),
                        robot.y + t * (point.y - robot.y) + uniform(-0.6, 0.6)};
        } else {
            p = (vec_t){uniform(-9, 9), uniform(-6.3, 6.3)};
        }

        /* Reject places that are blocked or unfair (too close to the robot or point). */
        double hx, hy;
        half_sizes(m, &hx, &hy);
        if (!clear_of_world(p, hx, hy, 0.15) || on_lane(p, hy + 0.4) || dist(p, robot) < 2.0 ||
            dist(p, point) < 1.3)
            continue;

        /* Accepted: give it a direction and teleport it there. */
        m->pos = p;
        m->heading = m->wall ? (m->along_x ? 0.0 : PI / 2) + (rand() % 2 ? PI : 0.0)
                             : uniform(-PI, PI);
        m->settled = now + 1.0;
        m->turn_at = now + uniform(4, 10);
        m->active = true;
        /* a wall's long side lies along y; turn it to slide along y */
        set_pose((int)(m - movers), p, 0.01, m->wall && !m->along_x ? PI / 2 : 0.0);
        return;
    }
}

/* Take a piece off the floor and stop it. */
static void park(int i)
{
    movers[i].active = false;
    movers[i].settled = now + 1.0;
    send_velocity(&movers[i], 0, 0, 0);
    set_pose(i, (vec_t){-8.0 + 2.0 * i, -12.0}, 0.01, 0.0);
}

/* Choose a free place at least 4 m from the robot. */
static void new_point(void)
{
    for (int attempt = 0; attempt < 200; attempt++) {
        vec_t p = {uniform(-8.8, 8.8), uniform(-6.2, 6.2)};
        if (!clear_of_world(p, 0.0, 0.0, 0.55) || dist(p, robot) < 4.0)
            continue;
        point = p;
        point_since = now;
        next_marker = 0;
        return;
    }
}

/* Add one more obstacle, alternating between walls and people. */
static void add_piece(void)
{
    bool wall = active_walls <= active_people && active_walls < WALLS;
    if (!wall && active_people >= PEOPLE)
        wall = true;
    int i = wall ? active_walls : WALLS + active_people;
    if ((wall && active_walls >= WALLS) || (!wall && active_people >= PEOPLE))
        return;
    appear(&movers[i]);
    if (movers[i].active)
        *(wall ? &active_walls : &active_people) += 1;
}

/* Reset score and pieces, then place the starting obstacles. */
static void new_game(void)
{
    score = 0;
    lives = LIVES;
    for (int i = 0; i < MOVERS; i++)
        park(i);
    active_walls = active_people = 0;
    new_point();
    for (int i = 0; i < START_WALLS + START_PEOPLE; i++)
        add_piece();
    printf("NEW GAME: %d walls, %d people, %d lives.\n", active_walls, active_people, lives);
}

/* -------------------------------------------------------------------- moving */

static void move(mover_t *m)
{
    /* Speed of this piece, and the spot just ahead of it. */
    double speed = m->wall ? WALL_SPEED : PERSON_SPEED, hx, hy;
    half_sizes(m, &hx, &hy);
    vec_t ahead = {m->pos.x + 0.4 * cos(m->heading), m->pos.y + 0.4 * sin(m->heading)};

    /* Turn when the way is blocked, or now and then: a wall reverses, a person picks a new
     * direction. */
    if (!clear_of_world(ahead, hx, hy, 0.05) || on_lane(ahead, hy + 0.3)) {
        m->heading += m->wall ? PI : uniform(PI / 2, 3 * PI / 2);
    } else if (now >= m->turn_at) {
        m->heading += m->wall ? PI : uniform(-PI / 2, PI / 2);
        m->turn_at = now + uniform(4, 10);
    }

    /* wanted velocity in the world, turned into the piece's own frame */
    double vx = speed * cos(m->heading), vy = speed * sin(m->heading);
    double c = cos(m->yaw), s = sin(m->yaw);
    double wanted_yaw = m->wall && !m->along_x ? PI / 2 : 0.0;
    double turn = atan2(sin(wanted_yaw - m->yaw), cos(wanted_yaw - m->yaw));
    send_velocity(m, c * vx + s * vy, -s * vx + c * vy, fmax(-1.0, fmin(1.0, 2.0 * turn)));
}

/* ------------------------------------------------------------------- referee */

/* The referee, called ten times a second. */
static void tick(void)
{
    /* Start only once every piece exists and Gazebo accepts moves. */
    if (!started) {
        bool ready = false;
        for (int i = 0; i < MOVERS; i++)
            if (!movers[i].have_odom)
                return; /* still being created */
        if (rcl_service_server_is_available(&node, &pose_client, &ready) != RCL_RET_OK || !ready) {
            rcl_reset_error();
            return;
        }
        started = true;
        new_game();
        return;
    }

    /* Move the active pieces and check each one for a hit. */
    for (int i = 0; i < MOVERS; i++) {
        mover_t *m = &movers[i];
        if (!m->active || moves[i].waiting) /* not on the floor yet */
            continue;
        move(m);
        if (now >= m->settled && touches(m)) {
            lives--;
            printf("OUCH! Hit by %s. Lives left: %d.\n", m->name, lives);
            if (lives <= 0) {
                best = score > best ? score : best;
                printf("GAME OVER: score %d (best %d).\n", score, best);
                new_game();
                return;
            }
            appear(m); /* move it out of the way */
        }
    }

    /* Point collected: score, maybe add an obstacle, shuffle one. Or move a point nobody has
     * reached for too long. */
    if (dist(robot, point) < COLLECT_DISTANCE) {
        score++;
        best = score > best ? score : best;
        printf("+1 POINT! Score %d, lives %d, %d walls, %d people.\n", score, lives, active_walls,
               active_people);
        new_point();
        if (score % POINTS_PER_PIECE == 0)
            add_piece();
        /* one piece vanishes and appears somewhere else */
        int i = rand() % MOVERS;
        if (movers[i].active)
            appear(&movers[i]);
    } else if (now - point_since > POINT_TIMEOUT) {
        printf("Nobody reached the point at (%.1f, %.1f); moving it.\n", point.x, point.y);
        new_point();
    }

    /* Tell the driver where to go. */
    geometry_msgs__msg__Point goal = {point.x, point.y, 0.0};
    if (rcl_publish(&goal_pub, &goal, NULL) != RCL_RET_OK)
        rcl_reset_error();

    /* Show the green point at that place. */
    if (now >= next_marker) { /* repeated in case a request is lost */
        next_marker = now + 2.0;
        set_pose(MOVERS, point, 0.0, 0.0);
    }
}

/* ----------------------------------------------------------------- callbacks */

/* Exact robot pose; its time stamps also serve as the game clock. */
static void on_robot(const void *msgin)
{
    const nav_msgs__msg__Odometry *odom = msgin;
    robot = (vec_t){odom->pose.pose.position.x, odom->pose.pose.position.y};
    robot_yaw = yaw_of(&odom->pose.pose.orientation);
    now = odom->header.stamp.sec + odom->header.stamp.nanosec * 1e-9;
    have_robot = true;
    if (now >= next_tick) {
        next_tick = now + 0.1;
        tick();
        send_next_move();
    }
}

/* A piece reports its position. */
static void on_mover(const void *msgin, void *context)
{
    const nav_msgs__msg__Odometry *odom = msgin;
    mover_t *m = context;
    m->have_odom = true;
    if (moves[m - movers].waiting || now < m->settled - 0.5) /* may still be from before the teleport */
        return;
    m->pos = (vec_t){odom->pose.pose.position.x, odom->pose.pose.position.y};
    m->yaw = yaw_of(&odom->pose.pose.orientation);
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
    rcl_subscription_t robot_sub = rcl_get_zero_initialized_subscription();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    nav_msgs__msg__Odometry robot_odom;
    ros_gz_interfaces__srv__SetEntityPose_Response reply;
    char topic[64];

    /* Set up output, random numbers and Ctrl+C. */
    setvbuf(stdout, NULL, _IOLBF, 0); /* show messages at once under ros2 launch */
    srand((unsigned)time(NULL));
    node = rcl_get_zero_initialized_node();
    goal_pub = rcl_get_zero_initialized_publisher();
    pose_client = rcl_get_zero_initialized_client();
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* Start ROS; publish the goal and prepare the client that moves models in Gazebo. */
    CHECK(rclc_support_init(&support, argc, (const char *const *)argv, &allocator));
    CHECK(rclc_node_init_default(&node, "game", "", &support));
    CHECK(rclc_publisher_init_default(
        &goal_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Point), "/game/goal"));
    CHECK(rclc_client_init_default(&pose_client, &node,
                                   ROSIDL_GET_SRV_TYPE_SUPPORT(ros_gz_interfaces, srv, SetEntityPose),
                                   "/world/warehouse/set_pose"));

    /* Listen to the robot's position and to the service replies. */
    if (!nav_msgs__msg__Odometry__init(&robot_odom) ||
        !ros_gz_interfaces__srv__SetEntityPose_Response__init(&reply))
        return 1;
    CHECK(rclc_executor_init(&executor, &support.context, MOVERS + 2, &allocator));
    CHECK(rclc_subscription_init_default(
        &robot_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        "/ground_truth/odom"));
    CHECK(rclc_executor_add_subscription(&executor, &robot_sub, &robot_odom, on_robot,
                                         ON_NEW_DATA));
    CHECK(rclc_executor_add_client(&executor, &pose_client, &reply, on_pose_reply));

    /* For each piece: its name, a speed publisher and a position subscription. */
    for (int i = 0; i < MOVERS; i++) {
        mover_t *m = &movers[i];
        m->wall = i < WALLS;
        snprintf(m->name, sizeof(m->name), m->wall ? "wall_%d" : "person_%d",
                 m->wall ? i + 1 : i - WALLS + 1);
        m->cmd_pub = rcl_get_zero_initialized_publisher();
        m->odom_sub = rcl_get_zero_initialized_subscription();
        if (!nav_msgs__msg__Odometry__init(&m->odom))
            return 1;
        snprintf(topic, sizeof(topic), "/model/%s/cmd_vel", m->name);
        CHECK(rclc_publisher_init_default(
            &m->cmd_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), topic));
        snprintf(topic, sizeof(topic), "/model/%s/odometry", m->name);
        CHECK(rclc_subscription_init_default(
            &m->odom_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), topic));
        CHECK(rclc_executor_add_subscription_with_context(&executor, &m->odom_sub, &m->odom,
                                                          on_mover, m, ON_NEW_DATA));
    }

    /* Main loop: handle messages until asked to stop. */
    while (!stop_requested && rcl_context_is_valid(&support.context))
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));

    /* Stop the pieces and print the result. */
    for (int i = 0; i < MOVERS; i++)
        send_velocity(&movers[i], 0, 0, 0);
    if (have_robot)
        printf("Final score %d, best %d.\n", score, best);

    /* Release everything. */
    CHECK(rclc_executor_fini(&executor));
    CHECK(rcl_subscription_fini(&robot_sub, &node));
    CHECK(rcl_client_fini(&pose_client, &node));
    CHECK(rcl_publisher_fini(&goal_pub, &node));
    for (int i = 0; i < MOVERS; i++) {
        CHECK(rcl_subscription_fini(&movers[i].odom_sub, &node));
        CHECK(rcl_publisher_fini(&movers[i].cmd_pub, &node));
        nav_msgs__msg__Odometry__fini(&movers[i].odom);
    }
    CHECK(rcl_node_fini(&node));
    CHECK(rclc_support_fini(&support));
    nav_msgs__msg__Odometry__fini(&robot_odom);
    ros_gz_interfaces__srv__SetEntityPose_Response__fini(&reply);
    return 0;
}
