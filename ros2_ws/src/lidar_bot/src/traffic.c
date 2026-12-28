/* Moves the workers and the cart back and forth. They wait when the robot is close. */
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>

#define YIELD_DISTANCE 1.4 /* m */

/* One moving obstacle: its patrol line, its direction and its ROS connections. */
typedef struct {
    const char *name;
    double start_x, start_y; /* must match tools/generate_world.py */
    double length;           /* patrol distance toward +x (negative: toward -x), m */
    double speed;            /* m/s */
    int direction;           /* +1 = away from the start, -1 = back */
    rcl_publisher_t cmd_pub;
    rcl_subscription_t odom_sub;
    nav_msgs__msg__Odometry odom;
} mover_t;

/* Each one has its own lane, so they never meet each other. */
static mover_t movers[] = {
    {.name = "worker_1", .start_x = -4.5, .start_y = 1.0, .length = 9.0, .speed = 0.5, .direction = 1},
    {.name = "worker_2", .start_x = -5.0, .start_y = 3.4, .length = 10.0, .speed = 0.4, .direction = 1},
    {.name = "cart_1", .start_x = 4.5, .start_y = -1.0, .length = -9.0, .speed = 0.6, .direction = 1},
};
#define MOVER_COUNT (sizeof(movers) / sizeof(movers[0]))

/* Latest robot position, and the stop flag set by Ctrl+C. */
static double robot_x = 0.0, robot_y = 0.0;
static volatile sig_atomic_t stop_requested = 0;

/* Ctrl+C or a kill request: ask the main loop to finish. */
static void on_signal(int signum)
{
    (void)signum;
    stop_requested = 1;
}

/* Send one velocity command to a mover. */
static void publish(mover_t *m, const geometry_msgs__msg__Twist *cmd)
{
    if (rcl_publish(&m->cmd_pub, cmd, NULL) != RCL_RET_OK)
        rcl_reset_error();
}

/* Limit a value to -limit..+limit. */
static double clamp(double value, double limit)
{
    return fmax(-limit, fmin(limit, value));
}

/* Remember where the robot is, so that movers can wait for it. */
static void on_robot_odom(const void *msgin)
{
    const nav_msgs__msg__Odometry *odom = msgin;
    robot_x = odom->pose.pose.position.x;
    robot_y = odom->pose.pose.position.y;
}

/* Called each time a mover reports its position: decide its next velocity. */
static void on_mover_odom(const void *msgin, void *context)
{
    /* Position and heading of the mover. */
    const nav_msgs__msg__Odometry *odom = msgin;
    mover_t *m = context;
    double x = odom->pose.pose.position.x;
    double y = odom->pose.pose.position.y;
    double yaw = 2.0 * atan2(odom->pose.pose.orientation.z, odom->pose.pose.orientation.w);

    /* How far it has gone along its patrol; turn back at either end. */
    double sign = m->length > 0 ? 1.0 : -1.0;
    double along = (x - m->start_x) * sign;

    if (along >= fabs(m->length))
        m->direction = -1;
    else if (along <= 0.0)
        m->direction = 1;

    /* wait only if the robot is close and ahead, so a mover can still move away */
    double heading = m->direction * sign; /* along the world x axis */
    bool wait = hypot(robot_x - x, robot_y - y) < YIELD_DISTANCE && (robot_x - x) * heading > 0.0;

    /* wanted velocity in the world, then converted to the mover's own frame */
    double vx = wait ? 0.0 : heading * m->speed;
    double vy = wait ? 0.0 : clamp(m->start_y - y, 0.3); /* stay in the lane */

    geometry_msgs__msg__Twist cmd = {0};
    cmd.linear.x = cos(yaw) * vx + sin(yaw) * vy;
    cmd.linear.y = -sin(yaw) * vx + cos(yaw) * vy;
    cmd.angular.z = clamp(-2.0 * yaw, 1.0);
    publish(m, &cmd);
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
    rcl_subscription_t robot_sub = rcl_get_zero_initialized_subscription();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    nav_msgs__msg__Odometry robot_odom;
    char topic[64];

    /* Catch Ctrl+C so the movers can be stopped before exiting. */
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* Start ROS. The executor needs one slot per mover, plus one for the robot. */
    CHECK(rclc_support_init(&support, argc, (const char *const *)argv, &allocator));
    CHECK(rclc_node_init_default(&node, "traffic", "", &support));
    CHECK(rclc_executor_init(&executor, &support.context, MOVER_COUNT + 1, &allocator));

    /* Follow the robot's exact position. */
    if (!nav_msgs__msg__Odometry__init(&robot_odom))
        return 1;
    CHECK(rclc_subscription_init_default(
        &robot_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        "/ground_truth/odom"));
    CHECK(rclc_executor_add_subscription(&executor, &robot_sub, &robot_odom, on_robot_odom,
                                         ON_NEW_DATA));

    /* For each mover: a publisher for its speed and a subscription to its position. */
    for (size_t i = 0; i < MOVER_COUNT; i++) {
        mover_t *m = &movers[i];
        m->cmd_pub = rcl_get_zero_initialized_publisher();
        m->odom_sub = rcl_get_zero_initialized_subscription();
        if (!nav_msgs__msg__Odometry__init(&m->odom))
            return 1;
        snprintf(topic, sizeof(topic), "/%s/cmd_vel", m->name);
        CHECK(rclc_publisher_init_default(
            &m->cmd_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), topic));
        snprintf(topic, sizeof(topic), "/%s/odom", m->name);
        CHECK(rclc_subscription_init_default(
            &m->odom_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), topic));
        CHECK(rclc_executor_add_subscription_with_context(
            &executor, &m->odom_sub, &m->odom, on_mover_odom, m, ON_NEW_DATA));
    }

    /* Main loop: handle messages until asked to stop. */
    while (!stop_requested && rcl_context_is_valid(&support.context))
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));

    /* A mover keeps its last command, so send zero speed before leaving. */
    geometry_msgs__msg__Twist stop = {0};
    for (size_t i = 0; i < MOVER_COUNT; i++)
        publish(&movers[i], &stop);

    /* Release everything. */
    CHECK(rclc_executor_fini(&executor));
    CHECK(rcl_subscription_fini(&robot_sub, &node));
    nav_msgs__msg__Odometry__fini(&robot_odom);
    for (size_t i = 0; i < MOVER_COUNT; i++) {
        CHECK(rcl_subscription_fini(&movers[i].odom_sub, &node));
        CHECK(rcl_publisher_fini(&movers[i].cmd_pub, &node));
        nav_msgs__msg__Odometry__fini(&movers[i].odom);
    }
    CHECK(rcl_node_fini(&node));
    CHECK(rclc_support_fini(&support));
    return 0;
}
