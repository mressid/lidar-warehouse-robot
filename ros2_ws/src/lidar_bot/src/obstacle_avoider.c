/* Drive forward; when something is in the way, turn toward the side with more room. */
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>

#include <geometry_msgs/msg/twist.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/laser_scan.h>

#include "speed.h"

#define TURN_SPEED 0.8f    /* rad/s */
#define HALF_WIDTH 0.35f   /* half width of the path that must be free, m */
#define STOP_DISTANCE 0.8f /* start turning when the path is shorter than this, m */
#define GO_DISTANCE 1.1f   /* drive again when the path is longer than this, m */

/* State shared between the callbacks and main(). */
static volatile sig_atomic_t stop_requested = 0;
static rcl_publisher_t cmd_pub;
static int turn_direction = 0; /* 0 = driving, +1 = turning left, -1 = turning right */

/* Ctrl+C or a kill request: ask the main loop to finish. */
static void on_signal(int signum)
{
    (void)signum;
    stop_requested = 1;
}

/* Publish one drive command: forward speed (m/s) and turn rate (rad/s). */
static void send_velocity(float linear, float angular)
{
    geometry_msgs__msg__Twist cmd = {0};
    cmd.linear.x = linear;
    cmd.angular.z = angular;
    if (rcl_publish(&cmd_pub, &cmd, NULL) != RCL_RET_OK) {
        fprintf(stderr, "publish failed: %s\n", rcl_get_error_string().str);
        rcl_reset_error();
    }
}

/* Called for every LiDAR scan: measure the room around the robot, then drive or turn. */
static void on_scan(const void *msgin)
{
    const sensor_msgs__msg__LaserScan *scan = msgin;
    float ahead = INFINITY; /* free distance straight ahead */
    float left = 0.0f, right = 0.0f;

    /* Look at every beam. */
    for (size_t i = 0; i < scan->ranges.size; i++) {
        /* Its distance and its angle (0 = straight ahead, positive = left). */
        float r = scan->ranges.data[i];
        float angle = scan->angle_min + (float)i * scan->angle_increment;

        /* Clean up the reading: skip invalid ones and limit the others to the sensor range. */
        if (isnan(r))
            continue;
        if (r < scan->range_min) /* -inf: closer than the sensor can measure */
            r = scan->range_min;
        if (r > scan->range_max) /* +inf: nothing hit */
            r = scan->range_max;

        /* Turn it into a point (x forward, y left) and keep the nearest one inside the corridor
         * the robot is about to drive through. */
        float x = r * cosf(angle);
        float y = r * sinf(angle);
        if (x > 0.0f && fabsf(y) < HALF_WIDTH && x < ahead)
            ahead = x;

        /* add up the room on each side of the front half */
        if (angle > 0.0f && angle < (float)M_PI_2)
            left += r;
        else if (angle < 0.0f && angle > -(float)M_PI_2)
            right += r;
    }

    /* keep one turning direction until the path is clear, to avoid oscillating */
    if (turn_direction == 0 && ahead < STOP_DISTANCE)
        turn_direction = left >= right ? 1 : -1;
    else if (turn_direction != 0 && ahead > GO_DISTANCE)
        turn_direction = 0;

    /* Act: drive forward, or turn on the spot. */
    if (turn_direction == 0)
        send_velocity(max_speed, 0.0f);
    else
        send_velocity(0.0f, (float)turn_direction * TURN_SPEED);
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
    rcl_subscription_t speed_sub = rcl_get_zero_initialized_subscription();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    sensor_msgs__msg__LaserScan scan_msg;

    setvbuf(stdout, NULL, _IOLBF, 0); /* show messages at once under ros2 launch */
    /* Catch Ctrl+C so the robot can be stopped before exiting. */
    cmd_pub = rcl_get_zero_initialized_publisher();
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* Start ROS and create the node. */
    CHECK(rclc_support_init(&support, argc, (const char *const *)argv, &allocator));
    CHECK(rclc_node_init_default(&node, "obstacle_avoider", "", &support));

    /* Publish commands on /cmd_vel and listen to /lidar/scan. */
    CHECK(rclc_publisher_init_default(
        &cmd_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
    CHECK(rclc_subscription_init_default(
        &scan_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
        "/lidar/scan"));

    /* In C the memory for incoming messages is prepared by hand. */
    if (!sensor_msgs__msg__LaserScan__init(&scan_msg))
        return 1;

    /* The executor calls the callbacks when messages arrive. */
    CHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
    CHECK(rclc_executor_add_subscription(&executor, &scan_sub, &scan_msg, on_scan, ON_NEW_DATA));
    CHECK(speed_subscribe(&speed_sub, &node, &executor));

    /* Main loop: handle messages until asked to stop. */
    while (!stop_requested && rcl_context_is_valid(&support.context))
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));

    send_velocity(0.0f, 0.0f); /* the drive keeps the last command, so stop it */

    /* Release everything, in reverse order of use. */
    CHECK(rclc_executor_fini(&executor));
    CHECK(rcl_subscription_fini(&scan_sub, &node));
    CHECK(rcl_subscription_fini(&speed_sub, &node));
    CHECK(rcl_publisher_fini(&cmd_pub, &node));
    CHECK(rcl_node_fini(&node));
    CHECK(rclc_support_fini(&support));
    sensor_msgs__msg__LaserScan__fini(&scan_msg);
    return 0;
}
