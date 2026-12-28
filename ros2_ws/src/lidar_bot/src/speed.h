/* The robot's top forward speed, changeable while it runs:
 *
 *   ros2 topic pub --once /max_speed std_msgs/msg/Float32 "{data: 0.7}"
 *
 * Values outside SPEED_MIN..SPEED_MAX are brought back to the nearest limit.
 * Only the robot is affected; workers, walls and simulated time are not.
 */
#ifndef LIDAR_BOT_SPEED_H
#define LIDAR_BOT_SPEED_H

#include <math.h>
#include <stdio.h>

#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/float32.h>

#define SPEED_DEFAULT 0.4f /* m/s, used until something is published */
#define SPEED_MIN 0.1f     /* m/s */
#define SPEED_MAX 1.0f     /* m/s */

static float max_speed = SPEED_DEFAULT;

static void on_max_speed(const void *msgin)
{
    const std_msgs__msg__Float32 *msg = msgin;

    /* Ignore NaN and infinity: they would slip past the limits below. */
    if (!isfinite(msg->data))
        return;

    /* Keep the request within the limits, then report what was applied. */
    max_speed = fmaxf(SPEED_MIN, fminf(SPEED_MAX, msg->data));
    printf("Max speed is now %.2f m/s (asked %.2f, limits %.1f to %.1f).\n", max_speed, msg->data,
           SPEED_MIN, SPEED_MAX);
}

/* Listen on /max_speed. The executor needs one handle for it. */
static rcl_ret_t speed_subscribe(rcl_subscription_t *sub, rcl_node_t *node,
                                 rclc_executor_t *executor)
{
    /* Storage for the incoming message; it must outlive this function. */
    static std_msgs__msg__Float32 msg;

    /* Create the subscription, then give it to the executor with its callback. */
    rcl_ret_t result = rclc_subscription_init_default(
        sub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "/max_speed");
    if (result != RCL_RET_OK)
        return result;
    return rclc_executor_add_subscription(executor, sub, &msg, on_max_speed, ON_NEW_DATA);
}

#endif
