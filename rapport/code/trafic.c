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
