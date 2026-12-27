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
    CHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
    CHECK(rclc_executor_add_subscription(&executor, &odom_sub, &odom_msg, on_odom, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&executor, &scan_sub, &scan_msg, on_scan, ON_NEW_DATA));

    while (!stop_requested && rcl_context_is_valid(&support.context))
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
