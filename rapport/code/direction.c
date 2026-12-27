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
        speed = clampf(0.7f * (free_distance(0.0f, TIGHT_HALF_WIDTH) - 0.3f), 0.0f, MAX_SPEED);
        speed *= 1.0f - fabsf(heading);
    }
    send_velocity(speed, turn);
