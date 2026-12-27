static void remember_scan(void)
{
    vec_t robot = robot_position();
    float c = cosf(robot_yaw()), s = sinf(robot_yaw());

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
