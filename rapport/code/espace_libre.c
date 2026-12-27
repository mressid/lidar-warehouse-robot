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
