/* Distance from the robot's outline to the nearest of those hits, with the robot moved to `at`,
 * `yaw`. Everything here is in the frame of the robot as it is now. */
static float nav_air(vec_t at, float yaw)
{
    const vec_t *hit = nav_near;
    float c = cosf(yaw), s = sinf(yaw), nearest = 1.0f;
    for (int i = 0; i < nav_near_count; i++) {
        float x = c * (hit[i].x - at.x) + s * (hit[i].y - at.y);
        float y = -s * (hit[i].x - at.x) + c * (hit[i].y - at.y);
        float dx = fmaxf(fmaxf(-BODY_BACK - x, x - BODY_FRONT), 0.0f);
        float dy = fmaxf(fabsf(y) - BODY_SIDE, 0.0f);
        nearest = fminf(nearest, dx * dx + dy * dy);
    }
    return sqrtf(nearest);
}
