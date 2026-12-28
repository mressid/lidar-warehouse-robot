/* Imagine it: speed up or slow down to it, and see where that leads. */
vec_t at = {0, 0};
float yaw = 0.0f, air = 9.0f, v = current.speed, w = current.turn;
for (float t = 0.0f; t < NAV_HORIZON && air >= limit; t += NAV_STEP) {
    v += clampf(want.speed - v, -NAV_ACCEL * NAV_STEP, NAV_ACCEL * NAV_STEP);
    w += clampf(want.turn - w, -NAV_SPIN_ACCEL * NAV_STEP, NAV_SPIN_ACCEL * NAV_STEP);
    yaw += w * NAV_STEP;
    at.x += v * cosf(yaw) * NAV_STEP;
    at.y += v * sinf(yaw) * NAV_STEP;
    air = fminf(air, nav_air(at, yaw));
}
if (air < limit)
    continue;

/* Lower is better: ends near the carrot and facing it, with some air around, not
 * in reverse, and not changing its mind all the time. */
float left = dist(at, *carrot);
float facing = fabsf(wrap(atan2f(carrot->y - at.y, carrot->x - at.x) - yaw));
facing *= fminf(left / 0.4f, 1.0f); /* on top of the carrot, "facing it" means nothing */
float cost = left + 0.4f * facing +
             0.6f * fmaxf(NAV_AIR - air, 0.0f) / NAV_AIR + (i < 0 ? 0.15f : 0.0f) +
             0.06f * fabsf(want.turn - current.turn);
