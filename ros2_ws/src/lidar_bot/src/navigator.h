/* Getting from A to B without touching anything, with two classic algorithms:
 *
 *   A*   finds the route: the cheapest path on a grid drawn from the LiDAR.
 *   DWA  (Dynamic Window Approach) follows it: ten times a second it imagines many
 *        possible motions, throws away those where the robot's real outline would
 *        touch something, and picks the best of the others.
 *
 * Positions are in the map frame unless a comment says otherwise.
 */
#ifndef LIDAR_BOT_NAVIGATOR_H
#define LIDAR_BOT_NAVIGATOR_H

#include <math.h>
#include <stdbool.h>
#include <string.h>

/* the grid */
#define NAV_CELL 0.1f    /* m */
#define NAV_SIZE 280     /* cells on each side: 28 m, centred on the start */
#define NAV_CELLS (NAV_SIZE * NAV_SIZE)
#define NAV_RANGE 8.0f   /* how far a scan redraws it, m */
#define NAV_FORGET 120.0 /* an obstacle not seen for this long is dropped, s */

/* the route */
#define NAV_BLOCKED 0.35f /* the robot's centre never plans closer than this to an obstacle, m */
#define NAV_COMFORT 0.70f /* and prefers to stay this far, m */
#define NAV_ESCAPE 0.5f   /* around the robot itself, allow leaving a blocked area, m */
#define NAV_MAX_PATH 600

/* the motions: the robot's outline seen from its centre, and what the drive can do */
#define BODY_FRONT 0.17f /* m */
#define BODY_BACK 0.33f  /* m */
#define BODY_SIDE 0.225f /* m */
#define NAV_MARGIN 0.06f /* keep at least this much air around the outline, m */
#define NAV_AIR 0.25f    /* and prefer this much, m */
#define NAV_ACCEL 1.0f   /* m/s2, as in model.sdf */
#define NAV_SPIN_ACCEL 2.0f /* rad/s2 */
#define NAV_REVERSE 0.15f   /* fastest reverse, m/s */
#define NAV_HORIZON 1.5f    /* how far ahead each motion is imagined, s */
#define NAV_STEP 0.15f      /* s */

typedef struct { float x, y; } vec_t;
typedef struct { float speed, turn; } motion_t;

/* Small maths helpers: angle kept in -pi..pi, value kept in lo..hi, distance. */
static float wrap(float a) { return atan2f(sinf(a), cosf(a)); }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float dist(vec_t a, vec_t b) { return hypotf(a.x - b.x, a.y - b.y); }

/* ------------------------------------------------------------------ the grid */

static double nav_hit_time[NAV_CELLS]; /* when an obstacle was last seen there; 0 = free */
static bool nav_known[NAV_CELLS];      /* has the LiDAR ever looked at it? */
static float nav_room[NAV_CELLS];      /* distance to the nearest obstacle, up to NAV_COMFORT */

static int nav_cell(vec_t p)
{
    int x = (int)floorf(p.x / NAV_CELL) + NAV_SIZE / 2;
    int y = (int)floorf(p.y / NAV_CELL) + NAV_SIZE / 2;
    return x < 0 || y < 0 || x >= NAV_SIZE || y >= NAV_SIZE ? -1 : y * NAV_SIZE + x;
}

static vec_t nav_centre(int cell)
{
    return (vec_t){((float)(cell % NAV_SIZE - NAV_SIZE / 2) + 0.5f) * NAV_CELL,
                   ((float)(cell / NAV_SIZE - NAV_SIZE / 2) + 0.5f) * NAV_CELL};
}

/* Forget every obstacle, for when the robot finds out that it was not where it thought. */
static void nav_clear(void)
{
    memset(nav_hit_time, 0, sizeof(nav_hit_time));
}

/* Draw one scan. `hit` is in the robot frame. */
static void nav_remember(vec_t robot, float yaw, const vec_t *hit, const bool *valid, int beams,
                         double now)
{
    float c = cosf(yaw), s = sinf(yaw);

    /* Two passes: first erase along every beam, then mark every hit, so that one beam cannot
     * erase what another one saw. */
    for (int drawing = 0; drawing < 2; drawing++)
        for (int i = 0; i < beams; i++) {
            float r = hypotf(hit[i].x, hit[i].y);
            vec_t way = {(c * hit[i].x - s * hit[i].y) / r, (s * hit[i].x + c * hit[i].y) / r};
            if (drawing) {
                int cell = nav_cell((vec_t){robot.x + r * way.x, robot.y + r * way.y});
                if (valid[i] && r < NAV_RANGE && cell >= 0) {
                    nav_hit_time[cell] = now;
                    nav_known[cell] = true;
                }
                continue;
            }
            for (float d = 0.0f; d < fminf(r, NAV_RANGE) - NAV_CELL; d += NAV_CELL / 2) {
                int cell = nav_cell((vec_t){robot.x + d * way.x, robot.y + d * way.y});
                if (cell >= 0) {
                    nav_hit_time[cell] = 0.0;
                    nav_known[cell] = true;
                }
            }
        }
}

/* Work out how much room there is around every cell. */
static void nav_measure_room(double now)
{
    enum { REACH = 7 }; /* NAV_COMFORT in cells */
    static float away[2 * REACH + 1][2 * REACH + 1]; /* distances around a cell, worked out once */
    if (away[0][0] == 0.0f)
        for (int dy = -REACH; dy <= REACH; dy++)
            for (int dx = -REACH; dx <= REACH; dx++)
                away[dy + REACH][dx + REACH] = NAV_CELL * hypotf((float)dx, (float)dy);

    for (int c = 0; c < NAV_CELLS; c++)
        nav_room[c] = NAV_COMFORT;
    for (int c = 0; c < NAV_CELLS; c++) {
        if (nav_hit_time[c] == 0.0)
            continue;
        if (now - nav_hit_time[c] > NAV_FORGET) {
            nav_hit_time[c] = 0.0;
            continue;
        }
        for (int dy = -REACH; dy <= REACH; dy++)
            for (int dx = -REACH; dx <= REACH; dx++) {
                int x = c % NAV_SIZE + dx, y = c / NAV_SIZE + dy;
                if (x < 0 || y < 0 || x >= NAV_SIZE || y >= NAV_SIZE)
                    continue;
                float d = away[dy + REACH][dx + REACH];
                if (d < nav_room[y * NAV_SIZE + x])
                    nav_room[y * NAV_SIZE + x] = d;
            }
    }
}

/* Can the robot's centre go in a straight line from a to b? */
static bool nav_clear_line(vec_t a, vec_t b)
{
    float length = dist(a, b);
    for (float d = 0.0f; d < length; d += NAV_CELL / 2) {
        int cell = nav_cell((vec_t){a.x + d / length * (b.x - a.x), a.y + d / length * (b.y - a.y)});
        if (cell < 0 || (d > NAV_ESCAPE && nav_room[cell] < NAV_BLOCKED))
            return false;
    }
    return true;
}

/* ------------------------------------------------------------- the route: A* */

static float nav_cost[NAV_CELLS]; /* cheapest known way from the robot to each cell */
static int nav_from[NAV_CELLS];   /* the cell it comes from */
static bool nav_closed[NAV_CELLS];

/* Cells waiting to be looked at, kept as a heap: the most promising is always first. */
static struct { float priority; int cell; } nav_heap[NAV_CELLS * 8];
static int nav_waiting;

static void nav_push(float priority, int cell)
{
    if (nav_waiting >= NAV_CELLS * 8)
        return;
    int i = nav_waiting++;
    while (i > 0 && nav_heap[(i - 1) / 2].priority > priority) {
        nav_heap[i] = nav_heap[(i - 1) / 2];
        i = (i - 1) / 2;
    }
    nav_heap[i].priority = priority;
    nav_heap[i].cell = cell;
}

static int nav_pop(void)
{
    int top = nav_heap[0].cell, i = 0;
    float priority = nav_heap[--nav_waiting].priority;
    int cell = nav_heap[nav_waiting].cell;

    /* put the last entry in the hole at the top, then let it sink to its place */
    for (;;) {
        int child = 2 * i + 1;
        if (child >= nav_waiting)
            break;
        if (child + 1 < nav_waiting && nav_heap[child + 1].priority < nav_heap[child].priority)
            child++;
        if (nav_heap[child].priority >= priority)
            break;
        nav_heap[i] = nav_heap[child];
        i = child;
    }
    nav_heap[i].priority = priority;
    nav_heap[i].cell = cell;
    return top;
}

/* Search from the robot until within `reach` of the goal. Returns the last cell of the route,
 * or -1 if there is no way. Without a goal (NULL) it measures the way to every cell it can
 * reach, which is Dijkstra's algorithm, and returns -1. */
static int nav_search(vec_t robot, const vec_t *goal, float reach, double now)
{
    int start = nav_cell(robot);
    if (start < 0)
        return -1;

    nav_measure_room(now);
    for (int c = 0; c < NAV_CELLS; c++) {
        nav_cost[c] = INFINITY;
        nav_closed[c] = false;
    }
    nav_waiting = 0;
    nav_cost[start] = 0.0f;
    nav_from[start] = start;
    nav_push(0.0f, start);

    while (nav_waiting > 0) {
        int c = nav_pop();
        if (nav_closed[c])
            continue;
        nav_closed[c] = true;
        if (goal && dist(nav_centre(c), *goal) <= reach)
            return c;

        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++) {
                int x = c % NAV_SIZE + dx, y = c / NAV_SIZE + dy, next = y * NAV_SIZE + x;
                if (x < 0 || y < 0 || x >= NAV_SIZE || y >= NAV_SIZE || nav_closed[next] ||
                    nav_hit_time[next] > 0.0)
                    continue;
                if (nav_room[next] < NAV_BLOCKED && dist(nav_centre(next), robot) > NAV_ESCAPE)
                    continue;

                /* a step costs its length, and up to four times more close to obstacles */
                float tight = (NAV_COMFORT - nav_room[next]) / (NAV_COMFORT - NAV_BLOCKED);
                float cost = nav_cost[c] + NAV_CELL * (dx && dy ? 1.4142f : 1.0f) * (1 + 3 * tight);
                if (cost >= nav_cost[next])
                    continue;
                nav_cost[next] = cost;
                nav_from[next] = c;

                /* A*: look first where the way so far plus the straight line left is shortest */
                nav_push(cost + (goal ? fmaxf(dist(nav_centre(next), *goal) - reach, 0) : 0), next);
            }
    }
    return -1;
}

/* The route being followed, from the robot to its goal. */
static vec_t nav_path[NAV_MAX_PATH];
static int nav_path_length;

/* Rebuild the route that ends in this cell by walking back to the robot. */
static void nav_take_path(int end)
{
    int length = 1;
    for (int c = end; nav_from[c] != c; c = nav_from[c])
        length++;
    nav_path_length = length < NAV_MAX_PATH ? length : NAV_MAX_PATH;
    for (int c = end, i = length - 1; i >= 0; i--, c = nav_from[c])
        if (i < nav_path_length)
            nav_path[i] = nav_centre(c);
}

/* The path point closest to the robot. */
static int nav_nearest(vec_t robot)
{
    int nearest = 0;
    for (int i = 1; i < nav_path_length; i++)
        if (dist(nav_path[i], robot) < dist(nav_path[nearest], robot))
            nearest = i;
    return nearest;
}

/* Is the rest of the route still free, and the robot still on it? */
static bool nav_path_ok(vec_t robot, double now)
{
    if (nav_path_length == 0)
        return false;
    nav_measure_room(now);
    int nearest = nav_nearest(robot);
    if (dist(nav_path[nearest], robot) > 0.6f)
        return false;
    for (int i = nearest; i < nav_path_length; i++)
        if (nav_room[nav_cell(nav_path[i])] < NAV_BLOCKED && dist(nav_path[i], robot) > NAV_ESCAPE)
            return false;
    return true;
}

/* How much of the route is left, m. */
static float nav_left(vec_t robot)
{
    float left = 0.0f;
    for (int i = nav_nearest(robot); i + 1 < nav_path_length; i++)
        left += dist(nav_path[i], nav_path[i + 1]);
    return left;
}

/* The point to drive at: as far along the route as can be reached in a straight line. */
static vec_t nav_carrot(vec_t robot, float look_ahead)
{
    int nearest = nav_nearest(robot);
    vec_t carrot = nav_path[nearest];
    for (int i = nearest; i < nav_path_length; i++) {
        if (dist(nav_path[i], robot) > look_ahead)
            break;
        if (nav_clear_line(robot, nav_path[i]))
            carrot = nav_path[i];
    }
    return carrot;
}

/* ----------------------------------------------------------- the motion: DWA */

/* The hits close enough to matter for the next motion, robot frame. */
static vec_t nav_near[2000];
static int nav_near_count;

static void nav_keep_near(float reach, const vec_t *hit, const bool *valid, int beams)
{
    nav_near_count = 0;
    for (int i = 0; i < beams && nav_near_count < 2000; i++)
        if (valid[i] && hypotf(hit[i].x, hit[i].y) < reach)
            nav_near[nav_near_count++] = hit[i];
}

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

/* Choose the motion that best leads to `carrot` (robot frame) without touching anything.
 * Without a carrot (NULL), choose the motion that gets furthest away into open space.
 * `current` is how the robot moves now. Standing still is the answer if nothing is safe.
 * Call nav_keep_near() first. */
static motion_t nav_choose(const vec_t *carrot, motion_t current, float max_speed, float max_turn)
{
    /* Already too close to something? Then only accept motions that do not make it worse. */
    float limit = fminf(NAV_MARGIN, 0.9f * nav_air((vec_t){0, 0}, 0));
    float best_cost = INFINITY;
    motion_t best = {0, 0};

    /* Speeds are closer together when slow, to stop precisely even with a high speed limit. */
    for (int i = -1; i <= 6; i++)
        for (int j = -8; j <= 8; j++) {
            motion_t want = {i < 0 ? -NAV_REVERSE : max_speed * (float)(i * i) / 36.0f,
                             max_turn * (float)j / 8.0f};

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

            if (!carrot) {
                float cost = -hypotf(at.x, at.y) - nav_air(at, yaw);
                if (cost < best_cost) {
                    best_cost = cost;
                    best = want;
                }
                continue;
            }

            /* Lower is better: ends near the carrot and facing it, with some air around, not
             * in reverse, and not changing its mind all the time. */
            float left = dist(at, *carrot);
            float facing = fabsf(wrap(atan2f(carrot->y - at.y, carrot->x - at.x) - yaw));
            facing *= fminf(left / 0.4f, 1.0f); /* on top of the carrot, "facing it" means nothing */
            float cost = left + 0.4f * facing +
                         0.6f * fmaxf(NAV_AIR - air, 0.0f) / NAV_AIR + (i < 0 ? 0.15f : 0.0f) +
                         0.06f * fabsf(want.turn - current.turn);
            if (cost < best_cost) {
                best_cost = cost;
                best = want;
            }
        }
    return best;
}

#endif
