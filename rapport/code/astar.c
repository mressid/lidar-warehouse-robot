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
