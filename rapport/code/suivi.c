    if (now - t->ref_time >= 1.5) {
        if (dist(t->pos, t->ref) / (float)(now - t->ref_time) > 0.22f) { /* it moves */
            t->moving = true;
            t->confirmed = false;
        } else if (!t->moving && now - t->first_seen >= CONFIRM_TIME &&
                   dist(t->pos, robot) > JUDGE_DISTANCE) {
            t->confirmed = true;
        }
        t->ref = t->pos;
        t->ref_time = now;
    }
