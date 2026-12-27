        float width = dist(hit[first], hit[last]);
        if (n < 3 || width < MIN_WIDTH || width > MAX_WIDTH)
            continue;
        /* a nearer neighbour means part of it is hidden, so its size is unknown */
        if (range_of[before] < range_of[first] + DEPTH_STEP ||
            range_of[after] < range_of[last] + DEPTH_STEP)
            continue;

        vec_t centre = {0, 0};
        for (int j = 0; j < n; j++) {
            centre.x += hit[(first + j) % beams].x / (float)n;
            centre.y += hit[(first + j) % beams].y / (float)n;
        }
        if (hypotf(centre.x, centre.y) > DETECT_RANGE)
            continue;

