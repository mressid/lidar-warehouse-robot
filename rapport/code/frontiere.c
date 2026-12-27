static bool is_frontier(int cell)
{
    int w = (int)map_msg.info.width, h = (int)map_msg.info.height;
    int x = cell % w, y = cell / w;
    const int8_t *d = map_msg.data.data;

    if (d[cell] < 0 || d[cell] >= OCCUPIED || blocked[cell])
        return false;
    return (x > 0 && d[cell - 1] < 0) || (x < w - 1 && d[cell + 1] < 0) ||
           (y > 0 && d[cell - w] < 0) || (y < h - 1 && d[cell + w] < 0);
}
