/* Narrow phase for a point on a track with overlapping decks.
 * Input arrays are float64 and cell indices are NumPy intp. Traversal order
 * and strict ties match the array sampler. Build without FP contraction. */
#include <math.h>
#include <stddef.h>
#include <stdint.h>

struct road_planes {
    const double *triangles;
    const double *bary_u;
    const double *bary_v;
    const double *slopes;
};

static int height_at(const struct road_planes *road, intptr_t id,
                     double x, double z, double *height) {
    const double *origin = road->triangles + 9 * id;
    const double *u = road->bary_u + 2 * id;
    const double *v = road->bary_v + 2 * id;
    const double *slope = road->slopes + 2 * id;
    double dx = x - origin[0], dz = z - origin[2];
    double a = u[0] * dx + u[1] * dz, b = v[0] * dx + v[1] * dz;
    if (!(a >= -1e-7 && b >= -1e-7 && a + b <= 1.0000001))
        return 0;
    *height = origin[1] + slope[0] * dx + slope[1] * dz;
    return 1;
}

#ifdef _WIN32
__declspec(dllexport)
#endif
intptr_t dl_road_hit(const struct road_planes *road, const intptr_t *ids,
                     size_t count, double x, double z, double reference) {
    double nearest_distance = INFINITY, nearest_y = 0., top_y = -INFINITY;
    intptr_t top = -1;
    for (size_t i = 0; i < count; ++i) {
        double y;
        if (!height_at(road, ids[i], x, z, &y))
            continue;
        double distance = fabs(y - reference);
        if (distance < nearest_distance) {
            nearest_distance = distance;
            nearest_y = y;
        }
        if (y > top_y) {
            top = ids[i];
            top_y = y;
        }
    }
    if (top == -1 || fabs(top_y - nearest_y) < .3)
        return top;

    /* A higher bridge is outside the selected layer. */
    top_y = -INFINITY;
    for (size_t i = 0; i < count; ++i) {
        double y;
        if (height_at(road, ids[i], x, z, &y) && fabs(y - nearest_y) < .3 && y > top_y) {
            top = ids[i];
            top_y = y;
        }
    }
    return top;
}
