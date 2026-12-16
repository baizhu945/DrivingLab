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

struct point {
    double x, z;
};

static double side(struct point p, const double *a, const double *b) {
    return (b[0] - a[0]) * (p.z - a[2]) - (b[2] - a[2]) * (p.x - a[0]);
}

/* Clip a projected face against all three road edges. Match the array path's
 * winding and order, including repeated points at coincident boundaries. Each
 * clipping stage emits at most two vertices per input (3 * 2^3 slots). */
static int face_clear(const double *face, const double *normal, const double *road,
                      const double *slope) {
    struct point buffers[2][24];
    for (int i = 0; i < 3; ++i)
        buffers[0][i] = (struct point){face[3*i], face[3*i+2]};
    double sign = side((struct point){road[6], road[8]}, road, road+3) >= 0 ? 1 : -1;
    int count = 3;
    for (int e = 0; e < 3; ++e) {
        const double *a = road + 3*e, *b = road + 3*((e+1)%3);
        struct point *src = buffers[e%2], *dest = buffers[(e+1)%2];
        struct point prev = src[count-1];
        double before = sign * side(prev, a, b);
        int end = 0;
        for (int k = 0; k < count; ++k) {
            struct point p = src[k];
            double after = sign * side(p, a, b);
            if ((before < 0) != (after < 0)) {
                double t = before / (before - after);
                dest[end++] = (struct point){prev.x + t*(p.x-prev.x),
                                             prev.z + t*(p.z-prev.z)};
            }
            if (after >= 0)
                dest[end++] = p;
            prev = p;
            before = after;
        }
        if (!end)
            return 1;
        count = end;
    }

    /* The gap is affine, so its minimum must lie at an overlap vertex.
     * Leave even marginal contacts to the full deck and impulse solver. */
    for (int i = 0; i < count; ++i) {
        struct point p = buffers[1][i];
        double body = face[1] - ((p.x-face[0])*normal[0] + (p.z-face[2])*normal[2])/normal[1];
        double floor_y = road[1] + ((p.x-road[0])*slope[0] + (p.z-road[2])*slope[1]);
        if (!(body > floor_y + 1e-8))
            return 0;
    }
    return 1;
}

#ifdef _WIN32
__declspec(dllexport)
#endif
int dl_above_road(const struct road_planes *road, const intptr_t *ids, size_t count,
                  const double *faces, const double *normals, size_t face_count) {
    for (size_t i = 0; i < face_count; ++i) {
        const double *face = faces + 9*i, *normal = normals + 3*i;
        if (fabs(normal[1]) <= 1e-8)
            continue;
        for (size_t j = 0; j < count; ++j) {
            const double *tri = road->triangles + 9*ids[j];
            const double *slope = road->slopes + 2*ids[j];
            if (!face_clear(face, normal, tri, slope))
                return 0;
        }
    }
    return 1;
}
