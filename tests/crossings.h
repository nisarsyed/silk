#ifndef SILK_TEST_CROSSINGS_H
#define SILK_TEST_CROSSINGS_H

/* Whether cloth passes through cloth, shared by the contact suites. */

#include <stdbool.h>
#include <stdint.h>

#include "silk/math.h"
#include "world_internal.h"

/* Six times the signed volume of tetrahedron (a, b, c, d), in double: float
 * differences are exact there, so only the products round. */
static inline double sl_volume(sl_vec3 a, sl_vec3 b, sl_vec3 c, sl_vec3 d)
{
    const double bx = (double)b.x - (double)a.x;
    const double by = (double)b.y - (double)a.y;
    const double bz = (double)b.z - (double)a.z;
    const double cx = (double)c.x - (double)a.x;
    const double cy = (double)c.y - (double)a.y;
    const double cz = (double)c.z - (double)a.z;
    const double dx = (double)d.x - (double)a.x;
    const double dy = (double)d.y - (double)a.y;
    const double dz = (double)d.z - (double)a.z;
    return bx * (cy * dz - cz * dy) - by * (cx * dz - cz * dx) +
           bz * (cx * dy - cy * dx);
}

/* Segment pq properly crosses triangle abc: p and q lie strictly on
 * opposite sides of the plane, and the line pq passes strictly inside all
 * three edges. A float ray-triangle test was used before; it reported a
 * crossing between a nearly coplanar edge and triangle 0.2 m apart. */
static inline bool sl_segment_crosses(sl_vec3 p, sl_vec3 q, sl_vec3 a,
                                      sl_vec3 b, sl_vec3 c)
{
    const double above = sl_volume(p, a, b, c);
    const double below = sl_volume(q, a, b, c);
    if (!((above > 0.0 && below < 0.0) || (above < 0.0 && below > 0.0))) {
        return false;
    }
    const double ab = sl_volume(p, q, a, b);
    const double bc = sl_volume(p, q, b, c);
    const double ca = sl_volume(p, q, c, a);
    return (ab > 0.0 && bc > 0.0 && ca > 0.0) ||
           (ab < 0.0 && bc < 0.0 && ca < 0.0);
}

/* Edges crossing non-incident triangles anywhere in the world. */
static inline uint32_t sl_crossings(const sl_world_state *s)
{
    uint32_t count = 0;
    for (uint32_t e = 0; e < s->edge_count; e++) {
        const uint32_t a = s->edge_index[2u * e];
        const uint32_t b = s->edge_index[2u * e + 1u];
        for (uint32_t t = 0; t < s->triangle_count; t++) {
            const uint32_t *idx = s->triangle_index + 3u * t;
            if (idx[0] == a || idx[1] == a || idx[2] == a || idx[0] == b ||
                idx[1] == b || idx[2] == b) {
                continue;
            }
            count += sl_segment_crosses(
                         s->position[a], s->position[b], s->position[idx[0]],
                         s->position[idx[1]], s->position[idx[2]])
                         ? 1u
                         : 0u;
        }
    }
    return count;
}

#endif /* SILK_TEST_CROSSINGS_H */
