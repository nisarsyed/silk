#include "global_self.h"

#include <float.h>
#include <math.h>
#include <string.h>

#include "arena.h"
#include "contact.h"
#include "geometry.h"
#include "world_internal.h"

/* Share of a pair's distance that one detection lets it lose, below 1 so that
 * rounding cannot use up the rest. */
#define SL_NEAR_RELAXATION 0.9f
/* Distances within this many float steps of the largest coordinate count as
 * none: what rounding positions and boxes can take, with room to spare. */
#define SL_NEAR_FLOOR_ULPS 64.0f
/* Edges at a smaller angle than this, squared, count as parallel: 1e-3 rad,
 * where rounding still leaves their cross product 3 digits. */
#define SL_NEAR_PARALLEL_SQ 1.0e-6f
/* Passes over the limits per trial. They were met within these in every run
 * measured; if not, the trial is given up. */
#define SL_NEAR_PASSES 8u

/* Stiffness of a contact, in units of mass / h^2, its vertices' mean mass:
 * as stiff as the cloth's own inertia, so that few iterations settle it. At
 * 1e4 N/m, the stiffness vertex blocks use, a pile of three 30 x 30 sheets
 * hung 0.13 m too high after a second, where 4 to 16 came within 0.03 m of a
 * converged run. */
#define SL_NEAR_STIFFNESS 8.0f

/* Margin of the query radius, m. Cloth may move this far, relative to what it
 * is near, before the next detection. It grows with the pace of that motion,
 * for a detection every SL_NEAR_PERIOD substeps. From 2 to 5 mm and 2 to 6
 * substeps, a 48 x 48 heap and the pile took the same time within 10%. */
#define SL_NEAR_MARGIN_MIN 3.0e-3f
#define SL_NEAR_MARGIN_MAX 8.0e-3f
#define SL_NEAR_PERIOD 2.0f
/* A detection is also due when this share of the vertices hit a limit. */
#define SL_NEAR_HIT_SHARE 0.02f

/* Patches use this share of the margin, and are measured this much further
 * out, m, for their slack. */
#define SL_PATCH_MARGIN 0.25f
#define SL_PATCH_REACH 4.0e-3f
/* Room for patches, per triangle. A grid uses about 1 and 8. */
#define SL_PATCH_LEAVES 4u
#define SL_PATCH_VERTICES 10u

/* ---------------------------------------------------------------------- */
/* Lanes and boxes                                                         */

static inline sl_vec3 sl_lane_get(const sl_lane4 *a)
{
    return sl_vec3_make(a->v[0], a->v[1], a->v[2]);
}

static inline sl_box sl_box_of(const sl_lane4 *a)
{
    return (sl_box){ *a, *a };
}

static inline void sl_box_add(sl_box *b, const sl_box *o)
{
    for (uint32_t l = 0; l < 4u; l++) {
        b->lo.v[l] = sl_min(b->lo.v[l], o->lo.v[l]);
        b->hi.v[l] = sl_max(b->hi.v[l], o->hi.v[l]);
    }
}

static inline void sl_box_point(sl_box *b, const sl_lane4 *p)
{
    for (uint32_t l = 0; l < 4u; l++) {
        b->lo.v[l] = sl_min(b->lo.v[l], p->v[l]);
        b->hi.v[l] = sl_max(b->hi.v[l], p->v[l]);
    }
}

/* Boxes a and b come within grow of each other along every axis. */
static inline bool sl_box_meets(const sl_box *a, const sl_box *b, float grow)
{
    float gap[4];
    for (uint32_t l = 0; l < 4u; l++) {
        gap[l] = sl_max(a->lo.v[l] - b->hi.v[l], b->lo.v[l] - a->hi.v[l]);
    }
    return sl_max(gap[0], sl_max(gap[1], gap[2])) < grow;
}

/* Square of the largest |a - b| over two boxes, and of the smallest. */
static inline float sl_box_far_sq(const sl_box *a, const sl_box *b)
{
    sl_lane4 d;
    for (uint32_t l = 0; l < 4u; l++) {
        d.v[l] = sl_max(a->hi.v[l] - b->lo.v[l], b->hi.v[l] - a->lo.v[l]);
    }
    return sl_lane4_dot(&d, &d);
}

static inline float sl_box_near_sq(const sl_box *a, const sl_box *b)
{
    sl_lane4 d;
    for (uint32_t l = 0; l < 4u; l++) {
        d.v[l] = sl_max(
            0.0f, sl_max(a->lo.v[l] - b->hi.v[l], b->lo.v[l] - a->hi.v[l]));
    }
    return sl_lane4_dot(&d, &d);
}

/* ---------------------------------------------------------------------- */
/* Storage and topology                                                    */

void sl_near_size(sl_near *n, uint32_t vertex_capacity,
                  uint32_t triangle_capacity, uint32_t touch_capacity)
{
    memset(n, 0, sizeof(*n));
    if (touch_capacity > 0u) {
        n->vertex_capacity = vertex_capacity;
        n->triangle_capacity = triangle_capacity;
        n->touch_capacity = touch_capacity;
        n->guard_capacity = 2u * touch_capacity;
    }
}

void sl_near_layout(sl_near *n, unsigned char *base, size_t *cursor)
{
    const size_t v = n->vertex_capacity;
    const size_t t = n->triangle_capacity;
    n->tree.capacity = (uint32_t)t;
#define SL_TAKE(field, count)                                                  \
    n->field = sl_arena_take(base, cursor, (count), sizeof(*n->field))
    SL_TAKE(touch, n->touch_capacity);
    SL_TAKE(guard, n->guard_capacity);
    SL_TAKE(safe, v);
    SL_TAKE(start, v);
    SL_TAKE(moved, v);
    SL_TAKE(tree.node_first, 2u * t);
    SL_TAKE(tree.node_count_of, 2u * t);
    SL_TAKE(tree.perm, t);
    SL_TAKE(tree.centroid, t);
    SL_TAKE(node_box, 2u * t);
    SL_TAKE(node_moved, 2u * t);
    SL_TAKE(triangle_box, t);
    SL_TAKE(leaf_vertex_offset, 2u * t + 1u);
    SL_TAKE(leaf_vertex, v);
    SL_TAKE(leaf_edge_offset, 2u * t + 1u);
    SL_TAKE(leaf_edge, 6u * t);
    SL_TAKE(edge_box, 3u * t);
    SL_TAKE(patch_leaf_offset, 2u * t + 1u);
    SL_TAKE(patch_leaf, SL_PATCH_LEAVES * t);
    SL_TAKE(patch_vertex_offset, 2u * t + 1u);
    SL_TAKE(patch_vertex, SL_PATCH_VERTICES * t);
    SL_TAKE(leaf_cover_end, 2u * t);
    SL_TAKE(trial, v);
    SL_TAKE(push, v);
    SL_TAKE(block, 3u * v);
    SL_TAKE(slack, 2u * t);
    SL_TAKE(slack_found, 2u * t);
    SL_TAKE(room, 2u * t);
    SL_TAKE(leaf_of, t);
    SL_TAKE(stamp, v + 2u * t);
#undef SL_TAKE
}

/* The first triangle of a that also has b (any triangle of a when b == a)
 * and not `without`; UINT32_MAX when there is none. */
static uint32_t sl_first_triangle(const sl_world_state *s, uint32_t a,
                                  uint32_t b, uint32_t without)
{
    for (uint32_t r = s->vertex_triangle_offset[a];
         r < s->vertex_triangle_offset[a + 1u]; r++) {
        const uint32_t t = s->vertex_triangle[r] / 3u;
        const uint32_t *i = s->triangle_index + 3u * t;
        if ((i[0] == b || i[1] == b || i[2] == b) && i[0] != without &&
            i[1] != without && i[2] != without) {
            return t;
        }
    }
    return UINT32_MAX;
}

/* Adds the vertices of leaf o to patch k. */
static void sl_patch_add(sl_world_state *s, uint32_t k, uint32_t o,
                         uint32_t *vertices)
{
    sl_near *n = &s->global->near_cloth;
    const sl_bvh *b = &n->tree;
    for (uint32_t j = 0; j < 3u * b->node_count_of[o]; j++) {
        const uint32_t t = b->perm[b->node_first[o] + j / 3u];
        const uint32_t v = s->triangle_index[3u * t + j % 3u];
        if (n->stamp[v] != k) {
            n->stamp[v] = k;
            n->patch_vertex[(*vertices)++] = v;
        }
    }
}

static void sl_near_patches(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    const sl_bvh *b = &n->tree;
    uint32_t *seen_node = n->stamp + n->vertex_capacity;
    uint32_t leaves = 0;
    uint32_t vertices = 0;
    uint32_t left =
        3u * s->triangle_count; /* vertices of later leaves, at most */
    memset(n->stamp, 0xff,
           (n->vertex_capacity + 2u * n->triangle_capacity) *
               sizeof(*n->stamp));
    for (uint32_t k = 0; k < b->node_count; k++) {
        for (uint32_t j = 0; j < b->node_count_of[k]; j++) {
            n->leaf_of[b->perm[b->node_first[k] + j]] = k;
        }
    }
    for (uint32_t k = 0; k < b->node_count; k++) {
        n->patch_leaf_offset[k] = leaves;
        n->patch_vertex_offset[k] = vertices;
        n->slack[k] = 0.0f;
        n->slack_found[k] = 0.0f;
        n->room[k] = 0.0f;
        if (b->node_count_of[k] == 0u) {
            continue;
        }
        seen_node[k] = k;
        left -= 3u * b->node_count_of[k];
        sl_patch_add(s, k, k, &vertices);
        n->leaf_cover_end[k] = vertices;
        for (uint32_t j = 0; j < 3u * b->node_count_of[k]; j++) {
            const uint32_t t = b->perm[b->node_first[k] + j / 3u];
            const uint32_t v = s->triangle_index[3u * t + j % 3u];
            for (uint32_t r = s->vertex_triangle_offset[v];
                 r < s->vertex_triangle_offset[v + 1u]; r++) {
                const uint32_t o = n->leaf_of[s->vertex_triangle[r] / 3u];
                /* A pair of leaves left out for lack of room is searched as
                 * any other. What later leaves need stays free. */
                if (o > k && seen_node[o] != k &&
                    leaves < SL_PATCH_LEAVES * n->triangle_capacity &&
                    vertices + 3u * b->node_count_of[o] + left <=
                        SL_PATCH_VERTICES * n->triangle_capacity) {
                    seen_node[o] = k;
                    n->patch_leaf[leaves++] = o;
                    sl_patch_add(s, k, o, &vertices);
                }
            }
        }
    }
    n->patch_leaf_offset[b->node_count] = leaves;
    n->patch_vertex_offset[b->node_count] = vertices;
}

void sl_near_build(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    sl_bvh *b = &n->tree;
    for (uint32_t t = 0; t < s->triangle_count; t++) {
        const uint32_t *i = s->triangle_index + 3u * t;
        b->centroid[t] = sl_vec3_scale(
            sl_vec3_add(sl_vec3_add(s->position[i[0]], s->position[i[1]]),
                        s->position[i[2]]),
            1.0f / 3.0f);
    }
    sl_bvh_build(b, s->triangle_count);
    uint32_t vertices = 0;
    uint32_t edges = 0;
    for (uint32_t k = 0; k < b->node_count; k++) {
        n->leaf_vertex_offset[k] = vertices;
        n->leaf_edge_offset[k] = edges;
        for (uint32_t j = 0; j < b->node_count_of[k]; j++) {
            const uint32_t t = b->perm[b->node_first[k] + j];
            const uint32_t *i = s->triangle_index + 3u * t;
            for (uint32_t c = 0; c < 3u; c++) {
                const uint32_t p = i[c];
                const uint32_t q = i[(c + 1u) % 3u];
                if (sl_first_triangle(s, p, p, UINT32_MAX) == t) {
                    n->leaf_vertex[vertices++] = p;
                }
                if (sl_first_triangle(s, p, q, UINT32_MAX) == t) {
                    n->leaf_edge[2u * edges] = (p < q) ? p : q;
                    n->leaf_edge[2u * edges + 1u] = (p < q) ? q : p;
                    edges++;
                }
            }
        }
    }
    n->leaf_vertex_offset[b->node_count] = vertices;
    n->leaf_edge_offset[b->node_count] = edges;
    sl_near_patches(s);
    n->valid = false;
}

/* The box of a over triangle t. */
static inline sl_box sl_triangle_box(const sl_world_state *s, const sl_lane4 *a,
                                     uint32_t t)
{
    const uint32_t *i = s->triangle_index + 3u * t;
    sl_box b = sl_box_of(&a[i[0]]);
    sl_box_point(&b, &a[i[1]]);
    sl_box_point(&b, &a[i[2]]);
    return b;
}

/* Boxes of a per-vertex quantity over every node. */
static void sl_near_refit(const sl_near *n, const sl_lane4 *a, sl_box *node)
{
    const sl_bvh *b = &n->tree;
    for (uint32_t k = b->node_count; k-- > 0u;) {
        if (b->node_count_of[k] == 0u) {
            node[k] = node[b->node_first[k]];
            sl_box_add(&node[k], &node[b->node_first[k] + 1u]);
            continue;
        }
        const uint32_t first = n->patch_vertex_offset[k];
        sl_box box = sl_box_of(&a[n->patch_vertex[first]]);
        for (uint32_t j = first + 1u; j < n->leaf_cover_end[k]; j++) {
            sl_box_point(&box, &a[n->patch_vertex[j]]);
        }
        node[k] = box;
    }
}

/* Boxes at the detection: of nodes, triangles and edges. */
static void sl_near_boxes(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    sl_near_refit(n, n->safe, n->node_box);
    for (uint32_t j = 0; j < s->triangle_count; j++) {
        n->triangle_box[j] = sl_triangle_box(s, n->safe, n->tree.perm[j]);
    }
    for (uint32_t k = 0; k < n->leaf_edge_offset[n->tree.node_count]; k++) {
        n->edge_box[k] = sl_box_of(&n->safe[n->leaf_edge[2u * k]]);
        sl_box_point(&n->edge_box[k], &n->safe[n->leaf_edge[2u * k + 1u]]);
    }
}

/* ---------------------------------------------------------------------- */
/* Detection                                                               */

/* p lies in the offset block of vertex w (contact.h). Every primitive at w
 * then finds the same contact, so it counts once: for the smallest
 * neighbour of w other than skip0 and skip1, written to *first. */
static bool sl_near_vertex_feasible(const sl_world_state *s, sl_vec3 p,
                                    uint32_t w, uint32_t skip0, uint32_t skip1,
                                    uint32_t *first)
{
    const sl_lane4 *x = s->global->x;
    const sl_vec3 xw = sl_lane_get(&x[w]);
    const sl_vec3 d = sl_vec3_sub(p, xw);
    *first = UINT32_MAX;
    for (uint32_t r = s->vertex_triangle_offset[w];
         r < s->vertex_triangle_offset[w + 1u]; r++) {
        const uint32_t *i =
            s->triangle_index + 3u * (s->vertex_triangle[r] / 3u);
        for (uint32_t k = 0; k < 3u; k++) {
            if (i[k] == w) {
                continue;
            }
            if (sl_vec3_dot(d, sl_vec3_sub(xw, sl_lane_get(&x[i[k]]))) < 0.0f) {
                return false;
            }
            if (i[k] != skip0 && i[k] != skip1 && i[k] < *first) {
                *first = i[k];
            }
        }
    }
    return true;
}

static bool sl_near_edge_feasible(const sl_world_state *s, sl_vec3 p,
                                  uint32_t a, uint32_t b)
{
    const sl_lane4 *x = s->global->x;
    sl_vec3 opposite[2];
    uint32_t count = 0;
    for (uint32_t r = s->vertex_triangle_offset[a];
         r < s->vertex_triangle_offset[a + 1u] && count < 2u; r++) {
        const uint32_t *i =
            s->triangle_index + 3u * (s->vertex_triangle[r] / 3u);
        if (i[0] != b && i[1] != b && i[2] != b) {
            continue;
        }
        for (uint32_t k = 0; k < 3u; k++) {
            if (i[k] != a && i[k] != b) {
                opposite[count++] = sl_lane_get(&x[i[k]]);
            }
        }
    }
    return sl_edge_block_contains(p, sl_lane_get(&x[a]), sl_lane_get(&x[b]),
                                  opposite, count);
}

/* sep without its part along the edge from a to b. */
static sl_vec3 sl_near_across(sl_vec3 sep, sl_vec3 a, sl_vec3 b)
{
    const sl_vec3 e = sl_vec3_sub(b, a);
    const float length_sq = sl_vec3_length_sq(e);
    return (length_sq > 0.0f)
               ? sl_vec3_mul_add(sep, e, -sl_vec3_dot(sep, e) / length_sq)
               : sep;
}

/* The unit vector along n, on the side of sep; along sep if n is zero. */
static sl_vec3 sl_near_toward(sl_vec3 n, sl_vec3 sep)
{
    if (!(sl_vec3_length_sq(n) > 0.0f)) {
        n = sep;
    }
    const float length = sl_vec3_length(n);
    return sl_vec3_scale(n, (sl_vec3_dot(n, sep) < 0.0f) ? -1.0f / length
                                                         : 1.0f / length);
}

/* How far apart the plane's normal holds the two sides of a pair. Never more
 * than their distance, and a limit on it is safe whatever the normal. */
static float sl_near_gap(const sl_world_state *s, bool edges,
                         const uint32_t v[4], sl_vec3 normal)
{
    const sl_lane4 *x = s->global->x;
    const sl_vec3 x0 = sl_lane_get(&x[v[0]]);
    float along[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    for (uint32_t j = 1; j < 4u; j++) {
        along[j] = sl_vec3_dot(normal, sl_vec3_sub(sl_lane_get(&x[v[j]]), x0));
    }
    const float high = sl_max(along[2], along[3]);
    return edges ? sl_min(0.0f, along[1]) - high : -sl_max(along[1], high);
}

/* Records a pair at distance d along the unit vector normal, as a limit and,
 * when share > 0, as a contact. */
static void sl_near_add(sl_world_state *s, bool edges, const uint32_t v[4],
                        const float w[4], sl_vec3 normal, float d, float share)
{
    sl_near *n = &s->global->near_cloth;
    d = sl_max(0.0f, sl_min(d, sl_near_gap(s, edges, v, normal)));
    n->closest = sl_min(n->closest, d);
    if (n->face_count + n->edge_count < n->guard_capacity) {
        sl_guard *g = edges ? &n->guard[n->guard_capacity - ++n->edge_count]
                            : &n->guard[n->face_count++];
        memcpy(g->vertex, v, sizeof(g->vertex));
        g->normal = (sl_lane4){ { normal.x, normal.y, normal.z, d } };
    } else {
        /* Still safe: this pair now limits all motion near it. */
        n->apart = sl_min(n->apart, d);
        n->apart_patch = sl_min(n->apart_patch, d);
        s->self_dropped++;
    }
    if (!(share > 0.0f)) {
        return;
    }
    if (n->touch_count == n->touch_capacity) {
        s->self_dropped++;
        return;
    }
    const sl_cloth_record *a = &s->cloths[s->vertex_cloth[v[0]]];
    const sl_cloth_record *b = &s->cloths[s->vertex_cloth[v[3]]];
    sl_touch *t = &n->touch[n->touch_count++];
    memcpy(t->vertex, v, sizeof(t->vertex));
    memcpy(t->weight, w, sizeof(t->weight));
    t->normal = (sl_lane4){ { normal.x, normal.y, normal.z, 0.0f } };
    t->share = share;
    t->edges = edges;
    t->radius = a->thickness + b->thickness;
    t->friction = sqrtf(a->friction * b->friction);
    t->grip = 0.0f;
}

static void sl_near_face(sl_world_state *s, uint32_t v, uint32_t t)
{
    sl_near *n = &s->global->near_cloth;
    const sl_lane4 *x = s->global->x;
    const uint32_t *i = s->triangle_index + 3u * t;
    if (i[0] == v || i[1] == v || i[2] == v) {
        return;
    }
    const sl_vec3 p = sl_lane_get(&x[v]);
    const sl_vec3 q[3] = { sl_lane_get(&x[i[0]]), sl_lane_get(&x[i[1]]),
                           sl_lane_get(&x[i[2]]) };
    const sl_triangle_closest c =
        sl_triangle_closest_point(p, q[0], q[1], q[2]);
    if (!(c.distance < n->query)) {
        n->nearest = sl_min(n->nearest, c.distance);
        return;
    }
    sl_vec3 sep = sl_vec3_zero();
    for (uint32_t k = 0; k < 3u; k++) {
        sep = sl_vec3_mul_add(sep, sl_vec3_sub(p, q[k]), c.bary[k]);
    }
    float share = 0.0f;
    if (c.distance > 0.0f) {
        /* Rounding in the closest point tilts sep, and the closer the sides
         * the more. Cloth that slides along a tilted plane gets through. */
        sl_vec3 normal = sep;
        uint32_t first = t;
        bool on = true;
        if (c.kind == SL_FEATURE_FACE) {
            normal =
                sl_vec3_cross(sl_vec3_sub(q[1], q[0]), sl_vec3_sub(q[2], q[0]));
        } else if (c.kind == SL_FEATURE_VERTEX) {
            uint32_t unused;
            on = sl_near_vertex_feasible(s, p, i[c.a], v, v, &unused);
            first = sl_first_triangle(s, i[c.a], i[c.a], v);
        } else if (c.kind == SL_FEATURE_EDGE) {
            normal = sl_near_across(sep, sl_lane_get(&x[i[c.a]]),
                                    sl_lane_get(&x[i[c.b]]));
            on = sl_near_edge_feasible(s, p, i[c.a], i[c.b]);
            first = sl_first_triangle(s, i[c.a], i[c.b], v);
        }
        sep = sl_near_toward(normal, sep);
        share = (on && first == t) ? 1.0f : 0.0f;
    }
    const uint32_t vertex[4] = { v, i[0], i[1], i[2] };
    const float weight[4] = { 1.0f, -c.bary[0], -c.bary[1], -c.bary[2] };
    sl_near_add(s, false, vertex, weight, sep, c.distance, share);
}

/* What the edge (e0, e1), with its point p, gets from the other edge (f0,
 * f1), whose closest point is at parameter t: 1/2 for a contact. */
static float sl_near_side(const sl_world_state *s, sl_vec3 p, uint32_t e0,
                          uint32_t e1, uint32_t f0, uint32_t f1, float t)
{
    if (t > 0.0f && t < 1.0f) {
        return 0.5f;
    }
    uint32_t first;
    const uint32_t w = (t <= 0.0f) ? f0 : f1;
    const uint32_t other = (t <= 0.0f) ? f1 : f0;
    return (sl_near_vertex_feasible(s, p, w, e0, e1, &first) && first == other)
               ? 0.5f
               : 0.0f;
}

static void sl_near_edges(sl_world_state *s, const uint32_t *e,
                          const uint32_t *f)
{
    sl_near *n = &s->global->near_cloth;
    const sl_lane4 *x = s->global->x;
    if (f[0] == e[0] || f[0] == e[1] || f[1] == e[0] || f[1] == e[1]) {
        return;
    }
    const sl_vec3 p[2] = { sl_lane_get(&x[e[0]]), sl_lane_get(&x[e[1]]) };
    const sl_vec3 q[2] = { sl_lane_get(&x[f[0]]), sl_lane_get(&x[f[1]]) };
    float a;
    float b;
    sl_segment_closest_params(p[0], p[1], q[0], q[1], &a, &b);
    const sl_vec3 pc = sl_vec3_lerp(p[0], p[1], a);
    const sl_vec3 qc = sl_vec3_lerp(q[0], q[1], b);
    sl_vec3 sep = sl_vec3_sub(pc, qc);
    const float d = sl_vec3_length(sep);
    if (!(d < n->query)) {
        n->nearest = sl_min(n->nearest, d);
        return;
    }
    float share = 0.0f;
    if (d > 0.0f) {
        /* As for a face. Nearly parallel edges have no common normal, but
         * across one is then across the other. */
        const bool on_e = a > 0.0f && a < 1.0f;
        const bool on_f = b > 0.0f && b < 1.0f;
        const sl_vec3 u = sl_vec3_sub(p[1], p[0]);
        const sl_vec3 w = sl_vec3_sub(q[1], q[0]);
        sl_vec3 normal = sl_vec3_cross(u, w);
        if (!on_e || !on_f ||
            sl_vec3_length_sq(normal) <= SL_NEAR_PARALLEL_SQ *
                                             sl_vec3_length_sq(u) *
                                             sl_vec3_length_sq(w)) {
            normal = on_e ? sl_near_across(sep, p[0], p[1]) : sep;
            normal = on_f ? sl_near_across(normal, q[0], q[1]) : normal;
        }
        sep = sl_near_toward(normal, sep);
        share = sl_near_side(s, pc, e[0], e[1], f[0], f[1], b) +
                sl_near_side(s, qc, f[0], f[1], e[0], e[1], a);
    }
    const uint32_t vertex[4] = { e[0], e[1], f[0], f[1] };
    const float weight[4] = { 1.0f - a, a, b - 1.0f, -b };
    sl_near_add(s, true, vertex, weight, sep, d, share);
}

/* The vertices of leaf a against the triangles of leaf b. */
static void sl_near_leaf_faces(sl_world_state *s, uint32_t a, uint32_t b)
{
    sl_near *n = &s->global->near_cloth;
    const uint32_t first = n->tree.node_first[b];
    const uint32_t end = first + n->tree.node_count_of[b];
    for (uint32_t k = n->leaf_vertex_offset[a];
         k < n->leaf_vertex_offset[a + 1u]; k++) {
        const uint32_t v = n->leaf_vertex[k];
        const sl_box p = sl_box_of(&s->global->x[v]);
        if (!sl_box_meets(&p, &n->node_box[b], n->reach)) {
            continue;
        }
        for (uint32_t j = first; j < end; j++) {
            if (sl_box_meets(&p, &n->triangle_box[j], n->reach)) {
                sl_near_face(s, v, n->tree.perm[j]);
            }
        }
    }
}

/* Lists leaf a's edges that come near leaf b, with their boxes. */
static uint32_t sl_near_leaf_edges(const sl_world_state *s, uint32_t a,
                                   uint32_t b, const uint32_t **edge,
                                   sl_box *box)
{
    const sl_near *n = &s->global->near_cloth;
    uint32_t count = 0;
    for (uint32_t k = n->leaf_edge_offset[a]; k < n->leaf_edge_offset[a + 1u];
         k++) {
        edge[count] = n->leaf_edge + 2u * k;
        box[count] = n->edge_box[k];
        count += sl_box_meets(&box[count], &n->node_box[b], n->reach) ? 1u : 0u;
    }
    return count;
}

static void sl_near_leaves(sl_world_state *s, uint32_t a, uint32_t b)
{
    const float query = s->global->near_cloth.reach;
    const uint32_t *ea[3u * SL_BVH_LEAF_MAX + 1u];
    const uint32_t *eb[3u * SL_BVH_LEAF_MAX + 1u];
    sl_box ba[3u * SL_BVH_LEAF_MAX + 1u];
    sl_box bb[3u * SL_BVH_LEAF_MAX + 1u];
    sl_near_leaf_faces(s, a, b);
    const uint32_t na = sl_near_leaf_edges(s, a, b, ea, ba);
    if (a == b) {
        for (uint32_t i = 0; i < na; i++) {
            for (uint32_t j = i + 1u; j < na; j++) {
                if (sl_box_meets(&ba[i], &ba[j], query)) {
                    sl_near_edges(s, ea[i], ea[j]);
                }
            }
        }
        return;
    }
    sl_near_leaf_faces(s, b, a);
    const uint32_t nb = sl_near_leaf_edges(s, b, a, eb, bb);
    for (uint32_t i = 0; i < na; i++) {
        for (uint32_t j = 0; j < nb; j++) {
            if (sl_box_meets(&ba[i], &bb[j], query)) {
                sl_near_edges(s, ea[i], eb[j]);
            }
        }
    }
}

/* Node pairs still to visit, for walks over pairs of nodes. */
typedef struct sl_node_pairs {
    uint32_t pair[SL_BVH_PAIR_STACK_MAX][2];
    uint32_t count;
} sl_node_pairs;

static void sl_node_push(sl_node_pairs *p, uint32_t a, uint32_t b)
{
    SL_ASSERT(p->count < SL_BVH_PAIR_STACK_MAX);
    p->pair[p->count][0] = a;
    p->pair[p->count][1] = b;
    p->count++;
}

/* Replaces the pair (a, b), not both leaves, by the pairs of its children. */
static void sl_node_split(sl_node_pairs *p, const sl_bvh *t, uint32_t a,
                          uint32_t b)
{
    if (a == b) {
        const uint32_t f = t->node_first[a];
        sl_node_push(p, f, f);
        sl_node_push(p, f + 1u, f + 1u);
        sl_node_push(p, f, f + 1u);
        return;
    }
    /* The larger node, which is the one with the smaller index, or the one
     * that is not a leaf. */
    const bool first =
        t->node_count_of[b] > 0u || (t->node_count_of[a] == 0u && a < b);
    const uint32_t f = t->node_first[first ? a : b];
    sl_node_push(p, first ? f : a, first ? b : f);
    sl_node_push(p, first ? f + 1u : a, first ? b : f + 1u);
}

/* How far patch k deformed since the last detection: no two of its points
 * came closer than this. Any rigid motion is free: taking points y to
 * y + c + w x y never brings two closer, so only what differs from that
 * counts, and it is linear over each triangle. */
static float sl_patch_strain(const sl_near *n, uint32_t k)
{
    const uint32_t *v = n->patch_vertex + n->patch_vertex_offset[k];
    const uint32_t count =
        n->patch_vertex_offset[k + 1u] - n->patch_vertex_offset[k];
    sl_vec3 x0 = sl_vec3_zero();
    sl_vec3 u0 = sl_vec3_zero();
    for (uint32_t j = 0; j < count; j++) {
        x0 = sl_vec3_add(x0, sl_lane_get(&n->safe[v[j]]));
        u0 = sl_vec3_add(u0, sl_lane_get(&n->moved[v[j]]));
    }
    x0 = sl_vec3_scale(x0, 1.0f / (float)count);
    u0 = sl_vec3_scale(u0, 1.0f / (float)count);
    /* Least squares for w: sum (|y|^2 I - y y^T) w = sum y x u. */
    sl_mat3 a = sl_mat3_diagonal(0.0f);
    sl_vec3 b = sl_vec3_zero();
    float trace = 0.0f;
    for (uint32_t j = 0; j < count; j++) {
        const sl_vec3 y = sl_vec3_sub(sl_lane_get(&n->safe[v[j]]), x0);
        const sl_vec3 u = sl_vec3_sub(sl_lane_get(&n->moved[v[j]]), u0);
        trace += sl_vec3_length_sq(y);
        a = sl_mat3_mul_add(a, sl_mat3_outer(y, y), -1.0f);
        b = sl_vec3_add(b, sl_vec3_cross(y, u));
    }
    a = sl_mat3_add(a, sl_mat3_diagonal(1.001f * trace));
    sl_vec3 w;
    if (!sl_mat3_solve(a, b, 0.0f, &w)) {
        w = sl_vec3_zero();
    }
    float worst = 0.0f;
    for (uint32_t j = 0; j < count; j++) {
        const sl_vec3 y = sl_vec3_sub(sl_lane_get(&n->safe[v[j]]), x0);
        const sl_vec3 u = sl_vec3_sub(sl_lane_get(&n->moved[v[j]]), u0);
        const sl_vec3 e = sl_vec3_sub(u, sl_vec3_cross(w, y));
        worst = sl_max(worst, sl_vec3_length_sq(e));
    }
    return 2.0f * sqrtf(worst);
}

/* Takes what every patch deformed from its slack. */
static void sl_patch_age(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    for (uint32_t i = 0; i < s->vertex_count; i++) {
        for (uint32_t l = 0; l < 4u; l++) {
            n->moved[i].v[l] = s->global->x[i].v[l] - n->safe[i].v[l];
        }
    }
    sl_near_refit(n, n->moved, n->node_moved);
    for (uint32_t k = 0; k < n->tree.node_count; k++) {
        if (!(n->slack[k] > 0.0f)) {
            continue;
        }
        sl_box all = n->node_moved[k];
        for (uint32_t q = n->patch_leaf_offset[k];
             q < n->patch_leaf_offset[k + 1u]; q++) {
            sl_box_add(&all, &n->node_moved[n->patch_leaf[q]]);
        }
        float strain = sqrtf(sl_box_far_sq(&all, &all));
        if (strain > 0.1f * n->slack[k]) {
            strain = sl_min(strain, sl_patch_strain(n, k));
        }
        n->slack[k] = sl_max(n->slack[k] - strain, 0.0f);
        n->room[k] = n->slack[k];
    }
}

/* Searches the patches that may have come within the query radius. */
static void sl_patch_search(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    const float query = n->query;
    /* Within a patch cloth moves together, so a smaller margin does. On
     * fine cloth a flat patch is within the whole query radius of itself. */
    n->query = query - (1.0f - SL_PATCH_MARGIN) * n->margin;
    n->apart_patch = sl_min(n->apart_patch, n->query);
    n->reach = n->query + SL_PATCH_REACH;
    for (uint32_t k = 0; k < n->tree.node_count; k++) {
        if (n->tree.node_count_of[k] == 0u) {
            continue;
        }
        /* Searching before it runs out keeps the limits loose. */
        if (n->slack[k] > 0.5f * n->slack_found[k]) {
            continue;
        }
        n->nearest = n->reach;
        const uint32_t dropped = s->self_dropped;
        const uint32_t found = n->face_count + n->edge_count + s->self_dropped;
        sl_near_leaves(s, k, k);
        for (uint32_t q = n->patch_leaf_offset[k];
             q < n->patch_leaf_offset[k + 1u]; q++) {
            sl_near_leaves(s, k, n->patch_leaf[q]);
        }
        /* Rounding could take the last of it. */
        const float left = n->nearest - n->query - 4.0f * n->floor;
        n->room[k] = sl_max(left, 0.0f);
        n->slack[k] = n->room[k];
        if (n->face_count + n->edge_count + s->self_dropped > found) {
            n->slack[k] = 0.0f;
        }
        /* Dropped pairs are closer than any not found. */
        n->room[k] = (s->self_dropped > dropped) ? 0.0f : n->room[k];
        n->slack_found[k] = n->slack[k];
    }
    n->query = query;
    n->reach = query;
}

static bool sl_patch_has(const sl_near *n, uint32_t a, uint32_t b)
{
    const uint32_t low = (a < b) ? a : b;
    const uint32_t high = (a < b) ? b : a;
    for (uint32_t q = n->patch_leaf_offset[low];
         q < n->patch_leaf_offset[low + 1u]; q++) {
        if (n->patch_leaf[q] == high) {
            return true;
        }
    }
    return low == high;
}

static inline sl_lane4 sl_touch_slip(const sl_world_state *s,
                                     const sl_touch *t);

/* Gap of every contact when the substep began, along its present normal. */
static void sl_near_base(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    for (uint32_t k = 0; k < n->touch_count; k++) {
        sl_touch *t = &n->touch[k];
        sl_lane4 sep = { { 0.0f, 0.0f, 0.0f, 0.0f } };
        /* Relative to vertex 0: the weights sum to zero. */
        const sl_lane4 *x0 = &n->start[t->vertex[0]];
        for (uint32_t j = 1; j < 4u; j++) {
            const sl_lane4 *x = &n->start[t->vertex[j]];
            for (uint32_t l = 0; l < 4u; l++) {
                sep.v[l] += t->weight[j] * (x->v[l] - x0->v[l]);
            }
        }
        t->base = sl_lane4_dot(&t->normal, &sep);
        float mass = 0.0f;
        for (uint32_t j = 0; j < 4u; j++) {
            mass += 0.25f * s->mass[t->vertex[j]];
        }
        t->stiffness = SL_NEAR_STIFFNESS * mass / (n->h * n->h);
        t->slip = sl_touch_slip(s, t);
    }
}

/* Detection at g->x, which must be free of crossings. */
static void sl_near_detect(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    float thickness = 0.0f;
    for (uint32_t c = 0; c < s->cloth_count; c++) {
        thickness = sl_max(thickness, s->cloths[c].thickness);
    }
    if (n->valid) {
        sl_patch_age(s);
    }
    n->margin = sl_max(SL_NEAR_MARGIN_MIN, sl_min(n->pace, SL_NEAR_MARGIN_MAX));
    n->query = 2.0f * thickness + n->margin;
    n->apart = n->query;
    n->apart_patch = n->query;
    n->closest = n->query;
    n->age = 0u;
    n->touch_count = 0u;
    n->face_count = 0u;
    n->edge_count = 0u;
    n->stale = false;
    n->fresh = true;
    n->used = 0.0f;
    n->valid = true;
    s->self_detections++;
    memcpy(n->safe, s->global->x, s->vertex_count * sizeof(*n->safe));
    sl_near_boxes(s);
    float scale = 0.0f; /* largest coordinate */
    for (uint32_t l = 0; l < 3u; l++) {
        scale = sl_max(scale,
                       sl_max(-n->node_box[0].lo.v[l], n->node_box[0].hi.v[l]));
    }
    n->floor = SL_NEAR_FLOOR_ULPS * FLT_EPSILON * scale;
    sl_patch_search(s);
    sl_node_pairs todo;
    todo.count = 0u;
    sl_node_push(&todo, 0u, 0u);
    while (todo.count > 0u) {
        todo.count--;
        const uint32_t a = todo.pair[todo.count][0];
        const uint32_t b = todo.pair[todo.count][1];
        if (!sl_box_meets(&n->node_box[a], &n->node_box[b], n->query)) {
            continue;
        }
        if (n->tree.node_count_of[a] > 0u && n->tree.node_count_of[b] > 0u) {
            if (!sl_patch_has(n, a, b)) {
                sl_near_leaves(s, a, b);
            }
        } else {
            sl_node_split(&todo, &n->tree, a, b);
        }
    }
    sl_near_base(s);
}

void sl_near_begin(sl_world_state *s, float h)
{
    sl_global *g = s->global;
    sl_near *n = &g->near_cloth;
    n->h = h;
    for (uint32_t i = 0; i < s->vertex_count; i++) {
        const sl_vec3 x = s->position_start[i];
        n->start[i] = (sl_lane4){ { x.x, x.y, x.z, 0.0f } };
    }
    if (!n->valid) {
        sl_near_detect(s);
    } else {
        n->age++;
    }
    sl_near_limit(s, NULL);
    sl_near_accept(s);
    if (!sl_near_refresh(s)) {
        sl_near_base(s);
    }
    (void)sl_near_load(s);
}

bool sl_near_refresh(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    if (!n->stale) {
        return false;
    }
    n->pace = (n->travel > n->margin)
                  ? SL_NEAR_PERIOD * n->travel / (float)(n->age + 1u)
                  : 0.0f;
    sl_near_detect(s);
    return true;
}

/* ---------------------------------------------------------------------- */
/* Limits                                                                  */

/* Boxes of the motion of leaf k's triangles. */
static void sl_leaf_moved(const sl_world_state *s, uint32_t k, sl_box *box)
{
    const sl_near *n = &s->global->near_cloth;
    for (uint32_t j = 0; j < n->tree.node_count_of[k]; j++) {
        box[j] = sl_triangle_box(s, n->moved,
                                 n->tree.perm[n->tree.node_first[k] + j]);
    }
}

/* The share of their room that triangles of leaves a and b used: relative
 * motion over the distance of the two, or over what pairs not found keep.
 * Only what exceeds `least` is found. */
static float sl_leaf_used(const sl_world_state *s, uint32_t a, uint32_t b,
                          float least)
{
    const sl_near *n = &s->global->near_cloth;
    sl_box moved[2][SL_BVH_LEAF_MAX];
    sl_leaf_moved(s, a, moved[0]);
    sl_leaf_moved(s, b, moved[1]);
    const sl_bvh *t = &n->tree;
    const uint32_t af = t->node_first[a];
    const uint32_t bf = t->node_first[b];
    const float apart = n->apart_patch - n->floor;
    float used = least;
    for (uint32_t i = af; i < af + t->node_count_of[a]; i++) {
        for (uint32_t j = (a == b) ? i + 1u : bf; j < bf + t->node_count_of[b];
             j++) {
            const float move =
                sl_box_far_sq(&moved[0][i - af], &moved[1][j - bf]);
            const float limit = used * SL_NEAR_RELAXATION;
            if (move <= limit * limit * apart * apart) {
                continue;
            }
            const float room =
                sl_max(apart, sqrtf(sl_box_near_sq(&n->triangle_box[i],
                                                   &n->triangle_box[j])) -
                                  n->floor);
            used = sl_max(used, sqrtf(move) / (SL_NEAR_RELAXATION * room));
        }
    }
    return used;
}

/* Largest relative motion since the last detection between triangles that
 * could have come within `reach` of each other, when above *across; and for
 * those sharing a patch, the share of its room used, when above *within. */
static void sl_near_motion(const sl_world_state *s, float reach, float *across,
                           float *within)
{
    const sl_near *n = &s->global->near_cloth;
    const sl_bvh *t = &n->tree;
    sl_near_refit(n, n->moved, n->node_moved);
    sl_node_pairs todo;
    todo.count = 0u;
    sl_node_push(&todo, 0u, 0u);
    while (todo.count > 0u) {
        todo.count--;
        const uint32_t a = todo.pair[todo.count][0];
        const uint32_t b = todo.pair[todo.count][1];
        const float far_sq =
            sl_box_far_sq(&n->node_moved[a], &n->node_moved[b]);
        const float skip = sl_min(*across, *within * SL_NEAR_RELAXATION *
                                               (n->apart_patch - n->floor));
        if (far_sq <= skip * skip) {
            continue;
        }
        const float far = sqrtf(far_sq) + reach;
        if (sl_box_near_sq(&n->node_box[a], &n->node_box[b]) >= far * far) {
            continue;
        }
        if (t->node_count_of[a] == 0u || t->node_count_of[b] == 0u) {
            sl_node_split(&todo, t, a, b);
            continue;
        }
        if (sl_patch_has(n, a, b)) {
            /* Neighbours: only deformation brings them closer. */
            const uint32_t k = (a < b) ? a : b;
            const float room =
                SL_NEAR_RELAXATION * (n->apart_patch - n->floor + n->room[k]);
            if (far_sq > *within * *within * room * room) {
                const float used = sl_patch_strain(n, k) / room;
                if (used > *within) {
                    *within = sl_min(used, sl_leaf_used(s, a, b, *within));
                }
            }
            continue;
        }
        float *worst = across;
        if (far_sq <= *worst * *worst) {
            continue;
        }
        const uint32_t af = t->node_first[a];
        const uint32_t bf = t->node_first[b];
        sl_box moved[2][SL_BVH_LEAF_MAX];
        sl_leaf_moved(s, a, moved[0]);
        sl_leaf_moved(s, b, moved[1]);
        for (uint32_t i = af; i < af + t->node_count_of[a]; i++) {
            for (uint32_t j = (a == b) ? i + 1u : bf;
                 j < bf + t->node_count_of[b]; j++) {
                const float sq =
                    sl_box_far_sq(&moved[0][i - af], &moved[1][j - bf]);
                if (sq <= *worst * *worst) {
                    continue;
                }
                const float move = sqrtf(sq);
                if (sl_box_near_sq(&n->triangle_box[i], &n->triangle_box[j]) <
                    (move + reach) * (move + reach)) {
                    *worst = move;
                }
            }
        }
    }
}

/* How much closer guard g's sides came; per vertex, and the two extremes. */
static inline float sl_guard_came(const sl_near *n, const sl_guard *g,
                                  bool edges, float along[4], float *low,
                                  float *high)
{
    for (uint32_t j = 0; j < 4u; j++) {
        along[j] = sl_lane4_dot(&g->normal, &n->moved[g->vertex[j]]);
    }
    *low = edges ? sl_min(along[0], along[1]) : along[0];
    *high = sl_max(along[2], along[3]);
    *high = edges ? *high : sl_max(*high, along[1]);
    return *high - *low;
}

static inline float sl_guard_room(const sl_near *n, const sl_guard *g)
{
    return SL_NEAR_RELAXATION * sl_max(g->normal.v[3] - n->floor, 0.0f);
}

/* Moves the sides of every pair that came too close apart, half each.
 * Returns how many did. */
static uint32_t sl_guard_pass(sl_world_state *s, sl_guard *guard,
                              uint32_t count, bool edges)
{
    sl_near *n = &s->global->near_cloth;
    uint32_t hits = 0;
    for (uint32_t k = 0; k < count; k++) {
        const sl_guard *g = &guard[k];
        float along[4];
        float low;
        float high;
        const float came = sl_guard_came(n, g, edges, along, &low, &high);
        /* A little more than needed, so that few passes settle it. */
        const float excess = came - 0.95f * sl_guard_room(n, g);
        if (!(excess > 0.05f * came) && !(came > sl_guard_room(n, g))) {
            continue;
        }
        hits++;
        low += 0.5f * excess;
        high -= 0.5f * excess;
        for (uint32_t j = 0; j < 4u; j++) {
            const uint32_t v = g->vertex[j];
            const bool above = j == 0u || (edges && j == 1u);
            const float by = above ? sl_max(low - along[j], 0.0f)
                                   : sl_min(high - along[j], 0.0f);
            for (uint32_t l = 0; s->pinned[v] == 0u && l < 3u; l++) {
                n->moved[v].v[l] += by * g->normal.v[l];
            }
        }
    }
    return hits;
}

/* Every limit is met at g->x again. */
static bool sl_guards_met(const sl_near *n, const sl_guard *guard,
                          uint32_t count, bool edges)
{
    for (uint32_t k = 0; k < count; k++) {
        float along[4];
        float low;
        float high;
        if (sl_guard_came(n, &guard[k], edges, along, &low, &high) >
            sl_guard_room(n, &guard[k])) {
            return false;
        }
    }
    return true;
}

void sl_near_limit(sl_world_state *s, const sl_lane4 *last)
{
    sl_global *g = s->global;
    sl_near *n = &g->near_cloth;
    sl_guard *edge = n->guard + (n->guard_capacity - n->edge_count);
    sl_box all = { { { 0.0f, 0.0f, 0.0f, 0.0f } },
                   { { 0.0f, 0.0f, 0.0f, 0.0f } } };
    for (uint32_t i = 0; i < s->vertex_count; i++) {
        for (uint32_t l = 0; l < 4u; l++) {
            n->moved[i].v[l] = g->x[i].v[l] - n->safe[i].v[l];
        }
        if (i == 0u) {
            all = sl_box_of(&n->moved[0]);
        } else {
            sl_box_point(&all, &n->moved[i]);
        }
    }
    /* No two vertices moved further apart than this. */
    const float far = sqrtf(sl_box_far_sq(&all, &all));
    uint32_t hits = 0;
    bool met = true;
    for (uint32_t pass = 0;
         pass < SL_NEAR_PASSES &&
         far > 0.95f * SL_NEAR_RELAXATION * (n->closest - n->floor);
         pass++) {
        const uint32_t now = sl_guard_pass(s, n->guard, n->face_count, false) +
                             sl_guard_pass(s, edge, n->edge_count, true);
        if (now == 0u) {
            break;
        }
        hits = (pass == 0u) ? now : hits;
        if (pass + 1u == SL_NEAR_PASSES) {
            met = sl_guards_met(n, n->guard, n->face_count, false) &&
                  sl_guards_met(n, edge, n->edge_count, true);
        }
    }
    s->self_bound_hits += hits;
    n->pushed = hits > 0u;
    const float most = SL_NEAR_RELAXATION * (n->apart - n->floor);
    const float patch = SL_NEAR_RELAXATION * (n->apart_patch - n->floor);
    float motion = sl_min(n->margin, most);
    float within = (patch > 0.0f) ? 0.0f : 1.0f;
    if (hits == 0u && far <= sl_min(motion, patch)) {
        motion = far;
        within = (patch > 0.0f) ? far / patch : 1.0f;
    } else {
        within = 0.5f;
        sl_near_motion(s, n->query - n->margin, &motion, &within);
    }
    /* Share of the room used, at least. */
    const float used = sl_max((most > 0.0f) ? motion / most : FLT_MAX, within);
    n->used_now = used;
    if (used > 1.0f || !met) {
        /* Every limit bounds a norm of relative motion, or its part along a
         * normal, so what share of the way from the last position they allow
         * follows from what both ends use. That is also a shorter move, which
         * moving the cloth apart afterwards would not be. */
        const float before = (last != NULL) ? sl_min(n->used, 1.0f) : 0.0f;
        const float keep = met ? (1.0f - before) / (used - before) : 0.0f;
        for (uint32_t i = 0; i < s->vertex_count; i++) {
            for (uint32_t l = 0; s->pinned[i] == 0u && l < 4u; l++) {
                const float from =
                    (last != NULL) ? last[i].v[l] - n->safe[i].v[l] : 0.0f;
                n->moved[i].v[l] = from + keep * (n->moved[i].v[l] - from);
            }
        }
        n->used_now = 1.0f;
        n->stale = true;
    }
    if (hits > 0u || used > 1.0f || !met) {
        for (uint32_t i = 0; i < s->vertex_count; i++) {
            for (uint32_t l = 0; s->pinned[i] == 0u && l < 4u; l++) {
                g->x[i].v[l] = n->safe[i].v[l] + n->moved[i].v[l];
            }
        }
    }
    n->travel = motion;
    n->moved_far = motion > n->margin ||
                   (float)hits > SL_NEAR_HIT_SHARE * (float)s->vertex_count;
}

void sl_near_accept(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    n->used = n->used_now;
    n->stale = n->stale || n->moved_far;
    n->fresh = false;
}

bool sl_near_renew(sl_world_state *s)
{
    /* A pair at its limit is pushed back a little further than that, so a
     * position at the limit cannot be left by a short move. Where pairs were
     * just found they have all their room. */
    sl_near *n = &s->global->near_cloth;
    if (n->fresh || !(n->pushed || n->stale)) {
        return false;
    }
    n->stale = true;
    return true;
}

/* ---------------------------------------------------------------------- */
/* Contact and friction                                                    */

/* Relative motion of contact t's sides since the substep began. */
static inline sl_lane4 sl_touch_slip(const sl_world_state *s, const sl_touch *t)
{
    const sl_lane4 *x = s->global->x;
    const sl_lane4 *start = s->global->near_cloth.start;
    sl_lane4 slip = { { 0.0f, 0.0f, 0.0f, 0.0f } };
    for (uint32_t j = 0; j < 4u; j++) {
        const sl_lane4 *a = &x[t->vertex[j]];
        const sl_lane4 *b = &start[t->vertex[j]];
        for (uint32_t l = 0; l < 4u; l++) {
            slip.v[l] += t->weight[j] * (a->v[l] - b->v[l]);
        }
    }
    return slip;
}

/* How deep the sides are within the radius, m; 0 when they are not. */
static inline float sl_touch_depth(const sl_touch *t)
{
    const float gap = t->base + sl_lane4_dot(&t->normal, &t->slip);
    return sl_max(t->radius - gap, 0.0f);
}

/* Friction at the slip: a spring of t->stiffness that gives way at the grip.
 * Returns its secant stiffness and writes the slip along the plane. */
static inline float sl_touch_drag(const sl_touch *t, sl_lane4 *along,
                                  float *length)
{
    const float out = sl_lane4_dot(&t->normal, &t->slip);
    for (uint32_t l = 0; l < 4u; l++) {
        along->v[l] = t->slip.v[l] - out * t->normal.v[l];
    }
    *length = sqrtf(sl_lane4_dot(along, along));
    return (t->stiffness * *length <= t->grip) ? t->stiffness
                                               : t->grip / *length;
}

/* Adds friction's gradient over the separation to f; returns its energy. */
static inline float sl_touch_friction(const sl_touch *t, sl_lane4 *f)
{
    if (!(t->grip > 0.0f)) {
        return 0.0f;
    }
    sl_lane4 along;
    float length;
    const float pull = sl_touch_drag(t, &along, &length);
    for (uint32_t l = 0; l < 4u; l++) {
        f->v[l] += pull * along.v[l];
    }
    return (pull < t->stiffness)
               ? t->grip * (length - 0.5f * t->grip / t->stiffness)
               : 0.5f * t->stiffness * length * length;
}

/* Adds the gradient f over the separation to the vertices. */
static inline void sl_touch_spread(sl_world_state *s, const sl_touch *t,
                                   const sl_lane4 *f)
{
    sl_lane4 *gradient = s->global->gradient;
    for (uint32_t j = 0; j < 4u; j++) {
        const uint32_t v = t->vertex[j];
        const float w = (s->pinned[v] == 0u) ? t->weight[j] : 0.0f;
        for (uint32_t l = 0; l < 4u; l++) {
            gradient[v].v[l] += w * f->v[l];
        }
    }
}

double sl_near_load(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    double energy = 0.0;
    for (uint32_t k = 0; k < n->touch_count; k++) {
        sl_touch *t = &n->touch[k];
        const float grip =
            t->friction * t->share * t->stiffness * sl_touch_depth(t);
        if (!(grip > 0.0f) && !(t->grip > 0.0f)) {
            continue;
        }
        sl_lane4 before = { { 0.0f, 0.0f, 0.0f, 0.0f } };
        sl_lane4 f = before;
        energy -= (double)sl_touch_friction(t, &before);
        t->grip = grip;
        energy += (double)sl_touch_friction(t, &f);
        for (uint32_t l = 0; l < 4u; l++) {
            f.v[l] -= before.v[l];
        }
        sl_touch_spread(s, t, &f);
    }
    return energy;
}

double sl_near_gradient(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    double energy = 0.0;
    for (uint32_t k = 0; k < n->touch_count; k++) {
        sl_touch *t = &n->touch[k];
        t->slip = sl_touch_slip(s, t);
        const float depth = sl_touch_depth(t);
        if (!(depth > 0.0f) && !(t->grip > 0.0f)) {
            continue;
        }
        const float push = t->share * t->stiffness * depth;
        sl_lane4 f;
        for (uint32_t l = 0; l < 4u; l++) {
            f.v[l] = -push * t->normal.v[l];
        }
        energy += (double)(0.5f * push * depth + sl_touch_friction(t, &f));
        sl_touch_spread(s, t, &f);
    }
    return energy;
}

void sl_near_blocks(sl_world_state *s)
{
    sl_near *n = &s->global->near_cloth;
    memcpy(n->trial, s->global->x, s->vertex_count * sizeof(*n->trial));
    memset(n->push, 0, s->vertex_count * sizeof(*n->push));
    memset(n->block, 0, 3u * s->vertex_count * sizeof(*n->block));
    for (uint32_t k = 0; k < n->touch_count; k++) {
        sl_touch *t = &n->touch[k];
        t->slip = sl_touch_slip(s, t);
        const float depth = sl_touch_depth(t);
        if (!(depth > 0.0f) && !(t->grip > 0.0f)) {
            continue;
        }
        float stiff = (depth > 0.0f) ? t->share * t->stiffness : 0.0f;
        float pull = 0.0f;
        sl_lane4 f;
        for (uint32_t l = 0; l < 4u; l++) {
            f.v[l] = -stiff * depth * t->normal.v[l];
        }
        if (t->grip > 0.0f) {
            sl_lane4 along;
            float length;
            pull = sl_touch_drag(t, &along, &length);
            for (uint32_t l = 0; l < 4u; l++) {
                f.v[l] += pull * along.v[l];
            }
            stiff -= pull;
        }
        for (uint32_t j = 0; j < 4u; j++) {
            const float w = t->weight[j];
            sl_lane4 *b = &n->block[3u * t->vertex[j]];
            for (uint32_t l = 0; l < 4u; l++) {
                n->push[t->vertex[j]].v[l] -= w * f.v[l];
            }
            for (uint32_t c = 0; c < 3u; c++) {
                const float a = w * w * stiff * t->normal.v[c];
                for (uint32_t l = 0; l < 4u; l++) {
                    b[c].v[l] += a * t->normal.v[l];
                }
                b[c].v[c] += w * w * pull;
            }
        }
    }
}

void sl_near_block(const sl_world_state *s, uint32_t i, sl_vec3 *force,
                   sl_mat3 *hessian)
{
    const sl_near *n = &s->global->near_cloth;
    const sl_lane4 *b = &n->block[3u * i];
    const sl_mat3 h = { sl_lane_get(&b[0]), sl_lane_get(&b[1]),
                        sl_lane_get(&b[2]) };
    const sl_vec3 by =
        sl_vec3_sub(sl_lane_get(&s->global->x[i]), sl_lane_get(&n->trial[i]));
    *force = sl_vec3_add(*force, sl_lane_get(&n->push[i]));
    *force = sl_vec3_sub(*force, sl_mat3_mul_vec3(h, by));
    *hessian = sl_mat3_add(*hessian, h);
}

void sl_near_touch_points(const sl_world_state *s, uint32_t k, sl_vec3 *a,
                          sl_vec3 *b)
{
    const sl_touch *t = &s->global->near_cloth.touch[k];
    const uint32_t split = t->edges ? 2u : 1u;
    *a = sl_vec3_zero();
    *b = sl_vec3_zero();
    for (uint32_t j = 0; j < 4u; j++) {
        sl_vec3 *side = (j < split) ? a : b;
        *side = sl_vec3_mul_add(*side, s->position[t->vertex[j]],
                                fabsf(t->weight[j]));
    }
}
