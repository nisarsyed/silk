#include "global.h"

#include <float.h>
#include <math.h>
#include <string.h>

#include "arena.h"
#include "global_contact.h"
#include "global_self.h"
#include "world_internal.h"

/* Stop once the predicted decrease is this fraction of the first one: the
 * step is then solved to about 0.1%, and 1e-8 was no more accurate. */
#define SL_GLOBAL_SLOPE_MIN 1.0e-6

/* Least share of a move to start with, when the last ones overshot. In a
 * 48 x 48 heap, starting from what those reached took 16.6 trials per step
 * in place of 19.2; down to 0.1 was no better. */
#define SL_GLOBAL_REACH_MIN 0.25

/* With self contact, a move from the history whose cut leaves less than this
 * share of the decrease it promised says the history is wrong. Cut to
 * nothing, such a move changes nothing, which once passed for success: the
 * history stayed, and so did the cloth. */
#define SL_GLOBAL_FALL_MIN 0.01

/* A move enters the history when its curvature exceeds this many times what
 * rounding the coordinates can cause (sl_rounding_energy). On a stiff sheet
 * in free fall every later iteration is rounding; recording those moves put
 * the fall off by up to 2.6 mm in 1.3 m, and 1 or 16 brings it under 0.03. */
#define SL_GLOBAL_NOISE 16.0

/* Terms added in float before the running double sum takes them. */
#define SL_SUM_BLOCK 64u

void sl_global_size(sl_global *g, uint32_t vertex_capacity,
                    uint32_t triangle_capacity, uint32_t touch_capacity)
{
    sl_factor_pool_size(&g->pool, vertex_capacity, triangle_capacity);
    sl_near_size(&g->near_cloth, vertex_capacity, triangle_capacity,
                 touch_capacity);
}

void sl_global_layout(sl_global *g, uint32_t cloth_capacity,
                      unsigned char *base, size_t *cursor)
{
    const size_t v = g->pool.vertex_capacity;
    const size_t e = g->pool.entry_capacity;
    sl_factor_pool_layout(&g->pool, cloth_capacity, base, cursor);
#define SL_TAKE(field, count)                                                  \
    g->field = sl_arena_take(base, cursor, (count), sizeof(*g->field))
    SL_TAKE(cloths, cloth_capacity);
    SL_TAKE(x, v);
    SL_TAKE(target, v);
    SL_TAKE(gradient, v);
    SL_TAKE(slope, v);
    SL_TAKE(direction, v);
    SL_TAKE(x_last, v);
    SL_TAKE(gradient_last, v);
    for (uint32_t k = 0; k < SL_GLOBAL_HISTORY; k++) {
        SL_TAKE(step[k], v);
        SL_TAKE(change[k], v);
    }
    SL_TAKE(weight, v);
    SL_TAKE(diagonal, v);
    SL_TAKE(contact, v);
    SL_TAKE(anchor, v);
    SL_TAKE(held, v);
    SL_TAKE(near, v);
    SL_TAKE(near_mark, v);
    SL_TAKE(corner, 2u * e); /* e is 3 per triangle */
#undef SL_TAKE
    sl_near_layout(&g->near_cloth, base, cursor);
}

/* Constant matrix entry between cloth-local vertices a and b, N/m. */
static double sl_matrix_entry(const sl_world_state *s, uint32_t v0,
                              const sl_cloth_desc *d, uint32_t a, uint32_t b)
{
    const double stiffness =
        2.0 * (double)d->membrane_mu + (double)d->membrane_lambda;
    double sum = 0.0;
    for (uint32_t r = s->vertex_triangle_offset[v0 + a];
         r < s->vertex_triangle_offset[v0 + a + 1u]; r++) {
        const uint32_t t = s->vertex_triangle[r] / 3u;
        const float *w = s->global->corner + 6u * t;
        const float *wa = w + 2u * (s->vertex_triangle[r] % 3u);
        for (uint32_t k = 0; k < 3u; k++) {
            if (s->triangle_index[3u * t + k] == v0 + b) {
                sum += stiffness * (double)s->triangle_area[t] *
                       ((double)wa[0] * (double)w[2u * k] +
                        (double)wa[1] * (double)w[2u * k + 1u]);
            }
        }
    }
    if (a == b) {
        return sum + (double)d->bending_stiffness *
                         (double)s->bend_row_diagonal[v0 + a];
    }
    for (uint32_t r = s->bend_row_offset[v0 + a];
         r < s->bend_row_offset[v0 + a + 1u]; r++) {
        if (s->bend_row_vertex[r] == v0 + b) {
            sum += (double)d->bending_stiffness * (double)s->bend_row_weight[r];
        }
    }
    return sum;
}

/* Writes the cloth-local neighbours of every vertex, those sharing a
 * triangle or a bending stencil, to the pool's adjacency. */
static void sl_matrix_adjacency(sl_world_state *s, uint32_t v0, uint32_t n)
{
    sl_factor_pool *pool = &s->global->pool;
    for (uint32_t i = 0; i < n; i++) {
        pool->stamp[i] = UINT32_MAX;
    }
    uint32_t at = 0;
    for (uint32_t i = 0; i < n; i++) {
        pool->adjacency_offset[i] = at;
        pool->stamp[i] = i;
        for (uint32_t r = s->vertex_triangle_offset[v0 + i];
             r < s->vertex_triangle_offset[v0 + i + 1u]; r++) {
            const uint32_t *idx =
                s->triangle_index + 3u * (s->vertex_triangle[r] / 3u);
            for (uint32_t k = 0; k < 3u; k++) {
                const uint32_t j = idx[k] - v0;
                if (pool->stamp[j] != i) {
                    pool->stamp[j] = i;
                    pool->adjacency[at++] = j;
                }
            }
        }
        for (uint32_t r = s->bend_row_offset[v0 + i];
             r < s->bend_row_offset[v0 + i + 1u]; r++) {
            const uint32_t j = s->bend_row_vertex[r] - v0;
            if (pool->stamp[j] != i) {
                pool->stamp[j] = i;
                pool->adjacency[at++] = j;
            }
        }
    }
    SL_ASSERT(at <= 2u * pool->entry_capacity);
    pool->adjacency_offset[n] = at;
}

bool sl_global_cloth_add(sl_world_state *s, const sl_cloth_desc *d)
{
    sl_global *g = s->global;
    const uint32_t v0 = s->vertex_count;
    const uint32_t n = d->vertex_count;
    for (uint32_t t = s->triangle_count;
         t < s->triangle_count + d->triangle_count; t++) {
        const float *rest = s->triangle_rest + 4u * t;
        float *w = g->corner + 6u * t;
        w[0] = -(rest[0] + rest[2]);
        w[1] = -(rest[1] + rest[3]);
        memcpy(w + 2, rest, 4u * sizeof(*rest));
    }
    for (uint32_t i = 0; i < n; i++) {
        g->diagonal[v0 + i] = (float)sl_matrix_entry(s, v0, d, i, i);
        if (!sl_is_finite(g->diagonal[v0 + i])) {
            return false;
        }
    }
    sl_matrix_adjacency(s, v0, n);
    const sl_factor_pool before = g->pool;
    sl_global_cloth cloth;
    memset(&cloth, 0, sizeof(cloth));
    cloth.stale = true;
    cloth.reach = 1.0f;
    if (!sl_factor_analyze(&g->pool, v0, n, d->positions, &cloth.factor)) {
        return false;
    }
    for (uint32_t e = cloth.factor.entry_offset;
         e < cloth.factor.entry_offset + cloth.factor.entry_count; e++) {
        const uint32_t *v = g->pool.entry_vertex + 2u * e;
        g->pool.entry_value[e] = (float)sl_matrix_entry(s, v0, d, v[0], v[1]);
        if (!sl_is_finite(g->pool.entry_value[e])) {
            g->pool = before;
            return false;
        }
    }
    g->cloths[s->cloth_count] = cloth;
    return true;
}

void sl_global_invalidate(sl_world_state *s, uint32_t vertex)
{
    s->global->cloths[s->vertex_cloth[vertex]].stale = true;
}

/* The cloths solved together: one, or all of them with self contact. */
typedef struct sl_group {
    uint32_t first;
    uint32_t end;
    uint32_t v0;
    uint32_t n; /* vertices */
    bool collide;
    bool self;
} sl_group;

/* Sum of a . b over n vertices. */
static double sl_lanes_dot(const sl_lane4 *a, const sl_lane4 *b, uint32_t n)
{
    double total = 0.0;
    for (uint32_t begin = 0; begin < n; begin += SL_SUM_BLOCK) {
        const uint32_t end =
            (n - begin < SL_SUM_BLOCK) ? n : begin + SL_SUM_BLOCK;
        float sum[4][4] = { { 0.0f } };
        for (uint32_t i = begin; i < end; i++) {
            float *lane = sum[i & 3u];
            for (uint32_t l = 0; l < 4u; l++) {
                lane[l] += a[i].v[l] * b[i].v[l];
            }
        }
        for (uint32_t k = 0; k < 4u; k++) {
            total += (double)(sum[k][0] + sum[k][1] + sum[k][2]);
        }
    }
    return total;
}

/* y += a * scale */
static void sl_lanes_add(sl_lane4 *restrict y, const sl_lane4 *restrict a,
                         float scale, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t l = 0; l < 4u; l++) {
            y[i].v[l] += a[i].v[l] * scale;
        }
    }
}

/* Inertia, attachments and bending: writes the gradient, returns the
 * energy. */
static double sl_gradient_vertices(const sl_world_state *s,
                                   const sl_cloth_record *rec)
{
    const sl_global *g = s->global;
    const sl_lane4 *restrict x = g->x;
    sl_lane4 *restrict gradient = g->gradient;
    const float k = rec->bending_stiffness;
    /* The bending energy is k / 2 sum_i x_i . (Q x)_i; the rows sum to zero,
     * so measuring x_i from any fixed point gives the same value with less
     * cancellation. */
    const sl_lane4 origin = x[rec->vertex_offset];
    double energy = 0.0;
    float sum = 0.0f;
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        const sl_lane4 xi = x[i];
        sl_lane4 bend = { { 0.0f, 0.0f, 0.0f, 0.0f } };
        for (uint32_t r = s->bend_row_offset[i]; r < s->bend_row_offset[i + 1u];
             r++) {
            const sl_lane4 *xj = &x[s->bend_row_vertex[r]];
            const float w = s->bend_row_weight[r];
            for (uint32_t l = 0; l < 4u; l++) {
                bend.v[l] += (xj->v[l] - xi.v[l]) * w;
            }
        }
        const float weight = g->weight[i];
        const sl_lane4 target = g->target[i];
        sl_lane4 twice; /* the energy per axis, doubled */
        sl_lane4 out;
        for (uint32_t l = 0; l < 4u; l++) {
            const float d = xi.v[l] - target.v[l];
            const float b = bend.v[l] * k;
            twice.v[l] = d * (weight * d) + b * (xi.v[l] - origin.v[l]);
            out.v[l] = weight * d + b;
        }
        sum += 0.5f * (twice.v[0] + twice.v[1] + twice.v[2]);
        gradient[i] = out;
        if (i % SL_SUM_BLOCK == 0u) {
            energy += (double)sum;
            sum = 0.0f;
        }
    }
    return energy + (double)sum;
}

/* Membrane: adds to the gradient, returns the energy. The same energy as
 * sl_membrane_energy. */
static double sl_gradient_triangles(const sl_world_state *s,
                                    const sl_cloth_record *rec)
{
    const sl_global *g = s->global;
    const sl_lane4 *restrict x = g->x;
    sl_lane4 *restrict gradient = g->gradient;
    const float mu = rec->membrane_mu;
    const float lambda = rec->membrane_lambda;
    double energy = 0.0;
    float sum = 0.0f;
    for (uint32_t t = rec->triangle_offset;
         t < rec->triangle_offset + rec->triangle_count; t++) {
        const uint32_t *idx = s->triangle_index + 3u * t;
        /* Weights of corners 1 and 2; corner 0's is minus their sum. Read
         * up front, and the gradient written last, so that the compiler can
         * keep the lanes in vector registers. */
        const float w10 = g->corner[6u * t + 2u];
        const float w11 = g->corner[6u * t + 3u];
        const float w20 = g->corner[6u * t + 4u];
        const float w21 = g->corner[6u * t + 5u];
        const float area = s->triangle_area[t];
        const sl_lane4 x0 = x[idx[0]];
        const sl_lane4 x1 = x[idx[1]];
        const sl_lane4 x2 = x[idx[2]];
        sl_lane4 f0;
        sl_lane4 f1;
        for (uint32_t l = 0; l < 4u; l++) {
            const float e1 = x1.v[l] - x0.v[l];
            const float e2 = x2.v[l] - x0.v[l];
            f0.v[l] = e1 * w10 + e2 * w20;
            f1.v[l] = e1 * w11 + e2 * w21;
        }
        const float g00 = 0.5f * (sl_lane4_dot(&f0, &f0) - 1.0f);
        const float g01 = 0.5f * sl_lane4_dot(&f0, &f1);
        const float g11 = 0.5f * (sl_lane4_dot(&f1, &f1) - 1.0f);
        const float trace = g00 + g11;
        const float norm_sq = g00 * g00 + 2.0f * g01 * g01 + g11 * g11;
        sum += area * (mu * norm_sq + 0.5f * lambda * trace * trace);
        const float s00 = area * (2.0f * mu * g00 + lambda * trace);
        const float s01 = area * (2.0f * mu * g01);
        const float s11 = area * (2.0f * mu * g11 + lambda * trace);
        sl_lane4 d0 = gradient[idx[0]];
        sl_lane4 d1 = gradient[idx[1]];
        sl_lane4 d2 = gradient[idx[2]];
        for (uint32_t l = 0; l < 4u; l++) {
            const float p0 = f0.v[l] * s00 + f1.v[l] * s01;
            const float p1 = f0.v[l] * s01 + f1.v[l] * s11;
            const float a1 = p0 * w10 + p1 * w11;
            const float a2 = p0 * w20 + p1 * w21;
            d1.v[l] += a1;
            d2.v[l] += a2;
            d0.v[l] -= a1 + a2;
        }
        gradient[idx[0]] = d0;
        gradient[idx[1]] = d1;
        gradient[idx[2]] = d2;
        if (t % SL_SUM_BLOCK == 0u) {
            energy += (double)sum;
            sum = 0.0f;
        }
    }
    return energy + (double)sum;
}

double sl_global_gradient(sl_world_state *s, uint32_t cloth)
{
    const sl_cloth_record *rec = &s->cloths[cloth];
    double energy = sl_gradient_vertices(s, rec);
    energy += sl_gradient_triangles(s, rec);
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        if (s->pinned[i] != 0u) {
            memset(&s->global->gradient[i], 0, sizeof(sl_lane4));
        }
    }
    return energy;
}

/* The change in potential that rounding every coordinate to float can cause:
 * sum of stiffness_i (ulp |x_i| / 2)^2, J. */
static double sl_rounding_energy(const sl_world_state *s, const sl_group *q)
{
    const sl_global *g = s->global;
    const uint32_t v0 = q->v0;
    double sum = 0.0;
    for (uint32_t i = v0; i < v0 + q->n; i++) {
        if (s->pinned[i] != 0u) {
            continue; /* never rounded anew */
        }
        sum += (double)((g->weight[i] + g->diagonal[i]) *
                        sl_lane4_dot(&g->x[i], &g->x[i]));
    }
    const double half_ulp = 0.5 * (double)FLT_EPSILON;
    return sum * half_ulp * half_ulp;
}

/* direction = H slope, H the L-BFGS inverse Hessian (two-loop recursion;
 * Nocedal & Wright, Algorithm 7.4). The slope is the gradient, or with
 * colliders g->slope; H then also skips the motion contact prevents. Returns
 * slope . direction. */
static double sl_global_direction(const sl_world_state *s, const sl_group *q)
{
    sl_global *g = s->global;
    const sl_global_cloth *c = &g->cloths[q->first];
    const bool contact = q->collide;
    const sl_lane4 *slope = g->gradient;
    const uint32_t v0 = q->v0;
    const uint32_t n = q->n;
    const uint32_t pairs =
        (c->pair_count < SL_GLOBAL_HISTORY) ? c->pair_count : SL_GLOBAL_HISTORY;
    sl_lane4 *d = g->direction + v0;
    double alpha[SL_GLOBAL_HISTORY];
    if (contact) {
        memcpy(g->slope + v0, g->gradient + v0, n * sizeof(*d));
        for (uint32_t k = q->first; k < q->end; k++) {
            sl_contact_slope(s, k, g->slope);
        }
        slope = g->slope;
    }
    memcpy(d, slope + v0, n * sizeof(*d));
    for (uint32_t k = 0; k < pairs; k++) {
        const uint32_t p = (c->pair_count - 1u - k) % SL_GLOBAL_HISTORY;
        alpha[k] = sl_lanes_dot(g->step[p] + v0, d, n) / c->pair_curvature[p];
        sl_lanes_add(d, g->change[p] + v0, -(float)alpha[k], n);
    }
    for (uint32_t k = q->first; contact && k < q->end; k++) {
        sl_contact_restrict(s, k, g->direction);
    }
    for (uint32_t k = q->first; k < q->end; k++) {
        const sl_factor *f = &g->cloths[k].factor;
        sl_lane4 *part = g->direction + f->vertex_offset;
        sl_factor_solve(&g->pool, f, part, part);
    }
    for (uint32_t k = pairs; k > 0u; k--) {
        const uint32_t p = (c->pair_count - k) % SL_GLOBAL_HISTORY;
        const double beta =
            sl_lanes_dot(g->change[p] + v0, d, n) / c->pair_curvature[p];
        sl_lanes_add(d, g->step[p] + v0, (float)(alpha[k - 1u] - beta), n);
    }
    for (uint32_t k = q->first; contact && k < q->end; k++) {
        sl_contact_restrict(s, k, g->direction);
    }
    return sl_lanes_dot(slope + v0, d, n);
}

/* The potential at g->x with everything but collider friction. */
static double sl_group_gradient(sl_world_state *s, const sl_group *q)
{
    double energy = 0.0;
    for (uint32_t k = q->first; k < q->end; k++) {
        energy += sl_global_gradient(s, k);
    }
    if (q->self) {
        energy += sl_near_gradient(s);
    }
    return energy;
}

static double sl_group_friction(const sl_world_state *s, const sl_group *q)
{
    double energy = 0.0;
    for (uint32_t k = q->first; q->collide && k < q->end; k++) {
        energy += sl_contact_friction(s, k);
    }
    return energy;
}

static bool sl_group_hold(sl_world_state *s, const sl_group *q)
{
    bool any = false;
    for (uint32_t k = q->first; q->collide && k < q->end; k++) {
        any = sl_contact_hold(s, k) || any;
    }
    return any;
}

static double sl_group_update(sl_world_state *s, const sl_group *q)
{
    double energy = 0.0;
    for (uint32_t k = q->first; q->collide && k < q->end; k++) {
        energy += sl_contact_update(s, k);
    }
    return energy;
}

/* Moves x along -direction, halving the move until the potential falls
 * enough (Armijo, 1e-4 of the predicted decrease). slope is what
 * sl_global_direction returned, and rounding the energy that rounding can
 * add. Leaves gradient and *energy at the new x, or restores x and returns
 * false. */
static bool sl_global_descend(sl_world_state *s, const sl_group *q,
                              double slope, double rounding, double *energy,
                              float *reach)
{
    sl_global *g = s->global;
    const uint32_t v0 = q->v0;
    const uint32_t n = q->n;
    memcpy(g->x_last + v0, g->x + v0, n * sizeof(*g->x));
    memcpy(g->gradient_last + v0, g->gradient + v0, n * sizeof(*g->x));
    /* Energies closer than this are equal to rounding. */
    const double noise = 1.0e-7 * fabs(*energy);
    float scale = *reach;
    bool sweeps = true;
    for (uint32_t k = 0; k <= SL_GLOBAL_BACKTRACK_COUNT; k++) {
        /* Below rounding the energies no longer say whether a move helps.
         * With colliders each trial is dear, and cloth lying still tried
         * 10 of them per substep, all in vain. */
        if ((q->collide || q->self) && (double)scale * slope <= rounding) {
            break;
        }
        memcpy(g->x + v0, g->x_last + v0, n * sizeof(*g->x));
        sl_lanes_add(g->x + v0, g->direction + v0, -scale, n);
        double fall = (double)scale * slope;
        bool swept = false;
        if (q->collide || q->self) {
            if (q->self) {
                sl_near_blocks(s);
            }
            for (uint32_t c = q->first; c < q->end; c++) {
                swept = sl_contact_project(s, c, sweeps) || swept;
            }
            if (q->self) {
                sl_near_limit(s, g->x_last);
            }
            fall = 0.0;
            for (uint32_t c = q->first; c < q->end; c++) {
                fall += sl_contact_fall(s, c);
            }
        }
        if (q->self && g->cloths[q->first].pair_count > 0u &&
            fall < SL_GLOBAL_FALL_MIN * (double)scale * slope) {
            break;
        }
        const double trial = sl_group_gradient(s, q) + sl_group_friction(s, q);
        /* The lowest point of the parabola through both energies with the
         * slope at the first, as a share of this move. */
        const double bend = trial - *energy + fall;
        const double low = (bend > 0.0) ? 0.5 * fall / bend : 0.5;
        if (trial <= *energy - 1.0e-4 * fall + noise) {
            *reach = (float)fmin(fmax(low * (double)scale, SL_GLOBAL_REACH_MIN),
                                 1.0);
            *energy = trial;
            if (q->self) {
                sl_near_accept(s);
            }
            return true;
        }
        if (q->self && swept) {
            /* Where cloth rests on a collider and on cloth, the sweep can
             * overshoot by the same few millimeters however short the move.
             * No move then helped, and sheets froze while still falling. */
            sweeps = false;
            continue;
        }
        if (q->self && sl_near_renew(s)) {
            break;
        }
        scale *= (float)fmin(fmax(low, 0.01), 0.5);
    }
    memcpy(g->x + v0, g->x_last + v0, n * sizeof(*g->x));
    memcpy(g->gradient + v0, g->gradient_last + v0, n * sizeof(*g->x));
    return false;
}

/* Records the last move as an L-BFGS pair, over the oldest one, when its
 * curvature exceeds noise. Positive curvature keeps the inverse Hessian
 * positive definite, and a pair within rounding noise says nothing about the
 * cloth but would steer the steps until it is replaced. */
static void sl_global_remember(const sl_world_state *s, const sl_group *q,
                               double noise)
{
    sl_global *g = s->global;
    sl_global_cloth *c = &g->cloths[q->first];
    const uint32_t v0 = q->v0;
    const uint32_t n = q->n;
    const uint32_t p = c->pair_count % SL_GLOBAL_HISTORY;
    /* The differences replace the last state, which is no longer needed. */
    for (uint32_t i = v0; i < v0 + n; i++) {
        for (uint32_t l = 0; l < 4u; l++) {
            g->x_last[i].v[l] = g->x[i].v[l] - g->x_last[i].v[l];
            g->gradient_last[i].v[l] =
                g->gradient[i].v[l] - g->gradient_last[i].v[l];
        }
    }
    for (uint32_t k = q->first; q->collide && k < q->end; k++) {
        /* What the colliders carry is not the cloth's stiffness. */
        sl_contact_restrict(s, k, g->x_last);
        sl_contact_restrict(s, k, g->gradient_last);
    }
    const double curvature =
        sl_lanes_dot(g->x_last + v0, g->gradient_last + v0, n);
    if (!(curvature > noise) || !isfinite(curvature)) {
        return;
    }
    memcpy(g->step[p] + v0, g->x_last + v0, n * sizeof(*g->x_last));
    memcpy(g->change[p] + v0, g->gradient_last + v0, n * sizeof(*g->x_last));
    c->pair_curvature[p] = curvature;
    c->pair_count++;
    /* The count only matters below SL_GLOBAL_HISTORY and modulo it. */
    if (c->pair_count >= 3u * SL_GLOBAL_HISTORY) {
        c->pair_count -= SL_GLOBAL_HISTORY;
    }
}

static bool sl_group_factor(sl_world_state *s, uint32_t cloth, float h)
{
    sl_global *g = s->global;
    sl_global_cloth *c = &g->cloths[cloth];
    const uint32_t v0 = c->factor.vertex_offset;
    const uint32_t n = c->factor.vertex_count;
    /* The same dt gives the same h, bit for bit. */
    if (!c->stale && !(c->h < h) && !(c->h > h)) {
        return false;
    }
    for (uint32_t i = v0; i < v0 + n; i++) {
        const float weight = s->mass[i] / (h * h) + s->attach_stiffness[i];
        g->weight[i] = (s->pinned[i] != 0u) ? 0.0f : weight;
        g->pool.key[i - v0] = weight + g->diagonal[i];
    }
    sl_factor_compute(&g->pool, &c->factor, g->pool.key, s->pinned + v0);
    c->h = h;
    c->stale = false;
    return true;
}

static void sl_global_solve_group(sl_world_state *s, const sl_group *q, float h)
{
    sl_global *g = s->global;
    sl_global_cloth *c = &g->cloths[q->first];
    for (uint32_t i = q->v0; i < q->v0 + q->n; i++) {
        /* Start where the substep began, not at y as the vertex blocks do.
         * At rest that is already the answer; from y, a few iterations
         * leave a different remainder of the fall every step, and the cloth
         * shimmers and gains energy (docs/solver.md). Pins are in place. */
        const sl_vec3 x =
            (s->pinned[i] != 0u) ? s->position[i] : s->position_start[i];
        const sl_vec3 y = s->inertia_target[i];
        g->x[i] = (sl_lane4){ { x.x, x.y, x.z, 0.0f } };
        g->target[i] = (sl_lane4){ { y.x, y.y, y.z, 0.0f } };
    }
    for (uint32_t k = q->first; k < q->end; k++) {
        if (sl_group_factor(s, k, h)) {
            c->pair_count = 0u;
        }
        if (q->collide) {
            sl_contact_begin(s, k);
        }
    }
    if (q->self) {
        sl_near_begin(s, h);
    }
    double energy = sl_group_gradient(s, q);
    energy += sl_group_update(s, q);
    const double rounding = sl_rounding_energy(s, q);
    double slope_first = 0.0;
    for (uint32_t it = 0; it < s->iteration_count; it++) {
        const double slope = sl_global_direction(s, q);
        if (!(slope >= 0.0) && c->pair_count > 0u) {
            /* Uphill, by rounding: the history cannot be trusted. */
            c->pair_count = 0u;
            continue;
        }
        slope_first = (slope_first > 0.0) ? slope_first : slope;
        /* Converged, or not finite. */
        if (!(slope > SL_GLOBAL_SLOPE_MIN * slope_first)) {
            break;
        }
        /* The first move of a substep is mostly inertia, which the matrix
         * knows. Later ones meet contact, which it does not, and reach less
         * far; how far changes slowly. */
        float reach = (it > 0u && (q->collide || q->self)) ? c->reach : 1.0f;
        const bool moved =
            sl_global_descend(s, q, slope, rounding, &energy, &reach);
        if (it > 0u) {
            c->reach = moved ? reach : 1.0f;
        }
        if (moved) {
            sl_global_remember(s, q, SL_GLOBAL_NOISE * rounding);
            if (q->self && sl_near_refresh(s)) {
                (void)sl_near_load(s);
                energy = sl_group_gradient(s, q);
            } else {
                /* The loads follow the gradient, friction the loads. */
                energy -= sl_group_friction(s, q);
                energy += q->self ? sl_near_load(s) : 0.0;
            }
            energy += sl_group_update(s, q);
        } else if (q->self && sl_near_refresh(s)) {
            /* The limits cut the step: renew them. */
            c->pair_count = 0u;
            slope_first = 0.0;
            (void)sl_near_load(s);
            energy = sl_group_gradient(s, q) + sl_group_update(s, q);
        } else if (c->pair_count > 0u) {
            /* Old curvature misled the step: start again from the matrix,
             * and forget the decrease it promised. */
            c->pair_count = 0u;
            slope_first = 0.0;
        } else if (!sl_group_hold(s, q)) {
            break; /* at the minimum, to rounding */
        }
    }
    for (uint32_t i = q->v0; i < q->v0 + q->n; i++) {
        if (s->pinned[i] == 0u) {
            const float *x = g->x[i].v;
            s->position[i] = sl_position_clamp(sl_vec3_make(x[0], x[1], x[2]));
        }
    }
}

void sl_global_solve(sl_world_state *s, float h)
{
    SL_ASSERT(h > 0.0f);
    sl_group q = { 0u,
                   s->cloth_count,
                   0u,
                   s->vertex_count,
                   s->collider_count > 0u,
                   sl_self_enabled(s) };
    if (q.self) {
        sl_global_solve_group(s, &q, h);
        return;
    }
    for (uint32_t c = 0; c < s->cloth_count; c++) {
        q.first = c;
        q.end = c + 1u;
        q.v0 = s->cloths[c].vertex_offset;
        q.n = s->cloths[c].vertex_count;
        sl_global_solve_group(s, &q, h);
    }
}
