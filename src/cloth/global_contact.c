#include "global_contact.h"

#include <math.h>
#include <string.h>

#include "energy.h"
#include "global_self.h"
#include "world_internal.h"

/* A vertex this close to a surface, as a share of the cloth's thickness,
 * is on it. Rounding leaves about 1e-7 m; 1% of 5 mm is far above that. */
#define SL_CONTACT_REACH 0.01f

/* Sweeps over the vertices within this many edges of a contact, per trial
 * step. Median error against a converged run, over the scenes rail, drape,
 * slope and side at 48x48 cells (5 jittered runs): 121, 84, 126, 126 mm.
 * With 3 of each it is 95, 80, 75, 86, but a step in a browser takes about
 * a third longer, and the slowest leave little of a 60 Hz frame to draw.
 * With self contact one sweep does: over 8 runs each of four scenes, mean
 * heights stayed within 3 cm of those with two. */
#define SL_CONTACT_SWEEPS 2u
#define SL_CONTACT_SELF_SWEEPS 1u
#define SL_CONTACT_RINGS 2u

/* Stiffness holding a block's vertex on a surface, over the trace of the
 * block's Hessian: stiff enough to leave 0.1% of the way, soft enough for a
 * float solve. The vertex is then moved to the surface exactly. */
#define SL_CONTACT_BLOCK_STIFFNESS 1.0e3f

static sl_vec3 sl_lane_get(sl_lane4 a)
{
    return sl_vec3_make(a.v[0], a.v[1], a.v[2]);
}

static void sl_lane_set(sl_lane4 *a, sl_vec3 b)
{
    a->v[0] = b.x;
    a->v[1] = b.y;
    a->v[2] = b.z;
}

/* a without its part along the unit vector n. */
static sl_vec3 sl_tangent(sl_vec3 a, sl_vec3 n)
{
    return sl_vec3_mul_add(a, n, -sl_vec3_dot(a, n));
}

/* Distance from p to the shell around collider c, m, and its normal. */
static float sl_shell_gap(const sl_world_state *s, uint32_t c, float thickness,
                          sl_vec3 p, sl_vec3 *n)
{
    return sl_collider_distance(&s->colliders[c], p, n) - thickness;
}

/* p moved out of every shell, and onto collider keep - 1's when keep > 0. If
 * last is given, a gap that was off at last may stay as it was there, so that
 * p = last does not move. */
static sl_vec3 sl_push_out(const sl_world_state *s, float thickness,
                           uint32_t keep, sl_vec3 p, const sl_vec3 *last)
{
    for (uint32_t c = 0; c < s->collider_count; c++) {
        sl_vec3 n;
        const float gap = sl_shell_gap(s, c, thickness, p, &n);
        float rest = 0.0f;
        if (last != NULL) {
            sl_vec3 unused;
            rest = sl_shell_gap(s, c, thickness, *last, &unused);
            rest = (keep == c + 1u) ? rest : sl_min(rest, 0.0f);
        }
        if (gap < rest || keep == c + 1u) {
            p = sl_vec3_mul_add(p, n, rest - gap);
        }
    }
    return p;
}

/* How far a vertex in contact has slid when at x. */
static sl_vec3 sl_slide(const sl_global *g, uint32_t i, sl_vec3 x)
{
    return sl_tangent(sl_vec3_sub(x, sl_lane_get(g->anchor[i])),
                      sl_lane_get(g->contact[i]));
}

/* The slope of a vertex in contact at x: the gradient along the surface,
 * plus friction. At the anchor it is zero while friction holds. */
static sl_vec3 sl_drive(const sl_global *g, uint32_t i, sl_vec3 x,
                        sl_vec3 gradient)
{
    const float limit = g->contact[i].v[3];
    const sl_vec3 pull = sl_tangent(gradient, sl_lane_get(g->contact[i]));
    const sl_vec3 u = sl_slide(g, i, x);
    const float length = sl_vec3_length(u);
    if (length > 0.0f) {
        return sl_vec3_mul_add(pull, u, limit / length);
    }
    const float strength = sl_vec3_length(pull);
    return (strength > limit) ? sl_vec3_scale(pull, 1.0f - limit / strength)
                              : sl_vec3_zero();
}

/* Where vertex i, now at x, touched collider c: at the start of the substep
 * or where its free path from there met the shell. */
static sl_vec3 sl_touch_point(const sl_world_state *s, uint32_t i, uint32_t c,
                              float thickness, sl_vec3 x)
{
    sl_vec3 n;
    const sl_vec3 from = s->position_start[i];
    const sl_vec3 to = s->inertia_target[i];
    const float before = sl_shell_gap(s, c, thickness, from, &n);
    const float after = sl_shell_gap(s, c, thickness, to, &n);
    sl_vec3 p = x;
    if (before <= SL_CONTACT_REACH * thickness) {
        p = from;
    } else if (after < 0.0f) {
        p = sl_vec3_lerp(from, to, before / (before - after));
    }
    return sl_push_out(s, thickness, 0u, p, NULL);
}

void sl_contact_begin(sl_world_state *s, uint32_t cloth)
{
    sl_global *g = s->global;
    const sl_cloth_record *rec = &s->cloths[cloth];
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        s->contact[i] = 0u;
        g->held[i] = 0u;
        if (s->pinned[i] == 0u) {
            sl_lane_set(&g->x[i], sl_push_out(s, rec->thickness, 0u,
                                              sl_lane_get(g->x[i]), NULL));
        }
    }
}

double sl_contact_update(sl_world_state *s, uint32_t cloth)
{
    sl_global *g = s->global;
    const sl_cloth_record *rec = &s->cloths[cloth];
    const float reach = SL_CONTACT_REACH * rec->thickness;
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        if (s->pinned[i] != 0u) {
            continue;
        }
        const sl_vec3 x = sl_lane_get(g->x[i]);
        const sl_vec3 gradient = sl_lane_get(g->gradient[i]);
        const uint8_t before = s->contact[i];
        float load = 0.0f;
        s->contact[i] = 0u;
        g->held[i] = 0u;
        for (uint32_t c = 0; c < s->collider_count; c++) {
            sl_vec3 n;
            if (sl_shell_gap(s, c, rec->thickness, x, &n) <= reach &&
                sl_vec3_dot(gradient, n) > load) {
                load = sl_vec3_dot(gradient, n);
                s->contact[i] = (uint8_t)(c + 1u);
                sl_lane_set(&g->contact[i], n);
            }
        }
        if (s->contact[i] == 0u) {
            continue;
        }
        const uint32_t c = s->contact[i] - 1u;
        g->contact[i].v[3] =
            load * sqrtf(rec->friction * s->colliders[c].friction);
        if (s->contact[i] != before) {
            sl_lane_set(&g->anchor[i],
                        sl_touch_point(s, i, c, rec->thickness, x));
        }
        g->held[i] = !(sl_vec3_length_sq(sl_slide(g, i, x)) > 0.0f) &&
                     !(sl_vec3_length_sq(sl_drive(g, i, x, gradient)) > 0.0f);
    }
    return sl_contact_friction(s, cloth);
}

double sl_contact_friction(const sl_world_state *s, uint32_t cloth)
{
    const sl_global *g = s->global;
    const sl_cloth_record *rec = &s->cloths[cloth];
    double energy = 0.0;
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        if (s->contact[i] != 0u) {
            const sl_vec3 u = sl_slide(g, i, sl_lane_get(g->x[i]));
            energy += (double)(g->contact[i].v[3] * sl_vec3_length(u));
        }
    }
    return energy;
}

void sl_contact_slope(const sl_world_state *s, uint32_t cloth, sl_lane4 *slope)
{
    const sl_global *g = s->global;
    const sl_cloth_record *rec = &s->cloths[cloth];
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        if (s->contact[i] != 0u) {
            sl_lane_set(&slope[i], sl_drive(g, i, sl_lane_get(g->x[i]),
                                            sl_lane_get(slope[i])));
        }
    }
}

void sl_contact_restrict(const sl_world_state *s, uint32_t cloth, sl_lane4 *a)
{
    const sl_global *g = s->global;
    const sl_cloth_record *rec = &s->cloths[cloth];
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        if (g->held[i] != 0u) {
            sl_lane_set(&a[i], sl_vec3_zero());
        } else if (s->contact[i] != 0u) {
            sl_lane_set(&a[i], sl_tangent(sl_lane_get(a[i]),
                                          sl_lane_get(g->contact[i])));
        }
    }
}

/* Where contact and friction let vertex i get on its way from last to x. */
static sl_vec3 sl_contact_move(const sl_world_state *s,
                               const sl_cloth_record *rec, uint32_t i,
                               sl_vec3 last, sl_vec3 gradient, sl_vec3 x,
                               bool sweeps)
{
    const sl_global *g = s->global;
    sl_vec3 way = sl_vec3_zero();
    if (s->contact[i] != 0u) {
        way = sl_slide(g, i, last);
        if (!(sl_vec3_length_sq(way) > 0.0f)) {
            way = sl_vec3_neg(sl_drive(g, i, last, gradient));
            const float length_sq = sl_vec3_length_sq(way);
            if (!sweeps && length_sq > 0.0f) {
                /* Friction resists a vertex that leaves its anchor by more
                 * than sl_drive says, unless it goes the way it is driven.
                 * The first trial may still be right: cloth that slides
                 * together does not go where each vertex is driven. */
                const float along = sl_vec3_dot(sl_vec3_sub(x, last), way);
                x = sl_vec3_mul_add(last, way, along / length_sq);
            }
        }
    }
    x = sl_push_out(s, rec->thickness, s->contact[i], x, sweeps ? NULL : &last);
    /* A slide that turns back stops at the anchor. */
    if (s->contact[i] != 0u && sl_vec3_dot(sl_slide(g, i, x), way) <= 0.0f) {
        x = sl_lane_get(g->anchor[i]);
    }
    return x;
}

bool sl_contact_hold(sl_world_state *s, uint32_t cloth)
{
    sl_global *g = s->global;
    const sl_cloth_record *rec = &s->cloths[cloth];
    bool any = false;
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        const sl_vec3 x = sl_lane_get(g->x[i]);
        if (s->contact[i] == 0u || g->held[i] != 0u ||
            sl_vec3_length_sq(sl_slide(g, i, x)) > 0.0f) {
            continue;
        }
        const sl_vec3 step = sl_lane_get(g->direction[i]);
        const sl_vec3 to =
            sl_contact_move(s, rec, i, x, sl_lane_get(g->gradient[i]),
                            sl_vec3_sub(x, step), false);
        if (sl_vec3_length_sq(sl_vec3_sub(to, x)) <=
            0.25f * sl_vec3_length_sq(step)) {
            g->held[i] = 1u;
            any = true;
        }
    }
    return any;
}

/* Force on vertex i at x, without contact, and its Hessian block. The same
 * as sl_membrane_vertex and the bending row, in loops over four lanes: with
 * those the sweeps took half of a step in a browser. */
static sl_mat3 sl_block_free(const sl_world_state *s,
                             const sl_cloth_record *rec, uint32_t i,
                             sl_vec3 *force)
{
    const sl_global *g = s->global;
    const sl_lane4 *restrict x = g->x;
    const float mu = rec->membrane_mu;
    const float lambda = rec->membrane_lambda;
    const float k = rec->bending_stiffness;
    const sl_lane4 xi = x[i];
    const sl_lane4 target = g->target[i];
    const float weight = g->weight[i];
    float diagonal = weight + k * s->bend_row_diagonal[i];
    sl_lane4 f = { { 0.0f, 0.0f, 0.0f, 0.0f } };
    sl_lane4 h0 = f;
    sl_lane4 h1 = f;
    sl_lane4 h2 = f;
    for (uint32_t r = s->bend_row_offset[i]; r < s->bend_row_offset[i + 1u];
         r++) {
        const sl_lane4 xj = x[s->bend_row_vertex[r]];
        const float w = s->bend_row_weight[r];
        for (uint32_t l = 0; l < 4u; l++) {
            f.v[l] += (xj.v[l] - xi.v[l]) * w;
        }
    }
    for (uint32_t l = 0; l < 4u; l++) {
        f.v[l] = weight * (target.v[l] - xi.v[l]) - k * f.v[l];
    }
    for (uint32_t r = s->vertex_triangle_offset[i];
         r < s->vertex_triangle_offset[i + 1u]; r++) {
        const uint32_t t = s->vertex_triangle[r] / 3u;
        const uint32_t *idx = s->triangle_index + 3u * t;
        const float *corner = g->corner + 6u * t;
        const float wx = corner[2u * (s->vertex_triangle[r] % 3u)];
        const float wy = corner[2u * (s->vertex_triangle[r] % 3u) + 1u];
        const float w10 = corner[2];
        const float w11 = corner[3];
        const float w20 = corner[4];
        const float w21 = corner[5];
        const float area = s->triangle_area[t];
        const sl_lane4 x0 = x[idx[0]];
        const sl_lane4 x1 = x[idx[1]];
        const sl_lane4 x2 = x[idx[2]];
        sl_lane4 f0;
        sl_lane4 f1;
        sl_lane4 u;
        for (uint32_t l = 0; l < 4u; l++) {
            const float e1 = x1.v[l] - x0.v[l];
            const float e2 = x2.v[l] - x0.v[l];
            f0.v[l] = e1 * w10 + e2 * w20;
            f1.v[l] = e1 * w11 + e2 * w21;
            u.v[l] = f0.v[l] * wx + f1.v[l] * wy;
        }
        const float g00 = 0.5f * (sl_lane4_dot(&f0, &f0) - 1.0f);
        const float g01 = 0.5f * sl_lane4_dot(&f0, &f1);
        const float g11 = 0.5f * (sl_lane4_dot(&f1, &f1) - 1.0f);
        const float spread = lambda * (g00 + g11);
        const float s00 = 2.0f * mu * g00 + spread;
        const float s01 = 2.0f * mu * g01;
        const float s11 = 2.0f * mu * g11 + spread;
        const float sx = area * (s00 * wx + s01 * wy);
        const float sy = area * (s01 * wx + s11 * wy);
        diagonal += sl_max(wx * sx + wy * sy, 0.0f);
        const float a = area * (mu + lambda);
        const float b = area * mu * (wx * wx + wy * wy);
        for (uint32_t l = 0; l < 4u; l++) {
            const float au = a * u.v[l];
            const float b0 = b * f0.v[l];
            const float b1 = b * f1.v[l];
            f.v[l] -= f0.v[l] * sx + f1.v[l] * sy;
            h0.v[l] += au * u.v[0] + b0 * f0.v[0] + b1 * f1.v[0];
            h1.v[l] += au * u.v[1] + b0 * f0.v[1] + b1 * f1.v[1];
            h2.v[l] += au * u.v[2] + b0 * f0.v[2] + b1 * f1.v[2];
        }
    }
    *force = sl_lane_get(f);
    const sl_mat3 hessian = { sl_lane_get(h0), sl_lane_get(h1),
                              sl_lane_get(h2) };
    return sl_mat3_add(hessian, sl_mat3_diagonal(diagonal));
}

/* Where vertex i's own part of the potential is lowest outside the
 * colliders, its neighbours fixed. */
static sl_vec3 sl_block_solve(const sl_world_state *s,
                              const sl_cloth_record *rec, uint32_t i)
{
    const sl_global *g = s->global;
    const sl_vec3 x = sl_lane_get(g->x[i]);
    sl_vec3 force;
    sl_vec3 step;
    sl_mat3 hessian = sl_block_free(s, rec, i, &force);
    if (sl_self_enabled(s)) {
        sl_near_block(s, i, &force, &hessian);
    }
    if (!sl_mat3_solve(hessian, force, 0.0f, &step)) {
        return x;
    }
    sl_vec3 to = sl_vec3_add(x, step);
    for (uint32_t c = 0; c < s->collider_count; c++) {
        sl_vec3 n;
        if (sl_shell_gap(s, c, rec->thickness, to, &n) >= 0.0f) {
            continue;
        }
        const float gap = sl_shell_gap(s, c, rec->thickness, x, &n);
        const float hold = SL_CONTACT_BLOCK_STIFFNESS *
                           (hessian.c0.x + hessian.c1.y + hessian.c2.z);
        sl_vec3 f = sl_vec3_mul_add(force, n, -hold * gap);
        const float limit = g->contact[i].v[3];
        if (s->contact[i] == c + 1u && limit > 0.0f) {
            /* What pulls it off its anchor, to first order. */
            const sl_vec3 anchor = sl_lane_get(g->anchor[i]);
            const sl_vec3 back = sl_vec3_sub(anchor, x);
            const sl_vec3 pull = sl_tangent(
                sl_vec3_sub(force, sl_mat3_mul_vec3(hessian, back)), n);
            const float strength = sl_vec3_length(pull);
            if (strength <= limit) {
                to = anchor;
                continue;
            }
            f = sl_vec3_mul_add(f, pull, -limit / strength);
        }
        if (sl_mat3_solve(sl_mat3_mul_add(hessian, sl_mat3_outer(n, n), hold),
                          f, 0.0f, &step)) {
            to = sl_vec3_add(x, step);
        }
        to = sl_push_out(s, rec->thickness, 0u, to, NULL);
    }
    return to;
}

/* Lists the free vertices on a surface at x, then those within
 * SL_CONTACT_RINGS edges of one. Returns the count. */
static uint32_t sl_near_contact(const sl_world_state *s,
                                const sl_cloth_record *rec)
{
    const sl_global *g = s->global;
    uint32_t *near = g->near;
    uint32_t count = 0;
    memset(g->near_mark + rec->vertex_offset, 0, rec->vertex_count);
    for (uint32_t i = rec->vertex_offset;
         i < rec->vertex_offset + rec->vertex_count; i++) {
        bool on = s->contact[i] != 0u;
        for (uint32_t c = 0; !on && c < s->collider_count; c++) {
            sl_vec3 n;
            on = sl_shell_gap(s, c, rec->thickness, sl_lane_get(g->x[i]), &n) <=
                 SL_CONTACT_REACH * rec->thickness;
        }
        if (on && s->pinned[i] == 0u) {
            g->near_mark[i] = 1u;
            near[count++] = i;
        }
    }
    uint32_t next = 0;
    for (uint32_t ring = 0; ring < SL_CONTACT_RINGS; ring++) {
        for (const uint32_t end = count; next < end; next++) {
            for (uint32_t r = s->vertex_triangle_offset[near[next]];
                 r < s->vertex_triangle_offset[near[next] + 1u]; r++) {
                const uint32_t *idx =
                    s->triangle_index + 3u * (s->vertex_triangle[r] / 3u);
                for (uint32_t k = 0; k < 3u; k++) {
                    if (g->near_mark[idx[k]] == 0u && s->pinned[idx[k]] == 0u) {
                        g->near_mark[idx[k]] = 1u;
                        near[count++] = idx[k];
                    }
                }
            }
        }
    }
    return count;
}

bool sl_contact_project(sl_world_state *s, uint32_t cloth, bool sweeps)
{
    sl_global *g = s->global;
    const sl_cloth_record *rec = &s->cloths[cloth];
    const uint32_t v0 = rec->vertex_offset;
    for (uint32_t i = v0; i < v0 + rec->vertex_count; i++) {
        if (s->pinned[i] != 0u || g->held[i] != 0u) {
            continue;
        }
        sl_lane_set(&g->x[i],
                    sl_contact_move(s, rec, i, sl_lane_get(g->x_last[i]),
                                    sl_lane_get(g->gradient_last[i]),
                                    sl_lane_get(g->x[i]), sweeps));
    }
    if (!sweeps) {
        return false;
    }
    const uint32_t count = sl_near_contact(s, rec);
    const uint32_t sweep_count =
        sl_self_enabled(s) ? SL_CONTACT_SELF_SWEEPS : SL_CONTACT_SWEEPS;
    for (uint32_t sweep = 0; sweep < sweep_count; sweep++) {
        /* Outward from the contacts, then back, so that a change travels
         * both ways. */
        for (uint32_t k = 0; k < count; k++) {
            const uint32_t i = g->near[(sweep % 2u == 0u) ? k : count - 1u - k];
            sl_lane_set(&g->x[i], sl_block_solve(s, rec, i));
        }
    }
    return count > 0u;
}

double sl_contact_fall(const sl_world_state *s, uint32_t cloth)
{
    const sl_global *g = s->global;
    const sl_cloth_record *rec = &s->cloths[cloth];
    const uint32_t v0 = rec->vertex_offset;
    double fall = 0.0;
    for (uint32_t i = v0; i < v0 + rec->vertex_count; i++) {
        if (s->pinned[i] != 0u) {
            continue;
        }
        const sl_vec3 last = sl_lane_get(g->x_last[i]);
        sl_vec3 slope = sl_lane_get(g->gradient_last[i]);
        if (s->contact[i] != 0u) {
            const sl_vec3 n = sl_lane_get(g->contact[i]);
            slope = sl_vec3_mul_add(sl_drive(g, i, last, slope), n,
                                    sl_vec3_dot(slope, n));
        }
        fall +=
            (double)sl_vec3_dot(slope, sl_vec3_sub(last, sl_lane_get(g->x[i])));
    }
    return fmax(fall, 0.0);
}
