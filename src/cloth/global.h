#ifndef SILK_GLOBAL_H
#define SILK_GLOBAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "factor.h"
#include "global_self.h"
#include "silk/world.h"

/* The global cloth solver (SL_CLOTH_SOLVER_GLOBAL): L-BFGS on the
 * incremental potential of a substep, the one the vertex blocks minimize,
 * for a whole cloth at a time. After Liu, Bouaziz and Kavan, "Quasi-Newton
 * Methods for Real-Time Simulation of Hyperelastic Materials" (ACM TOG
 * 2017): the initial inverse Hessian is that of a constant matrix, factored
 * ahead of time (factor.h).
 *
 * The matrix is M / h^2 + (2 mu + lambda) L + k Q: L the weights' Laplacian
 * sum_t A w_i . w_j and Q the bending matrix. It is the membrane's largest
 * rest stiffness in every direction, so its steps are cautious; L-BFGS
 * learns the rest, and its history is kept from one step to the next. */

/* L-BFGS pairs kept. */
#define SL_GLOBAL_HISTORY 8u
/* Halvings of a step that does not lower the potential. */
#define SL_GLOBAL_BACKTRACK_COUNT 8u

typedef struct sl_global_cloth {
    sl_factor factor;
    uint32_t pair_count; /* accepted since the history was cleared */
    float reach;         /* share of a later move that lowers the energy most */
    double pair_curvature[SL_GLOBAL_HISTORY]; /* step . change */
    float h;                                  /* s, of the factorization */
    bool stale; /* pins or attachments changed since */
} sl_global_cloth;

/* Per-vertex arrays are indexed by the global vertex index. */
typedef struct sl_global {
    sl_factor_pool pool;
    sl_global_cloth *cloths;
    sl_lane4 *x;
    sl_lane4 *target;
    sl_lane4 *gradient;
    sl_lane4 *slope; /* gradient with contact and friction, when any */
    sl_lane4 *direction;
    sl_lane4 *x_last;
    sl_lane4 *gradient_last;
    sl_lane4 *step[SL_GLOBAL_HISTORY];   /* x - x_last */
    sl_lane4 *change[SL_GLOBAL_HISTORY]; /* gradient - gradient_last */
    float *weight;   /* m / h^2 plus any attachment, N/m; 0 when pinned */
    float *diagonal; /* of L and Q, constant, N/m */
    float *corner;   /* 6 per triangle: weights of corners 0, 1, 2 */
    /* Collider contact (global_contact.h), valid while s->contact is set. */
    sl_lane4 *contact; /* surface normal, and [3] the friction limit, N */
    sl_lane4 *anchor;  /* where the vertex touched this substep */
    uint8_t *held;     /* 1 while static friction holds the vertex */
    uint32_t *near;    /* vertices to relax */
    uint8_t *near_mark;
    sl_near near_cloth; /* self contact (global_self.h) */
} sl_global;

void sl_global_size(sl_global *g, uint32_t vertex_capacity,
                    uint32_t triangle_capacity, uint32_t touch_capacity);
void sl_global_layout(sl_global *g, uint32_t cloth_capacity,
                      unsigned char *base, size_t *cursor);

/* Builds a cloth's matrix from its triangles and bending rows, before the
 * cloth is committed. False, with nothing committed, when it does not fit
 * (see sl_factor_pool_size) or is not finite. */
bool sl_global_cloth_add(sl_world_state *state, const sl_cloth_desc *desc);

/* Solves one substep: sets every free vertex's position near the minimum of
 * the potential, searching from position_start. */
void sl_global_solve(sl_world_state *state, float h);

/* The constant matrix must be factored again: vertex's pin or attachment
 * changed. */
void sl_global_invalidate(sl_world_state *state, uint32_t vertex);

/* Potential at x over one cloth, in joules up to a constant, and its
 * gradient (0 at pinned vertices). Exposed for tests. */
double sl_global_gradient(sl_world_state *state, uint32_t cloth);

#endif /* SILK_GLOBAL_H */
