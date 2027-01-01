#ifndef SILK_FACTOR_H
#define SILK_FACTOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "silk/math.h"

/* Sparse LDL^T factorization of one cloth's constant matrix, the
 * preconditioner of the global solver (global.c).
 *
 * The matrix is symmetric positive definite with one scalar per vertex
 * pair, and acts on x, y and z alike. Its pattern depends only on the mesh,
 * so the elimination order and the pattern of L are found once, when the
 * cloth is added. Pins, attachments and the substep length change values
 * only: sl_factor_compute then recomputes L in place, without allocating.
 *
 * Order: nested dissection on the rest positions. A range of vertices is
 * cut at the median along one axis, and the vertices of one half that touch
 * the other are eliminated last. L of an n-vertex sheet then has
 * O(n log n) entries, 39 stored per vertex for 33 x 33 and 66 for
 * 129 x 129.
 *
 * Storage: runs of consecutive columns with nearly the same rows form a
 * supernode, kept as one dense row-major panel, so the triangular solves
 * run over dense blocks: three times faster on a 33 x 33 grid than column
 * by column. */

/* xyz plus one unused lane, for loops over four lanes that compilers turn
 * into vector instructions. Working storage only. */
typedef struct sl_lane4 {
    float v[4];
} sl_lane4;

static inline float sl_lane4_dot(const sl_lane4 *a, const sl_lane4 *b)
{
    return a->v[0] * b->v[0] + a->v[1] * b->v[1] + a->v[2] * b->v[2];
}

/* Columns in one supernode at most. */
#define SL_FACTOR_SUPER_MAX 64u

/* Storage shared by all cloths of a world, laid out at init. */
typedef struct sl_factor_pool {
    uint32_t vertex_capacity;
    uint32_t entry_capacity; /* vertex pairs, i < j */
    uint32_t row_capacity;
    uint32_t panel_capacity;
    uint32_t super_used;
    uint32_t entry_used;
    uint32_t row_used;
    uint32_t panel_used;

    /* Per vertex; positions are elimination positions within the cloth. */
    uint32_t *order;    /* position -> cloth-local vertex */
    uint32_t *diagonal; /* position -> slot of its pivot, in the panels */
    float *pivot_inv;   /* position -> 1 / D, 0 when pinned */
    /* Per supernode, vertex_capacity + cloth_capacity entries. */
    uint32_t *super_begin; /* first position */
    uint32_t *row_begin;   /* into rows */
    uint32_t *panel_begin; /* into panel */
    /* Positions of the rows below each supernode's own columns, ascending. */
    uint32_t *rows;
    /* Supernode k with s columns and m rows below: (s + m) x s values, the
     * first s rows holding the unit lower triangle of L. */
    float *panel;
    /* Off-diagonal matrix entries: the two cloth-local vertices, the
     * constant value, and where it goes in the panels. */
    uint32_t *entry_vertex; /* 2 per entry */
    float *entry_value;
    uint32_t *entry_slot;

    /* Scratch. */
    uint32_t *position;         /* cloth-local vertex -> position */
    uint32_t *stamp;            /* per vertex */
    uint32_t *relative;         /* per vertex */
    uint32_t *child_head;       /* per position: supernodes it follows */
    uint32_t *child_next;       /* per supernode */
    uint32_t *row_scratch;      /* 2 per vertex */
    float *key;                 /* per vertex */
    uint32_t *adjacency_offset; /* vertex_capacity + 1 */
    uint32_t *adjacency;        /* 2 per entry */
    sl_lane4 *work;             /* per vertex */
} sl_factor_pool;

/* One cloth's slice of the pool. */
typedef struct sl_factor {
    uint32_t vertex_offset;
    uint32_t vertex_count;
    uint32_t super_offset;
    uint32_t super_count;
    uint32_t entry_offset;
    uint32_t entry_count;
} sl_factor;

/* Sets the capacities for a world. */
void sl_factor_pool_size(sl_factor_pool *pool, uint32_t vertex_capacity,
                         uint32_t triangle_capacity);

/* Lays out the pool's arrays from *cursor on; see sl_arena_take. */
void sl_factor_pool_layout(sl_factor_pool *pool, uint32_t cloth_capacity,
                           unsigned char *base, size_t *cursor);

/* Finds the order and pattern for the cloth whose n vertices start at
 * vertex_offset, from pool->adjacency_offset (n + 1) and pool->adjacency
 * (cloth-local, symmetric, no self references) and its rest positions.
 * Fills *factor and entry_vertex; the caller then sets entry_value. The
 * pool's used counts change only on success. False when L does not fit. */
bool sl_factor_analyze(sl_factor_pool *pool, uint32_t vertex_offset, uint32_t n,
                       const sl_vec3 *rest, sl_factor *factor);

/* Factors the matrix with the given diagonal (per cloth-local vertex, > 0).
 * Pinned vertices are left out: the solve returns 0 for them. */
void sl_factor_compute(sl_factor_pool *pool, const sl_factor *factor,
                       const float *diagonal, const uint8_t *pinned);

/* x = A^-1 b, per cloth-local vertex. b and x may be the same array. */
void sl_factor_solve(sl_factor_pool *pool, const sl_factor *factor,
                     const sl_lane4 *b, sl_lane4 *x);

#endif /* SILK_FACTOR_H */
