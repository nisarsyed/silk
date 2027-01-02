#ifndef SILK_GLOBAL_SELF_H
#define SILK_GLOBAL_SELF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bvh.h"
#include "factor.h"
#include "silk/world.h"

/* Self contact and cloth-cloth contact in the global solver.
 *
 * Detection finds every vertex-triangle and edge-edge pair that share no
 * vertex and are closer than the query radius: twice the thickness plus a
 * margin. Each becomes a plane between the two, fixed until the next
 * detection, with two uses.
 *
 * Contact. Where Offset Geometric Contact (contact.h) has a contact, the
 * pair pushes along the plane's normal with its energy, and friction holds
 * it with a spring of limited force. Both are part of the potential.
 *
 * Limits. The two sides may approach along the normal by less than their
 * distance, so no step can take one through the other. Pairs not found are
 * at least the query radius apart; those stay apart while nearby cloth moves
 * by less than that relative to each other, which one walk over the tree
 * checks. Only relative motion counts, so cloth that falls or turns as a
 * whole needs no new detection. */

typedef struct sl_box {
    sl_lane4 lo;
    sl_lane4 hi;
} sl_box;

/* Vertex 0 against triangle 1, 2, 3, or edge 0, 1 against edge 2, 3. The
 * normal points to the first side; [3] is the distance at detection, m. */
typedef struct sl_guard {
    uint32_t vertex[4];
    sl_lane4 normal;
} sl_guard;

/* A pair with a contact. Its gap is base + normal . slip. */
typedef struct sl_touch {
    uint32_t vertex[4];
    float weight[4]; /* of the separation, sum to zero */
    sl_lane4 normal;
    sl_lane4 slip;   /* relative motion since the substep began, m */
    float share;     /* weight in the energy, 1/2 or 1 */
    float base;      /* gap when the substep began, m */
    float radius;    /* m */
    float friction;  /* combined coefficient */
    float grip;      /* largest friction force, N */
    float stiffness; /* N/m, of contact and of friction that holds */
    bool edges;      /* 0, 1 against 2, 3; else 0 against the rest */
} sl_touch;

typedef struct sl_near {
    uint32_t touch_capacity;
    uint32_t guard_capacity;
    uint32_t vertex_capacity;
    uint32_t triangle_capacity;
    sl_touch *touch;
    uint32_t touch_count;
    sl_guard *guard; /* vertex-triangle from the front, edges from the back */
    uint32_t face_count;
    uint32_t edge_count;
    sl_lane4 *trial; /* positions that push and block are for */
    sl_lane4 *push;  /* per vertex: contact force, N */
    sl_lane4 *block; /* 3 per vertex: its stiffness, by columns, N/m */
    sl_lane4 *safe;  /* positions at the last detection */
    sl_lane4 *start; /* positions when the substep began */
    sl_lane4 *moved; /* since the last detection */
    sl_bvh tree;     /* over triangles; only its topology is used */
    sl_box *node_box;
    sl_box *node_moved;
    sl_box *triangle_box; /* in leaf order */
    /* Vertices and edges, each listed in the leaf of one of its triangles. */
    uint32_t *leaf_vertex_offset; /* per node */
    uint32_t *leaf_vertex;
    uint32_t *leaf_edge_offset;
    uint32_t *leaf_edge; /* 2 per edge */
    sl_box *edge_box;
    /* Patches: a leaf with the later leaves that share a vertex with it.
     * Cloth that is flat there cannot meet itself until it deforms, so a
     * patch is only searched again once its slack is used up. */
    uint32_t *patch_leaf_offset; /* per node */
    uint32_t *patch_leaf;
    uint32_t *patch_vertex_offset;
    uint32_t *patch_vertex;   /* those of the leaf itself first */
    uint32_t *leaf_cover_end; /* and where they end */
    float *slack;             /* per node, m */
    float *slack_found;       /* what it was when last searched */
    float *room;              /* least distance past query of pairs not found */
    uint32_t *leaf_of;        /* triangle -> node; build only */
    uint32_t *stamp;          /* per vertex and node; build only */
    float reach;              /* m, pairs are measured up to here */
    float nearest;            /* m, least distance measured past query */
    float query;              /* m, of the last detection */
    float margin;             /* m, part of query */
    float apart;              /* least distance of pairs without a guard, m */
    float apart_patch;        /* the same within patches */
    float closest;            /* least distance of pairs with one */
    float pace;               /* relative motion to expect before the next, m */
    uint32_t age;             /* substeps since the last detection */
    float floor;              /* m, see sl_near_detect */
    float h;                  /* s, the substep */
    float travel;             /* relative motion at the last limit, m */
    bool valid;               /* detected since the topology changed */
    float used;               /* share of their room the limits used at the last
                               * accepted position */
    float used_now;           /* and at the present one */
    bool moved_far;           /* the present one is worth a detection */
    bool stale;               /* detect before going on */
    bool fresh;               /* no move accepted since the last detection */
    bool pushed;              /* the last trial took a pair to its limit */
} sl_near;

void sl_near_size(sl_near *near, uint32_t vertex_capacity,
                  uint32_t triangle_capacity, uint32_t touch_capacity);
void sl_near_layout(sl_near *near, unsigned char *base, size_t *cursor);

/* Builds the tree over the current topology, after a cloth is added. */
void sl_near_build(sl_world_state *state);

/* Starts a substep from g->x. */
void sl_near_begin(sl_world_state *state, float h);
/* Keeps the trial g->x free of crossings. What it cannot allow it cuts back
 * towards `last`, the accepted position; NULL is the last detection's. */
void sl_near_limit(sl_world_state *state, const sl_lane4 *last);
/* g->x, as last limited, is the new accepted position. */
void sl_near_accept(sl_world_state *state);
/* After a trial failed: whether pairs held it back that a new detection gives
 * more room. If so, sl_near_refresh will detect. */
bool sl_near_renew(sl_world_state *state);
/* Detects again if the last move needs it, and then returns true; g->x must
 * be limited. */
bool sl_near_refresh(sl_world_state *state);
/* Sets the friction loads for g->x, where sl_near_gradient or a detection
 * last ran, and adds what that changes to g->gradient. Returns the change in
 * energy, J. */
double sl_near_load(sl_world_state *state);
/* Adds the contacts' gradient to g->gradient; returns their energy, J. */
double sl_near_gradient(sl_world_state *state);

/* Contact force and stiffness of every vertex at g->x, for sl_near_block. */
void sl_near_blocks(sl_world_state *state);
/* Adds vertex i's contact force and stiffness to those of a block solve. They
 * are linear from the last sl_near_blocks, its neighbours fixed there. */
void sl_near_block(const sl_world_state *state, uint32_t i, sl_vec3 *force,
                   sl_mat3 *hessian);

/* The two points of contact k, on its first and second side, at the current
 * positions. */
void sl_near_touch_points(const sl_world_state *state, uint32_t k, sl_vec3 *a,
                          sl_vec3 *b);

#endif /* SILK_GLOBAL_SELF_H */
