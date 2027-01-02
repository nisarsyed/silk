#include <math.h>
#include <string.h>

#include "crossings.h"
#include "fixture.h"
#include "global.h"
#include "silk_test.h"
#include "suites.h"

/* Self contact in the global solver. */

#define SL_TEST_DT (1.0f / 60.0f)

static const sl_collider k_ground = {
    SL_COLLIDER_PLANE, { 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, 0.0f, 0.5f
};

/* A sheet 0.8 m square stands between a floor and a wall, held along its top.
 * Let go, it folds down along the wall, resting on floor, wall and itself at
 * once. Each seed shifts it a little differently. */
static bool sl_stand_scene(sl_world *w, uint32_t seed)
{
    const uint32_t cells = 12u;
    const sl_collider wall = { SL_COLLIDER_PLANE,
                               sl_vec3_make(0.0f, 0.0f, -0.12f),
                               sl_vec3_make(0.0f, 0.0f, 1.0f), 0.0f, 0.3f };
    uint32_t id = 0;
    sl_world_config c = sl_test_config(169u, 288u);
    c.solver = SL_CLOTH_SOLVER_GLOBAL;
    c.self_contact_capacity = 2048u;
    sl_test_grid g = sl_test_grid_make(
        sl_vec3_make(-0.4f, 0.81f, 0.0f), sl_vec3_make(0.8f, 0.0f, 0.0f),
        sl_vec3_make(0.0f, -0.8f, 0.0f), cells, cells);
    for (uint32_t i = cells + 1u; i < g.vertex_count; i++) {
        g.positions[i].z += sl_test_randf(&seed, -1.0e-4f, 1.0e-4f);
    }
    sl_cloth_desc d = sl_test_cloth_desc();
    d.damping = 20.0f;
    d.drag = 0.6f;
    d.positions = g.positions;
    d.vertex_count = g.vertex_count;
    d.indices = g.indices;
    d.triangle_count = g.triangle_count;
    bool ok = sl_world_init(w, &c) && sl_world_cloth_add(w, &d, &id) &&
              sl_world_collider_add(w, &k_ground, &id) &&
              sl_world_collider_add(w, &wall, &id) &&
              sl_world_wind_set(w, sl_vec3_make(-0.15f, 0.0f, -0.6f));
    for (uint32_t k = 0; ok && k < 9u; k++) {
        ok = sl_world_vertex_pin_set(w, 0u, k * cells / 8u, true);
    }
    sl_test_grid_free(&g);
    return ok;
}

/* What the next move of the solver would gain, J, if no vertex moved in the
 * last step; else 0. */
static double sl_left_undone(const sl_world_state *s)
{
    const sl_global *g = s->global;
    double gain = 0.0;
    for (uint32_t i = 0; i < s->vertex_count; i++) {
        if (sl_vec3_length_sq(s->velocity[i]) > 0.0f) {
            return 0.0;
        }
        for (uint32_t l = 0; l < 3u; l++) {
            gain += (double)(g->slope[i].v[l] * g->direction[i].v[l]);
        }
    }
    return gain;
}

static void test_cloth_stops_only_in_balance(void)
{
    /* When the solver finds no move it accepts, the cloth stops where it is,
     * even in the air, free of crossings and calm. At rest 1e-7 J are left
     * to gain; stopped by a mistake in contact it was 1e-5 to 1e-3. */
    for (uint32_t seed = 1; seed <= 5u; seed++) {
        sl_world world = { 0 };
        SL_EXPECT(sl_stand_scene(&world, seed));
        double undone = 0.0;
        for (uint32_t step = 0; step < 120u; step++) {
            if (step % 3u == 0u && step < 27u) {
                SL_EXPECT(sl_world_vertex_pin_set(
                    &world, 0u, (8u - step / 3u) * 12u / 8u, false));
            }
            sl_world_step(&world, SL_TEST_DT);
            undone = fmax(undone, sl_left_undone(world.state));
        }
        SL_EXPECT(undone < 1.0e-6);
        SL_EXPECT_INT_EQ(sl_crossings(world.state), 0);
        sl_world_destroy(&world);
    }
}

static bool sl_add_patch(sl_world *w, sl_vec3 origin, sl_vec3 u, sl_vec3 v,
                         uint32_t cells_u, uint32_t cells_v, float thickness,
                         float friction, uint32_t *cloth)
{
    sl_cloth_desc d = sl_test_cloth_desc();
    d.thickness = thickness;
    d.friction = friction;
    sl_test_grid g = sl_test_grid_make(origin, u, v, cells_u, cells_v);
    d.positions = g.positions;
    d.vertex_count = g.vertex_count;
    d.indices = g.indices;
    d.triangle_count = g.triangle_count;
    const bool ok = sl_world_cloth_add(w, &d, cloth);
    sl_test_grid_free(&g);
    return ok;
}

/* A sheet falls 1 m onto one held by its corners. It arrives at 4 m/s, 18 mm
 * per substep, nine times the distance at which the two push apart: only the
 * limits on motion keep it from passing through. Returns the crossings
 * seen. */
static uint32_t sl_drop_run(uint32_t capacity, sl_test_scramble *scramble,
                            uint32_t *dropped, uint64_t *hash)
{
    sl_world world = { 0 };
    sl_world_config c = sl_test_config(300u, 500u);
    c.solver = SL_CLOTH_SOLVER_GLOBAL;
    c.self_contact_capacity = capacity;
    if (scramble != NULL) {
        c.parallel_for = sl_test_scrambled_for;
        c.parallel_context = scramble;
    }
    const sl_vec3 along = sl_vec3_make(0.0f, 0.0f, 1.0f);
    uint32_t below = 0;
    uint32_t above = 0;
    SL_EXPECT(sl_world_init(&world, &c));
    SL_EXPECT(sl_add_patch(&world, sl_vec3_zero(),
                           sl_vec3_make(1.0f, 0.0f, 0.0f), along, 10u, 10u,
                           0.001f, 0.5f, &below));
    SL_EXPECT(sl_add_patch(&world, sl_vec3_make(0.23f, 1.0f, 0.21f),
                           sl_vec3_make(0.5f, 0.0f, 0.1f),
                           sl_vec3_make(-0.1f, 0.0f, 0.5f), 7u, 7u, 0.001f,
                           0.5f, &above));
    const uint32_t corners[4] = { 0u, 10u, 110u, 120u };
    for (uint32_t k = 0; k < 4u; k++) {
        SL_EXPECT(sl_world_vertex_pin_set(&world, below, corners[k], true));
    }
    uint32_t crossings = 0;
    *dropped = 0u;
    for (uint32_t step = 0; step < 45u; step++) {
        sl_world_step(&world, SL_TEST_DT);
        *dropped += sl_world_stats_get(&world).self_contact_dropped;
        crossings += sl_crossings(world.state);
    }
    /* A level sheet can also pass through within one step. */
    const sl_vec3 *x = sl_world_cloth_positions(&world, below);
    const sl_vec3 *y = sl_world_cloth_positions(&world, above);
    float low = x[0].y;
    float high = y[0].y;
    for (uint32_t i = 0; i < sl_world_cloth_vertex_count(&world, below); i++) {
        low = sl_min(low, x[i].y);
    }
    for (uint32_t i = 0; i < sl_world_cloth_vertex_count(&world, above); i++) {
        high = sl_max(high, y[i].y);
    }
    crossings += (high < low) ? 1u : 0u;
    *hash = sl_test_world_hash(&world);
    sl_world_destroy(&world);
    return crossings;
}

static void test_fast_cloth_never_passes_through(void)
{
    uint32_t dropped = 0;
    uint64_t hash = 0;
    SL_EXPECT(sl_drop_run(0u, NULL, &dropped, &hash) > 0u);
    SL_EXPECT_INT_EQ(sl_drop_run(4096u, NULL, &dropped, &hash), 0);
    SL_EXPECT_INT_EQ(dropped, 0);
    /* Contacts without room cost motion, never a crossing. */
    SL_EXPECT_INT_EQ(sl_drop_run(10u, NULL, &dropped, &hash), 0);
    SL_EXPECT(dropped > 0u);
}

static void test_cloth_pulled_hard_never_passes_through(void)
{
    /* A patch pulled 0.4 m through a sheet held by its rim, and about. Their
     * edges end up micrometers apart while they slide, where the slightest
     * tilt of the plane between them lets one through. With room for 200
     * contacts most are dropped, also between neighbours in one cloth. */
    for (uint32_t k = 0; k < 2u; k++) {
        sl_world world = { 0 };
        sl_world_config c = sl_test_config(300u, 500u);
        c.solver = SL_CLOTH_SOLVER_GLOBAL;
        c.self_contact_capacity = (k == 0u) ? 4096u : 200u;
        const float thickness = sl_test_cloth_desc().thickness;
        uint32_t below = 0;
        uint32_t above = 0;
        SL_EXPECT(sl_world_init(&world, &c));
        SL_EXPECT(sl_add_patch(&world, sl_vec3_make(-0.4f, 0.0f, -0.4f),
                               sl_vec3_make(0.8f, 0.0f, 0.0f),
                               sl_vec3_make(0.0f, 0.0f, 0.8f), 12u, 12u,
                               thickness, 0.5f, &below));
        SL_EXPECT(sl_add_patch(&world, sl_vec3_make(-0.1f, 0.03f, -0.3f),
                               sl_vec3_make(0.3f, 0.0f, 0.2f),
                               sl_vec3_make(-0.2f, 0.0f, 0.3f), 7u, 7u,
                               thickness, 0.5f, &above));
        for (uint32_t i = 0; i < 169u; i++) {
            if (i % 13u == 0u || i % 13u == 12u || i < 13u || i >= 156u) {
                SL_EXPECT(sl_world_vertex_pin_set(&world, below, i, true));
            }
        }
        sl_vec3 home[64];
        memcpy(home, sl_world_cloth_positions(&world, above), sizeof(home));
        for (uint32_t i = 0; i < 64u; i++) {
            SL_EXPECT(sl_world_vertex_attach_set(&world, above, i, 80.0f));
        }
        uint32_t crossings = 0;
        for (uint32_t step = 0; step < 40u; step++) {
            const float t = (float)step * SL_TEST_DT;
            const sl_vec3 by = sl_vec3_make(0.15f * sinf(9.0f * t), -0.4f,
                                            0.15f * sinf(13.0f * t));
            for (uint32_t i = 0; i < 64u; i++) {
                SL_EXPECT(sl_world_vertex_target_set(&world, above, i,
                                                     sl_vec3_add(home[i], by)));
            }
            sl_world_step(&world, SL_TEST_DT);
            crossings += sl_crossings(world.state);
        }
        SL_EXPECT_INT_EQ(crossings, 0);
        sl_world_destroy(&world);
    }
}

static void test_cloth_holds_or_slides_on_cloth(void)
{
    /* A patch on a pinned sheet at 20 degrees, tan = 0.364. At mu = 0.8 it
     * must stay, but for the friction springs' creep. At 0.1 Coulomb's law
     * gives 0.307 m in 0.5 s; the edges of the two meshes catch on each
     * other, and a converged run slides 0.20 m. With 16 substeps the first
     * move into contact is far too long, and giving up on it froze the
     * patch, with any friction. */
    const float angle = 20.0f * SL_PI / 180.0f;
    const sl_vec3 n = sl_vec3_make(-sinf(angle), cosf(angle), 0.0f);
    const sl_vec3 down = sl_vec3_make(-cosf(angle), -sinf(angle), 0.0f);
    for (uint32_t k = 0; k < 4u; k++) {
        const float mu = (k % 2u == 0u) ? 0.8f : 0.1f;
        sl_world world = { 0 };
        sl_world_config c = sl_test_config(400u, 700u);
        c.solver = SL_CLOTH_SOLVER_GLOBAL;
        c.self_contact_capacity = 4096u;
        c.substep_count = (k < 2u) ? 0u : 16u;
        const float thickness = sl_test_cloth_desc().thickness;
        uint32_t below = 0;
        uint32_t above = 0;
        SL_EXPECT(sl_world_init(&world, &c));
        SL_EXPECT(sl_add_patch(&world, sl_vec3_scale(down, -0.1f), down,
                               sl_vec3_make(0.0f, 0.0f, 0.4f), 25u, 10u,
                               thickness, mu, &below));
        for (uint32_t i = 0; i < sl_world_cloth_vertex_count(&world, below);
             i++) {
            SL_EXPECT(sl_world_vertex_pin_set(&world, below, i, true));
        }
        SL_EXPECT(sl_add_patch(&world,
                               sl_vec3_add(sl_vec3_scale(n, 2.0f * thickness),
                                           sl_vec3_make(0.0f, 0.0f, 0.1f)),
                               sl_vec3_scale(down, 0.2f),
                               sl_vec3_make(0.0f, 0.0f, 0.2f), 6u, 6u,
                               thickness, mu, &above));
        const sl_vec3 *x = sl_world_cloth_positions(&world, above);
        const sl_vec3 start = x[24];
        for (uint32_t step = 0; step < 30u; step++) {
            sl_world_step(&world, SL_TEST_DT);
        }
        const sl_vec3 moved = sl_vec3_sub(x[24], start);
        const float slid = sl_vec3_dot(moved, down);
        SL_EXPECT_NEAR(slid, (k % 2u == 0u) ? 0.0f : 0.23f,
                       (k % 2u == 0u) ? 0.5e-3f : 0.077f);
        SL_EXPECT_NEAR(sl_vec3_dot(moved, n), 0.0f, 3.0e-3f);
        sl_world_destroy(&world);
    }
}

static void test_contact_repeats_exactly(void)
{
    sl_test_scramble scramble = { 0x9E3779B9u, 0u };
    uint32_t dropped = 0;
    uint64_t hash[3] = { 0u, 1u, 2u };
    (void)sl_drop_run(4096u, NULL, &dropped, &hash[0]);
    (void)sl_drop_run(4096u, NULL, &dropped, &hash[1]);
    (void)sl_drop_run(4096u, &scramble, &dropped, &hash[2]);
    SL_EXPECT(hash[1] == hash[0]);
    SL_EXPECT(hash[2] == hash[0]);
}

static const sl_test_case k_cases[] = {
    { "stops_only_in_balance", test_cloth_stops_only_in_balance },
    { "fast_cloth_uncrossed", test_fast_cloth_never_passes_through },
    { "hard_pull_uncrossed", test_cloth_pulled_hard_never_passes_through },
    { "cloth_slides_on_cloth", test_cloth_holds_or_slides_on_cloth },
    { "repeats_exactly", test_contact_repeats_exactly },
};

int sl_global_self_suite(void)
{
    return sl_run_suite("global_self", k_cases,
                        (int)(sizeof(k_cases) / sizeof(k_cases[0])));
}
