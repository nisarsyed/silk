#include <math.h>

#include "energy.h"
#include "fixture.h"
#include "silk_test.h"
#include "suites.h"
#include "world_internal.h"

#define SL_TEST_DT (1.0f / 60.0f)

static void sl_run(sl_world *w, uint32_t steps)
{
    for (uint32_t k = 0; k < steps; k++) {
        sl_world_step(w, SL_TEST_DT);
    }
}

static sl_world_config sl_global_config(uint32_t vertices, uint32_t triangles)
{
    sl_world_config c = sl_test_config(vertices, triangles);
    c.solver = SL_CLOTH_SOLVER_GLOBAL;
    return c;
}

/* A level square sheet with its first corner at origin, spanning side
 * meters along +x and +z. */
static bool sl_add_level_sheet(sl_world *world, const sl_cloth_desc *desc,
                               sl_vec3 origin, float side, uint32_t cells,
                               uint32_t *cloth)
{
    sl_test_grid g =
        sl_test_grid_make(origin, sl_vec3_make(side, 0.0f, 0.0f),
                          sl_vec3_make(0.0f, 0.0f, side), cells, cells);
    sl_cloth_desc d = *desc;
    d.positions = g.positions;
    d.vertex_count = g.vertex_count;
    d.indices = g.indices;
    d.triangle_count = g.triangle_count;
    const bool ok = g.positions != NULL && sl_world_cloth_add(world, &d, cloth);
    sl_test_grid_free(&g);
    return ok;
}

static bool sl_all_finite(const sl_world *w)
{
    const sl_world_state *s = w->state;
    for (uint32_t i = 0; i < s->vertex_count; i++) {
        if (!sl_vec3_is_finite(s->position[i]) ||
            !sl_vec3_is_finite(s->velocity[i])) {
            return false;
        }
    }
    return true;
}

static void test_config_selects_the_solver(void)
{
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(200u, 400u);
    c.self_contact_capacity = 100u;
    SL_EXPECT(!sl_world_init(&world, &c)); /* no self contact yet */
    c.self_contact_capacity = 0u;
    c.solver = (sl_cloth_solver)2;
    SL_EXPECT(!sl_world_init(&world, &c));
    SL_EXPECT(world.state == NULL);

    c.solver = SL_CLOTH_SOLVER_GLOBAL;
    sl_cloth_desc d = sl_test_cloth_desc();
    d.membrane_mu = 1.0e5f; /* the block solver would raise its substeps */
    SL_EXPECT(sl_test_sheet(&world, &c, &d, 1.0f, 8u, 1.0f, true));
    sl_world_step(&world, SL_TEST_DT);
    SL_EXPECT_INT_EQ(sl_world_stats_get(&world).substep_count,
                     SL_GLOBAL_SUBSTEP_COUNT_DEFAULT);
    const sl_collider sphere = { SL_COLLIDER_SPHERE, sl_vec3_zero(),
                                 sl_vec3_zero(), 0.25f, 0.5f };
    uint32_t id = 7u;
    SL_EXPECT(sl_world_collider_add(&world, &sphere, &id));
    sl_world_step(&world, SL_TEST_DT);
    SL_EXPECT_INT_EQ(sl_world_stats_get(&world).substep_count,
                     SL_GLOBAL_CONTACT_SUBSTEP_COUNT_DEFAULT);
    SL_EXPECT_INT_EQ(world.state->iteration_count,
                     SL_GLOBAL_ITERATION_COUNT_DEFAULT);
    sl_world_destroy(&world);
}

/* The constant matrix over cloth c, built triangle by triangle and stencil
 * by stencil, times x. Slow, and independent of global.c's assembly. */
static void sl_matrix_apply(const sl_world_state *s, uint32_t c, float h,
                            const double (*x)[3], double (*out)[3])
{
    const sl_cloth_record *rec = &s->cloths[c];
    const uint32_t v0 = rec->vertex_offset;
    for (uint32_t i = 0; i < rec->vertex_count; i++) {
        const double w = (double)s->mass[v0 + i] / ((double)h * (double)h) +
                         (double)s->attach_stiffness[v0 + i];
        for (uint32_t l = 0; l < 3u; l++) {
            out[i][l] = w * x[i][l];
        }
    }
    const double stiffness =
        2.0 * (double)rec->membrane_mu + (double)rec->membrane_lambda;
    for (uint32_t t = rec->triangle_offset;
         t < rec->triangle_offset + rec->triangle_count; t++) {
        const float *r = s->triangle_rest + 4u * t;
        const double w[3][2] = { { -(double)r[0] - (double)r[2],
                                   -(double)r[1] - (double)r[3] },
                                 { (double)r[0], (double)r[1] },
                                 { (double)r[2], (double)r[3] } };
        for (uint32_t a = 0; a < 3u; a++) {
            for (uint32_t b = 0; b < 3u; b++) {
                const double entry = stiffness * (double)s->triangle_area[t] *
                                     (w[a][0] * w[b][0] + w[a][1] * w[b][1]);
                for (uint32_t l = 0; l < 3u; l++) {
                    out[s->triangle_index[3u * t + a] - v0][l] +=
                        entry * x[s->triangle_index[3u * t + b] - v0][l];
                }
            }
        }
    }
    for (uint32_t b = rec->bend_offset; b < rec->bend_offset + rec->bend_count;
         b++) {
        const uint32_t *idx = s->bend_index + 4u * b;
        const float *w = s->bend_weight + 4u * b;
        for (uint32_t l = 0; l < 3u; l++) {
            double sum = 0.0;
            for (uint32_t k = 0; k < 4u; k++) {
                sum += (double)w[k] * x[idx[k] - v0][l];
            }
            /* The gradient of sl_bend_energy, scale k |sum|^2 / 2. */
            for (uint32_t k = 0; k < 4u; k++) {
                out[idx[k] - v0][l] += (double)rec->bending_stiffness *
                                       (double)s->bend_scale[b] * (double)w[k] *
                                       sum;
            }
        }
    }
}

static void test_factor_solves_its_matrix(void)
{
    /* Two cloths of different size share the pool; one has a pin and an
     * attachment. A random right-hand side must come back from A^-1 A. */
    enum { CELLS = 14, COUNT = (CELLS + 1) * (CELLS + 1) };
    static double x[COUNT][3];
    static double b[COUNT][3];
    static sl_lane4 rhs[COUNT];
    static sl_lane4 out[COUNT];
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(400u, 800u);
    SL_EXPECT(sl_world_init(&world, &c));
    sl_cloth_desc d = sl_test_cloth_desc();
    d.bending_stiffness = 1.0e-2f;
    uint32_t cloth = 0;
    SL_EXPECT(sl_add_level_sheet(&world, &d, sl_vec3_zero(), 0.3f, 5u, &cloth));
    SL_EXPECT(
        sl_add_level_sheet(&world, &d, sl_vec3_zero(), 1.0f, CELLS, &cloth));
    SL_EXPECT(sl_world_vertex_pin_set(&world, 1u, 20u, true));
    SL_EXPECT(sl_world_vertex_attach_set(&world, 1u, 100u, 500.0f));
    sl_world_step(&world, SL_TEST_DT); /* factors */

    sl_world_state *s = world.state;
    uint32_t seed = 0xA5A5u;
    for (uint32_t i = 0; i < COUNT; i++) {
        for (uint32_t l = 0; l < 3u; l++) {
            x[i][l] = (double)sl_test_randf(&seed, -1.0f, 1.0f);
        }
    }
    x[20][0] = 0.0; /* pinned: left out of the system */
    x[20][1] = 0.0;
    x[20][2] = 0.0;
    sl_matrix_apply(s, 1u, SL_TEST_DT, (const double (*)[3])x, b);
    for (uint32_t i = 0; i < COUNT; i++) {
        rhs[i] = (sl_lane4){ { (float)b[i][0], (float)b[i][1], (float)b[i][2],
                               0.0f } };
    }
    sl_factor_solve(&s->global->pool, &s->global->cloths[1].factor, rhs, out);
    double worst = 0.0;
    for (uint32_t i = 0; i < COUNT; i++) {
        for (uint32_t l = 0; l < 3u; l++) {
            worst = fmax(worst, fabs((double)out[i].v[l] - x[i][l]));
        }
    }
    SL_EXPECT(worst < 1e-3); /* float, at a condition number near 1e3 */
    SL_EXPECT(out[20].v[0] == 0.0f && out[20].v[1] == 0.0f); /* exactly */
    sl_world_destroy(&world);
}

static void test_gradient_matches_the_shared_energy(void)
{
    /* sl_solver_energy is the potential the vertex blocks minimize. The
     * global solver's energy may differ from it by a constant only, and its
     * gradient must be the slope. */
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(200u, 400u);
    sl_cloth_desc d = sl_test_cloth_desc();
    d.bending_stiffness = 1.0e-2f;
    SL_EXPECT(sl_test_sheet(&world, &c, &d, 0.5f, 6u, 1.0f, true));
    SL_EXPECT(sl_world_vertex_attach_set(&world, 0u, 30u, 300.0f));
    sl_run(&world, 3u);
    sl_world_state *s = world.state;
    sl_global *g = s->global;
    uint32_t seed = 0x51F15EEDu;
    double offset = 0.0;
    for (uint32_t round = 0; round < 4u; round++) {
        for (uint32_t i = 0; i < s->vertex_count; i++) {
            if (s->pinned[i] == 0u) {
                s->position[i] = sl_vec3_add(
                    s->position[i],
                    sl_vec3_make(sl_test_randf(&seed, -5e-3f, 5e-3f),
                                 sl_test_randf(&seed, -5e-3f, 5e-3f),
                                 sl_test_randf(&seed, -5e-3f, 5e-3f)));
            }
            const sl_vec3 p = s->position[i];
            const sl_vec3 y = s->inertia_target[i];
            g->x[i] = (sl_lane4){ { p.x, p.y, p.z, 0.0f } };
            g->target[i] = (sl_lane4){ { y.x, y.y, y.z, 0.0f } };
        }
        const double mine = sl_global_gradient(s, 0u);
        const double shared = sl_solver_energy(s, SL_TEST_DT);
        offset = (round == 0u) ? mine - shared : offset;
        SL_EXPECT(fabs(mine - shared - offset) < 1e-5 * fabs(shared));
        for (uint32_t i = 0; i < s->vertex_count; i += 5u) {
            const sl_vec3 p = s->position[i];
            const float eps = 1e-4f;
            s->position[i].y = p.y + eps;
            const double plus = sl_solver_energy(s, SL_TEST_DT);
            s->position[i].y = p.y - eps;
            const double minus = sl_solver_energy(s, SL_TEST_DT);
            s->position[i] = p;
            const double slope = (s->pinned[i] != 0u)
                                     ? 0.0
                                     : (plus - minus) / (2.0 * (double)eps);
            SL_EXPECT(fabs((double)g->gradient[i].v[1] - slope) <
                      0.01 * fabs(slope) + 0.01);
        }
    }
    sl_world_destroy(&world);
}

static void test_free_fall_matches_backward_euler(void)
{
    /* The constant matrix is exact for a rigid shift, so one iteration
     * solves free fall, however stiff the sheet:
     * y = y0 - g h^2 N (N + 1) / 2 after N steps. */
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(200u, 400u);
    sl_cloth_desc d = sl_test_cloth_desc();
    d.membrane_mu = 1.0e5f;
    d.membrane_lambda = 1.0e5f;
    d.damping = 50.0f;
    SL_EXPECT(sl_test_sheet(&world, &c, &d, 1.0f, 8u, 1.0f, false));
    sl_run(&world, 30u);
    const float fall = 9.81f * SL_TEST_DT * SL_TEST_DT * 30.0f * 31.0f * 0.5f;
    SL_EXPECT_NEAR(sl_world_cloth_positions(&world, 0u)[40].y, 0.5f - fall,
                   1e-3f);
    SL_EXPECT_NEAR(sl_world_cloth_velocities(&world, 0u)[40].y,
                   -9.81f * SL_TEST_DT * 30.0f, 5e-3f);
    sl_world_destroy(&world);
}

/* Largest and mean relative change of edge length, ignoring edges that
 * touch a pin. rest holds the undeformed positions. */
static void sl_strain_of(const sl_world *w, const sl_vec3 *rest, double *max,
                         double *mean)
{
    const sl_world_state *s = w->state;
    double sum = 0.0;
    uint32_t count = 0;
    *max = 0.0;
    for (uint32_t e = 0; e < s->edge_count; e++) {
        const uint32_t a = s->edge_index[2u * e];
        const uint32_t b = s->edge_index[2u * e + 1u];
        if (s->pinned[a] != 0u || s->pinned[b] != 0u) {
            continue;
        }
        const float now =
            sl_vec3_length(sl_vec3_sub(s->position[a], s->position[b]));
        const float then = sl_vec3_length(sl_vec3_sub(rest[a], rest[b]));
        const double strain = fabs((double)(now / then) - 1.0);
        *max = fmax(*max, strain);
        sum += strain;
        count++;
    }
    *mean = sum / (double)count;
}

static void test_hanging_sheet_settles(void)
{
    /* The scene and bounds of the block solver's test, with tighter ones on
     * stretch: the converged equilibrium stretches under 0.5%, and the block
     * solver leaves 2.9%. */
    enum { CELLS = 20, COUNT = (CELLS + 1) * (CELLS + 1) };
    static sl_vec3 rest[COUNT];
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(500u, 1000u);
    sl_cloth_desc d = sl_test_cloth_desc();
    d.damping = 20.0f;
    d.drag = 0.6f;
    SL_EXPECT(sl_test_sheet(&world, &c, &d, 1.0f, CELLS, 1.0f, true));
    memcpy(rest, world.state->position, sizeof(rest));
    sl_run(&world, 240u);
    double max = 0.0;
    double mean = 0.0;
    sl_strain_of(&world, rest, &max, &mean);
    SL_EXPECT(max < 0.01);
    SL_EXPECT(mean < 0.002);
    float speed = 0.0f;
    for (uint32_t i = 0; i < COUNT; i++) {
        speed = sl_max(speed, sl_vec3_length(world.state->velocity[i]));
    }
    SL_EXPECT(speed < 0.1f);
    const sl_vec3 *x = sl_world_cloth_positions(&world, 0u);
    SL_EXPECT(x[0].x == rest[0].x && x[0].y == rest[0].y); /* pins held */
    SL_EXPECT(x[CELLS].x == rest[CELLS].x);
    SL_EXPECT(x[430].y < 0.2f);
    sl_world_destroy(&world);
}

/* Positions of a level 1 m sheet swinging from two corners, after each of
 * `steps` steps. */
static bool sl_swing(sl_cloth_solver solver, uint32_t cells, uint32_t substeps,
                     uint32_t iterations, uint32_t steps, sl_vec3 *out)
{
    sl_world world = { 0 };
    const uint32_t n = (cells + 1u) * (cells + 1u);
    sl_world_config c = sl_test_config(n, 2u * cells * cells);
    c.solver = solver;
    c.substep_count = substeps;
    c.iteration_count = iterations;
    sl_cloth_desc d = sl_test_cloth_desc();
    d.damping = 20.0f;
    d.drag = 0.6f;
    uint32_t cloth = 0;
    const bool ok =
        sl_world_init(&world, &c) &&
        sl_add_level_sheet(&world, &d, sl_vec3_zero(), 1.0f, cells, &cloth) &&
        sl_world_vertex_pin_set(&world, 0u, 0u, true) &&
        sl_world_vertex_pin_set(&world, 0u, cells, true);
    for (uint32_t k = 0; ok && k < steps; k++) {
        sl_world_step(&world, SL_TEST_DT);
        memcpy(out + (size_t)k * n, sl_world_cloth_positions(&world, 0u),
               n * sizeof(*out));
    }
    sl_world_destroy(&world);
    return ok;
}

static double sl_rms(const sl_vec3 *a, const sl_vec3 *b, uint32_t count)
{
    double sum = 0.0;
    for (uint32_t i = 0; i < count; i++) {
        sum += (double)sl_vec3_length_sq(sl_vec3_sub(a[i], b[i]));
    }
    return sqrt(sum / (double)count);
}

static void test_defaults_are_closer_to_converged_than_blocks(void)
{
    /* Pins the default substep and iteration counts by what they are for:
     * better accuracy than the block solver's defaults, over the first
     * 0.6 s of a swing. Converged block sweeps then land where the
     * converged global solver does: both minimize the same potential. */
    enum { CELLS = 12, COUNT = (CELLS + 1) * (CELLS + 1), STEPS = 36 };
    static sl_vec3 converged[COUNT * STEPS];
    static sl_vec3 other[COUNT * STEPS];
    SL_EXPECT(
        sl_swing(SL_CLOTH_SOLVER_GLOBAL, CELLS, 16u, 20u, STEPS, converged));
    SL_EXPECT(sl_swing(SL_CLOTH_SOLVER_VBD, CELLS, 0u, 0u, STEPS, other));
    const double block_error = sl_rms(other, converged, COUNT * STEPS);
    SL_EXPECT(sl_swing(SL_CLOTH_SOLVER_GLOBAL, CELLS, 0u, 0u, STEPS, other));
    const double default_error = sl_rms(other, converged, COUNT * STEPS);
    SL_EXPECT(default_error < 0.6 * block_error);
    SL_EXPECT(sl_swing(SL_CLOTH_SOLVER_VBD, CELLS, 32u, 16u, STEPS, other));
    SL_EXPECT(sl_rms(other, converged, COUNT * STEPS) < 0.1 * block_error);
}

static double sl_total_energy(const sl_world *w, const sl_cloth_desc *d)
{
    const sl_world_state *s = w->state;
    double energy = 0.0;
    for (uint32_t i = 0; i < s->vertex_count; i++) {
        energy += (double)s->mass[i] *
                  (0.5 * (double)sl_vec3_length_sq(s->velocity[i]) +
                   9.81 * (double)s->position[i].y);
    }
    for (uint32_t t = 0; t < s->triangle_count; t++) {
        const uint32_t *idx = s->triangle_index + 3u * t;
        const sl_vec3 xs[3] = { s->position[idx[0]], s->position[idx[1]],
                                s->position[idx[2]] };
        energy += (double)sl_membrane_energy(
            xs, s->triangle_rest + 4u * t, s->triangle_area[t], d->membrane_mu,
            d->membrane_lambda);
    }
    return energy;
}

static void test_swinging_sheet_never_gains_energy(void)
{
    /* Soft to very stiff, at one substep: 1e6 N/m would take the block
     * solver past its substep limit. */
    const float stiffness[4] = { 2.0e2f, 2.0e3f, 2.0e4f, 1.0e6f };
    for (uint32_t k = 0; k < 4u; k++) {
        sl_world world = { 0 };
        sl_world_config c = sl_global_config(500u, 1000u);
        sl_cloth_desc d = sl_test_cloth_desc();
        d.membrane_mu = stiffness[k];
        d.membrane_lambda = stiffness[k];
        uint32_t cloth = 0;
        SL_EXPECT(sl_world_init(&world, &c));
        SL_EXPECT(sl_add_level_sheet(&world, &d, sl_vec3_make(0.0f, 1.0f, 0.0f),
                                     1.0f, 20u, &cloth));
        for (uint32_t i = 0; i <= 20u; i++) {
            SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, i, true));
        }
        const double initial = sl_total_energy(&world, &d);
        double peak = initial;
        for (uint32_t step = 0; step < 180u; step++) {
            sl_world_step(&world, SL_TEST_DT);
            peak = fmax(peak, sl_total_energy(&world, &d));
        }
        SL_EXPECT(peak <= initial + 1e-3);
        SL_EXPECT(sl_all_finite(&world));
        sl_world_destroy(&world);
    }
}

static void test_pins_and_anchors_move_and_release(void)
{
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(200u, 400u);
    sl_cloth_desc d = sl_test_cloth_desc();
    d.damping = 20.0f;
    SL_EXPECT(sl_test_sheet(&world, &c, &d, 1.0f, 8u, 1.0f, true));
    sl_run(&world, 5u);
    const sl_vec3 target = sl_vec3_make(-0.45f, 1.05f, 0.05f);
    SL_EXPECT(sl_world_vertex_target_set(&world, 0u, 0u, target));
    sl_world_step(&world, SL_TEST_DT);
    const sl_vec3 *x = sl_world_cloth_positions(&world, 0u);
    SL_EXPECT(x[0].x == target.x && x[0].y == target.y && x[0].z == target.z);
    /* Moving a pin keeps the factorization; pinning marks it stale. */
    SL_EXPECT(!world.state->global->cloths[0].stale);
    SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 4u, true));
    SL_EXPECT(world.state->global->cloths[0].stale);
    sl_world_step(&world, SL_TEST_DT);
    /* Repeating a pin or an attachment changes nothing. */
    SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 4u, true));
    SL_EXPECT(!world.state->global->cloths[0].stale);
    SL_EXPECT(sl_world_vertex_attach_set(&world, 0u, 40u, 5.0f));
    SL_EXPECT(world.state->global->cloths[0].stale);
    sl_world_step(&world, SL_TEST_DT);
    SL_EXPECT(sl_world_vertex_attach_set(&world, 0u, 40u, 5.0f));
    SL_EXPECT(!world.state->global->cloths[0].stale);
    SL_EXPECT(sl_world_vertex_attach_set(&world, 0u, 40u, 0.0f));
    SL_EXPECT(world.state->global->cloths[0].stale);
    const sl_vec3 held = x[4];
    sl_run(&world, 10u);
    SL_EXPECT(x[4].x == held.x && x[4].y == held.y && x[4].z == held.z);

    /* Released, everything falls. */
    SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 0u, false));
    SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 4u, false));
    SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 8u, false));
    sl_run(&world, 30u);
    SL_EXPECT(x[0].y < target.y - 0.5f);
    SL_EXPECT(x[4].y < held.y - 0.5f);

    /* An anchor as stiff as allowed tracks its target like a pin. */
    SL_EXPECT(
        sl_world_vertex_attach_set(&world, 0u, 0u, SL_ATTACH_STIFFNESS_MAX));
    const sl_vec3 anchor = sl_vec3_add(x[0], sl_vec3_make(0.02f, 0.05f, 0.0f));
    SL_EXPECT(sl_world_vertex_target_set(&world, 0u, 0u, anchor));
    sl_world_step(&world, SL_TEST_DT);
    SL_EXPECT(sl_vec3_length(sl_vec3_sub(x[0], anchor)) < 1e-3f);
    SL_EXPECT(sl_all_finite(&world));
    sl_world_destroy(&world);
}

static void test_attachments_carry_the_weight(void)
{
    /* As in the block solver's test: each corner spring stretches by
     * M g / (4 k). Default iterations; that test needs 16. */
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(200u, 400u);
    sl_cloth_desc d = sl_test_cloth_desc();
    d.damping = 20.0f;
    d.drag = 0.6f;
    const float side = 0.5f;
    uint32_t cloth = 0;
    SL_EXPECT(sl_world_init(&world, &c));
    SL_EXPECT(sl_add_level_sheet(&world, &d, sl_vec3_make(0.0f, 1.0f, 0.0f),
                                 side, 8u, &cloth));
    const float k = 200.0f;
    const uint32_t corners[4] = { 0u, 8u, 72u, 80u };
    for (uint32_t j = 0; j < 4u; j++) {
        SL_EXPECT(sl_world_vertex_attach_set(&world, 0u, corners[j], k));
    }
    sl_run(&world, 600u);
    /* And then hangs still, although each step stops far from converged. */
    for (uint32_t i = 0; i < 81u; i++) {
        SL_EXPECT(sl_vec3_length(world.state->velocity[i]) < 1e-3f);
    }
    const float sag = d.density * side * side * 9.81f / (4.0f * k);
    for (uint32_t j = 0; j < 4u; j++) {
        SL_EXPECT_NEAR(1.0f -
                           sl_world_cloth_positions(&world, 0u)[corners[j]].y,
                       sag, 0.02f * sag);
    }
    sl_world_destroy(&world);
}

/* Two cloths with damping, drag and wind; one is grabbed half way. */
static uint64_t sl_scene_hash(uint32_t steps, sl_test_scramble *scramble)
{
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(600u, 1200u);
    if (scramble != NULL) {
        c.parallel_for = sl_test_scrambled_for;
        c.parallel_context = scramble;
    }
    c.wind = sl_vec3_make(0.0f, 0.0f, 3.0f);
    sl_cloth_desc d = sl_test_cloth_desc();
    d.damping = 20.0f;
    d.drag = 0.6f;
    uint32_t cloth = 0;
    (void)sl_test_sheet(&world, &c, &d, 1.0f, 16u, 1.0f, true);
    (void)sl_add_level_sheet(&world, &d, sl_vec3_make(2.0f, 1.0f, 0.0f), 0.5f,
                             9u, &cloth);
    (void)sl_world_vertex_pin_set(&world, cloth, 0u, true);
    sl_run(&world, steps / 2u);
    (void)sl_world_vertex_attach_set(&world, 0u, 150u, 100.0f);
    sl_run(&world, steps - steps / 2u);
    const uint64_t hash = sl_test_world_hash(&world);
    sl_world_destroy(&world);
    return hash;
}

static void test_deterministic_serial_and_parallel(void)
{
    const uint64_t serial = sl_scene_hash(60u, NULL);
    SL_EXPECT(serial == sl_scene_hash(60u, NULL));
    SL_EXPECT(serial != sl_scene_hash(58u, NULL));
    sl_test_scramble scramble = { 0x9E3779B9u, 0u };
    SL_EXPECT(sl_scene_hash(60u, &scramble) == serial);
    SL_EXPECT(scramble.calls > 60u);
}

static void test_cloths_do_not_affect_each_other(void)
{
    /* A cloth moves the same alone and after another in the pool. */
    sl_cloth_desc d = sl_test_cloth_desc();
    uint64_t hash[2] = { 0u, 0u };
    for (uint32_t k = 0; k < 2u; k++) {
        sl_world world = { 0 };
        sl_world_config c = sl_global_config(600u, 1200u);
        uint32_t cloth = 0;
        SL_EXPECT(sl_world_init(&world, &c));
        if (k == 1u) {
            SL_EXPECT(sl_add_level_sheet(&world, &d, sl_vec3_zero(), 0.7f, 11u,
                                         &cloth));
            sl_run(&world, 3u);
        }
        SL_EXPECT(
            sl_add_level_sheet(&world, &d, sl_vec3_zero(), 0.5f, 9u, &cloth));
        SL_EXPECT(sl_world_vertex_pin_set(&world, cloth, 0u, true));
        sl_run(&world, 30u);
        const sl_vec3 *x = sl_world_cloth_positions(&world, cloth);
        hash[k] = 1469598103934665603u;
        for (size_t b = 0; b < 100u * sizeof(*x); b++) {
            hash[k] =
                (hash[k] ^ ((const unsigned char *)x)[b]) * 1099511628211u;
        }
        sl_world_destroy(&world);
    }
    SL_EXPECT(hash[0] == hash[1]);
}

static void test_full_storage_rejects_without_mutation(void)
{
    /* No sheet needs this much, so shrink the storage to reach the limit. */
    sl_cloth_desc d = sl_test_cloth_desc();
    uint64_t hash[2] = { 0u, 0u };
    for (uint32_t k = 0; k < 2u; k++) {
        sl_world world = { 0 };
        sl_world_config c = sl_global_config(600u, 1200u);
        SL_EXPECT(sl_test_sheet(&world, &c, &d, 1.0f, 10u, 1.0f, true));
        sl_factor_pool *pool = &world.state->global->pool;
        uint32_t cloth = 9u;
        if (k == 1u) {
            const uint32_t panel = pool->panel_capacity;
            const uint32_t row = pool->row_capacity;
            pool->panel_capacity = pool->panel_used + 1000u;
            SL_EXPECT(!sl_add_level_sheet(&world, &d, sl_vec3_zero(), 1.0f, 16u,
                                          &cloth));
            pool->panel_capacity = panel;
            pool->row_capacity = pool->row_used + 100u;
            SL_EXPECT(!sl_add_level_sheet(&world, &d, sl_vec3_zero(), 1.0f, 16u,
                                          &cloth));
            pool->row_capacity = row;
            SL_EXPECT_INT_EQ(cloth, 9u);
            SL_EXPECT_INT_EQ(sl_world_stats_get(&world).cloth_count, 1u);
            SL_EXPECT_INT_EQ(sl_world_stats_get(&world).vertex_count, 121u);
        }
        SL_EXPECT(
            sl_add_level_sheet(&world, &d, sl_vec3_zero(), 1.0f, 16u, &cloth));
        sl_run(&world, 20u);
        hash[k] = sl_test_world_hash(&world);
        sl_world_destroy(&world);
    }
    SL_EXPECT(hash[0] == hash[1]);
}

static void test_bad_history_recovers(void)
{
    /* A history that points uphill is dropped, not kept: the sheet goes on
     * falling instead of freezing in the air. */
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(200u, 400u);
    sl_cloth_desc d = sl_test_cloth_desc();
    SL_EXPECT(sl_test_sheet(&world, &c, &d, 1.0f, 8u, 1.0f, false));
    sl_run(&world, 5u);
    sl_global *g = world.state->global;
    for (uint32_t i = 0; i < world.state->vertex_count; i++) {
        g->step[0][i] = (sl_lane4){ { 0.0f, 1.0f, 0.0f, 0.0f } };
        g->change[0][i] = (sl_lane4){ { 0.0f, 1.0f, 0.0f, 0.0f } };
    }
    g->cloths[0].pair_count = 1u;
    g->cloths[0].pair_curvature[0] = -1.0e-3;
    const float before = sl_world_cloth_velocities(&world, 0u)[40].y;
    sl_world_step(&world, SL_TEST_DT);
    SL_EXPECT_NEAR(sl_world_cloth_velocities(&world, 0u)[40].y,
                   before - 9.81f * SL_TEST_DT, 5e-3f);
    sl_world_destroy(&world);
}

static void test_odd_meshes_fit_and_stay_finite(void)
{
    /* One triangle; a long strip; no stiffness at all; a scrambled vertex
     * order, which the elimination order must not depend on for its size. */
    sl_cloth_desc d = sl_test_cloth_desc();
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(3u, 1u);
    const sl_vec3 corner[3] = { sl_vec3_make(0.0f, 0.0f, 0.0f),
                                sl_vec3_make(0.1f, 0.0f, 0.0f),
                                sl_vec3_make(0.0f, 0.0f, 0.1f) };
    const uint32_t index[3] = { 0u, 1u, 2u };
    d.positions = corner;
    d.vertex_count = 3u;
    d.indices = index;
    d.triangle_count = 1u;
    uint32_t cloth = 0;
    SL_EXPECT(sl_world_init(&world, &c));
    SL_EXPECT(sl_world_cloth_add(&world, &d, &cloth));
    SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 0u, true));
    sl_run(&world, 60u);
    SL_EXPECT(sl_all_finite(&world));
    /* All pinned: nothing to solve. */
    SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 1u, true));
    SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 2u, true));
    sl_run(&world, 2u);
    SL_EXPECT(sl_all_finite(&world));
    sl_world_destroy(&world);

    sl_test_grid g =
        sl_test_grid_make(sl_vec3_zero(), sl_vec3_make(4.0f, 0.0f, 0.0f),
                          sl_vec3_make(0.0f, 0.0f, 0.05f), 160u, 2u);
    uint32_t seed = 77u;
    for (uint32_t i = g.vertex_count; i > 1u; i--) {
        const uint32_t j = sl_test_rand(&seed) % i;
        const sl_vec3 p = g.positions[i - 1u];
        g.positions[i - 1u] = g.positions[j];
        g.positions[j] = p;
        for (uint32_t t = 0; t < 3u * g.triangle_count; t++) {
            if (g.indices[t] == i - 1u) {
                g.indices[t] = j;
            } else if (g.indices[t] == j) {
                g.indices[t] = i - 1u;
            }
        }
    }
    d.positions = g.positions;
    d.vertex_count = g.vertex_count;
    d.indices = g.indices;
    d.triangle_count = g.triangle_count;
    for (uint32_t k = 0; k < 2u; k++) {
        if (k == 1u) {
            d.membrane_mu = 0.0f;
            d.membrane_lambda = 0.0f;
            d.bending_stiffness = 0.0f;
        }
        c = sl_global_config(g.vertex_count, g.triangle_count);
        SL_EXPECT(sl_world_init(&world, &c));
        SL_EXPECT(sl_world_cloth_add(&world, &d, &cloth));
        SL_EXPECT(sl_world_vertex_pin_set(&world, 0u, 7u, true));
        sl_run(&world, 60u);
        SL_EXPECT(sl_all_finite(&world));
        sl_world_destroy(&world);
    }
    sl_test_grid_free(&g);
}

/* Adds a mesh to a world just large enough, steps it, and returns the
 * larger used fraction of the matrix storage; 1 when it was rejected. */
static double sl_storage_used(const sl_vec3 *positions, uint32_t vertices,
                              const uint32_t *indices, uint32_t triangles)
{
    sl_world world = { 0 };
    sl_world_config c = sl_global_config(vertices, triangles);
    sl_cloth_desc d = sl_test_cloth_desc();
    d.positions = positions;
    d.vertex_count = vertices;
    d.indices = indices;
    d.triangle_count = triangles;
    uint32_t cloth = 0;
    double used = 1.0;
    if (sl_world_init(&world, &c) && sl_world_cloth_add(&world, &d, &cloth)) {
        sl_run(&world, 5u);
        SL_EXPECT(sl_all_finite(&world));
        const sl_factor_pool *pool = &world.state->global->pool;
        used = fmax((double)pool->row_used / (double)pool->row_capacity,
                    (double)pool->panel_used / (double)pool->panel_capacity);
    }
    sl_world_destroy(&world);
    return used;
}

static void test_garment_shapes_fit_storage(void)
{
    /* The two shapes that filled the storage with simpler orderings: a
     * tube with dense rings, 95% when only the longest axis was cut, and a
     * sheet folded onto itself, 98% without the postorder. */
    enum { RING = 200, TALL = 40, FOLD = 64 };
    static sl_vec3 x[RING * (TALL + 1)];
    static uint32_t index[6 * RING * TALL];
    uint32_t n = 0;
    uint32_t t = 0;
    for (uint32_t j = 0; j <= TALL; j++) {
        for (uint32_t i = 0; i < RING; i++) {
            const float angle = 6.2831853f * (float)i / (float)RING;
            x[n++] = sl_vec3_make(0.2f * cosf(angle), (float)j / (float)TALL,
                                  0.2f * sinf(angle));
        }
    }
    for (uint32_t j = 0; j < TALL; j++) {
        for (uint32_t i = 0; i < RING; i++) {
            const uint32_t a = j * RING + i;
            const uint32_t b = j * RING + (i + 1u) % RING;
            const uint32_t quad[6] = { a, b, a + RING, b, b + RING, a + RING };
            memcpy(index + t, quad, sizeof(quad));
            t += 6u;
        }
    }
    SL_EXPECT(sl_storage_used(x, n, index, t / 3u) < 0.75);

    sl_test_grid g =
        sl_test_grid_make(sl_vec3_zero(), sl_vec3_make(2.0f, 0.0f, 0.0f),
                          sl_vec3_make(0.0f, 0.0f, 1.0f), 2u * FOLD, FOLD);
    for (uint32_t i = 0; i < g.vertex_count; i++) {
        if (g.positions[i].x > 1.0f) {
            g.positions[i].x = 2.0f - g.positions[i].x;
            g.positions[i].y = 0.01f;
        }
    }
    SL_EXPECT(sl_storage_used(g.positions, g.vertex_count, g.indices,
                              g.triangle_count) < 0.75);
    sl_test_grid_free(&g);
}

/* A square sheet with a corner at origin, over one collider. */
static bool sl_contact_scene(sl_world *w, const sl_world_config *c,
                             const sl_cloth_desc *desc, sl_vec3 origin,
                             sl_vec3 u, sl_vec3 v, uint32_t cells,
                             const sl_collider *collider)
{
    sl_cloth_desc d = *desc;
    sl_test_grid g = sl_test_grid_make(origin, u, v, cells, cells);
    d.positions = g.positions;
    d.vertex_count = g.vertex_count;
    d.indices = g.indices;
    d.triangle_count = g.triangle_count;
    uint32_t id = 0;
    const bool ok = sl_world_init(w, c) && sl_world_cloth_add(w, &d, &id) &&
                    sl_world_collider_add(w, collider, &id);
    sl_test_grid_free(&g);
    return ok;
}

static void test_static_friction_holds_and_sliding_follows_coulomb(void)
{
    /* A patch on a 20 degree slope, tan = 0.364. At mu = 0.8 it must not
     * move at all. At 0.1 it slides with a = g (sin - mu cos) = 2.433 m/s^2,
     * and backward Euler with step h covers a (t^2 + t h) / 2 = 1.222 m in
     * 1 s. */
    const float angle = 20.0f * SL_PI / 180.0f;
    const sl_vec3 n = sl_vec3_make(-sinf(angle), cosf(angle), 0.0f);
    const sl_vec3 down = sl_vec3_make(-cosf(angle), -sinf(angle), 0.0f);
    for (uint32_t k = 0; k < 2u; k++) {
        const float mu = (k == 0u) ? 0.8f : 0.1f;
        sl_world world = { 0 };
        const sl_world_config c = sl_global_config(200u, 400u);
        sl_cloth_desc d = sl_test_cloth_desc();
        d.friction = mu;
        const sl_collider slope = { SL_COLLIDER_PLANE, sl_vec3_zero(), n, 0.0f,
                                    mu };
        SL_EXPECT(sl_contact_scene(&world, &c, &d,
                                   sl_vec3_scale(n, d.thickness),
                                   sl_vec3_scale(down, -0.2f),
                                   sl_vec3_make(0.0f, 0.0f, 0.2f), 6u, &slope));
        const sl_vec3 start = sl_world_cloth_positions(&world, 0u)[0];
        sl_run(&world, 60u);
        const sl_vec3 end = sl_world_cloth_positions(&world, 0u)[0];
        const float moved = sl_vec3_dot(sl_vec3_sub(end, start), down);
        SL_EXPECT_NEAR(moved, (k == 0u) ? 0.0f : 1.222f,
                       (k == 0u) ? 1.0e-6f : 0.02f);
        sl_world_destroy(&world);
    }
}

/* RMS distance between the vertices of two worlds' cloths, m. */
static float sl_apart(const sl_world *a, const sl_world *b)
{
    const uint32_t n = sl_world_cloth_vertex_count(a, 0u);
    const sl_vec3 *x = sl_world_cloth_positions(a, 0u);
    const sl_vec3 *y = sl_world_cloth_positions(b, 0u);
    double sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        sum += (double)sl_vec3_length_sq(sl_vec3_sub(x[i], y[i]));
    }
    return (float)sqrt(sum / (double)n);
}

static void test_cloth_falls_around_a_collider(void)
{
    /* A sheet lands off center on a sphere and slides off its side. A
     * solver cut short by contact never enters the sphere and looks calm,
     * but floats down too slowly, so compare with a converged run. Over 6
     * jittered runs the defaults are 53 to 102 mm from it on average, the
     * block solver's 187 to 225, and 1 substep 235 to 268. Without the
     * sweeps around contacts, 4 substeps give 116 to 167. */
    sl_world worlds[3] = { 0 };
    sl_cloth_desc d = sl_test_cloth_desc();
    d.membrane_mu = 2.0e3f;
    d.membrane_lambda = 2.0e3f;
    d.damping = 20.0f;
    d.drag = 0.6f;
    d.friction = 0.3f;
    const sl_collider sphere = { SL_COLLIDER_SPHERE, sl_vec3_zero(),
                                 sl_vec3_zero(), 0.3f, 0.3f };
    for (uint32_t k = 0; k < 3u; k++) {
        sl_world_config c = sl_global_config(300u, 600u);
        if (k == 0u) {
            c.substep_count = 16u;
            c.iteration_count = 40u;
        } else if (k == 2u) {
            c.solver = SL_CLOTH_SOLVER_VBD;
        }
        SL_EXPECT(sl_contact_scene(
            &worlds[k], &c, &d, sl_vec3_make(-0.2f, 0.4f, -0.5f),
            sl_vec3_make(1.0f, 0.0f, 0.0f), sl_vec3_make(0.0f, 0.0f, 1.0f), 16u,
            &sphere));
    }
    double error[3] = { 0.0 };
    for (uint32_t step = 0; step < 48u; step++) {
        for (uint32_t k = 0; k < 3u; k++) {
            sl_world_step(&worlds[k], SL_TEST_DT);
            error[k] += (double)sl_apart(&worlds[k], &worlds[0]) / 48.0;
        }
    }
    SL_EXPECT(error[1] < 0.6 * error[2]);
    for (uint32_t k = 0; k < 3u; k++) {
        sl_world_destroy(&worlds[k]);
    }
}

static void test_stiff_drape_stays_out_and_calms_down(void)
{
    /* The block solver's sphere_drape_outside scene. There, tension presses
     * cloth into the shell and late in the drape single vertices shoot off
     * (docs/solver.md, "Late speed spikes on stiff drapes"). */
    sl_world world = { 0 };
    const sl_world_config c = sl_global_config(1000u, 2000u);
    sl_cloth_desc d = sl_test_cloth_desc();
    d.membrane_mu = 1.0e4f;
    d.membrane_lambda = 1.0e4f;
    d.damping = 20.0f;
    d.drag = 0.6f;
    const sl_collider sphere = { SL_COLLIDER_SPHERE, sl_vec3_zero(),
                                 sl_vec3_zero(), 0.3f, 0.5f };
    SL_EXPECT(sl_contact_scene(&world, &c, &d, sl_vec3_make(-0.6f, 0.5f, -0.6f),
                               sl_vec3_make(1.2f, 0.0f, 0.0f),
                               sl_vec3_make(0.0f, 0.0f, 1.2f), 24u, &sphere));
    const uint32_t n = sl_world_cloth_vertex_count(&world, 0u);
    const sl_vec3 *x = sl_world_cloth_positions(&world, 0u);
    const sl_vec3 *v = sl_world_cloth_velocities(&world, 0u);
    float depth = 0.0f;
    float fastest = 0.0f;
    for (uint32_t step = 0; step < 180u; step++) {
        sl_world_step(&world, SL_TEST_DT);
        for (uint32_t i = 0; i < n; i++) {
            depth = sl_max(depth, 0.3f + d.thickness - sl_vec3_length(x[i]));
            if (step >= 120u) {
                fastest = sl_max(fastest, sl_vec3_length(v[i]));
            }
        }
    }
    SL_EXPECT(depth < 1.0e-6f);
    SL_EXPECT(fastest < 2.0f);
    SL_EXPECT(sl_world_stats_get(&world).contact_count > 9u);
    sl_world_destroy(&world);
}

static const sl_test_case k_cases[] = {
    { "friction_holds_and_slides",
      test_static_friction_holds_and_sliding_follows_coulomb },
    { "falls_around_a_collider", test_cloth_falls_around_a_collider },
    { "stiff_drape_stays_out", test_stiff_drape_stays_out_and_calms_down },
    { "config_selects_the_solver", test_config_selects_the_solver },
    { "factor_solves_its_matrix", test_factor_solves_its_matrix },
    { "gradient_matches_energy", test_gradient_matches_the_shared_energy },
    { "free_fall", test_free_fall_matches_backward_euler },
    { "hanging_sheet_settles", test_hanging_sheet_settles },
    { "closer_to_converged",
      test_defaults_are_closer_to_converged_than_blocks },
    { "swing_never_gains_energy", test_swinging_sheet_never_gains_energy },
    { "pins_and_anchors", test_pins_and_anchors_move_and_release },
    { "attachments_carry_weight", test_attachments_carry_the_weight },
    { "deterministic", test_deterministic_serial_and_parallel },
    { "cloths_independent", test_cloths_do_not_affect_each_other },
    { "full_storage_rejects", test_full_storage_rejects_without_mutation },
    { "bad_history_recovers", test_bad_history_recovers },
    { "garment_shapes_fit", test_garment_shapes_fit_storage },
    { "odd_meshes", test_odd_meshes_fit_and_stay_finite },
};

int sl_global_suite(void)
{
    return sl_run_suite("global", k_cases,
                        (int)(sizeof(k_cases) / sizeof(k_cases[0])));
}
