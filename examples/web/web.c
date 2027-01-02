/* The browser demo's side of the WebAssembly boundary: one cloth to play
 * with, hanging or over a ball, and fixed scenes to time. silk-worker.js calls
 * these functions and reads the arrays they return straight from memory. Units
 * are meters, seconds and newtons; y is up and the camera looks along -z. */
#include <emscripten.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "silk/mesh.h"
#include "silk/step.h"
#include "silk/world.h"

#define WEB_DT (1.0f / 60.0f)
#define WEB_PIN_COUNT 9u
#define WEB_GRAB_RADIUS 0.05f
/* Total over the grabbed patch: a 0.3 kg cloth hangs about 1 cm below it. */
#define WEB_GRAB_STIFFNESS 300.0f
/* Hardest the pointer pulls, N: 5 to 8 times the cloth's weight. Without a
 * limit it reached 335 N, which stretched the cloth over the ball by up to 29%
 * and flung it back when let go; now that is 4%. */
#define WEB_GRAB_FORCE 15.0f
#define WEB_GRAB_COUNT_MAX 512u
/* Fastest a pin or the pointer drags the cloth, m/s. At 8 the pointer bunches
 * it up so tightly that the smooth surface drawn through its points crosses
 * itself, although the cloth does not. */
#define WEB_PIN_SPEED 2.0f
#define WEB_GRAB_SPEED 3.0f
#define WEB_BALL_RADIUS 0.22f
/* Where the page behind a falling one is drawn; see page-cloth.js. */
#define WEB_WALL_Z (-0.12f)
/* Per substep of a page that lands. With the usual 4 an upright sheet takes
 * over 3 s to fold up, and with 8 about 1.5 s. */
#define WEB_LANDING_ITERATIONS 8u
/* Fastest the ball moves, m/s. */
#define WEB_BALL_SPEED 1.5f
/* Steps per 1/60 s over the ball, each of one substep: as much work as one
 * step of four, but the ball moves a quarter as far into the cloth. */
#define WEB_BALL_STEPS 4u

typedef struct web_cloth {
    sl_world world;
    uint32_t columns; /* vertices per row */
    uint32_t vertex_count;
    float width;
    float height;
    float pins[3u * WEB_PIN_COUNT]; /* homes */
    bool held[WEB_PIN_COUNT];
    bool has_floor; /* collider 0 */
    bool has_ball;
    sl_vec3 ball;
    sl_vec3 ball_goal;
    bool grabbing;
    sl_vec3 grab_point;
    sl_vec3 grab_goal;
    uint32_t grab_count;
    uint32_t grab_vertices[WEB_GRAB_COUNT_MAX];
    sl_vec3 grab_offsets[WEB_GRAB_COUNT_MAX];
} web_cloth;

static web_cloth web;
static sl_world web_bench;

int web_create(uint32_t cells, uint32_t rows, float width, float height,
               float gather, float fold, int lands);
void web_floor_open(void);
int web_ball_create(uint32_t cells);
void web_ball_move(float x, float y, float z);
const sl_vec3 *web_ball(void);
float web_ball_radius(void);
void web_step(uint32_t steps, float wind);
float web_speed(void);
float web_top(void);
uint32_t web_vertex_count(void);
uint32_t web_columns(void);
const sl_vec3 *web_positions(void);
const float *web_pins(void);
uint32_t web_pin_count(void);
void web_pin_toggle(uint32_t pin);
void web_grab(float x, float y, float z);
void web_grab_move(float x, float y, float z);
void web_release(void);
int web_bench_begin(uint32_t cells, int use_global, int scene);
void web_bench_step(uint32_t steps);
uint32_t web_bench_hash(void);
void web_bench_end(void);

static sl_vec3 web_toward(sl_vec3 from, sl_vec3 to, float reach)
{
    const sl_vec3 d = sl_vec3_sub(to, from);
    const float length = sl_vec3_length(d);
    return (length <= reach) ? to : sl_vec3_mul_add(from, d, reach / length);
}

static uint32_t web_pin_vertex(uint32_t pin)
{
    return pin * (web.columns - 1u) / (WEB_PIN_COUNT - 1u);
}

static sl_vec3 web_pin_home(uint32_t pin)
{
    const float *p = web.pins + 3u * pin;
    return sl_vec3_make(p[0], p[1], p[2]);
}

static void web_destroy(void)
{
    sl_world_destroy(&web.world);
    memset(&web, 0, sizeof(web));
}

static sl_cloth_desc web_material(void)
{
    sl_cloth_desc d;
    memset(&d, 0, sizeof(d));
    d.density = 0.2f;
    d.membrane_mu = 2.0e3f;
    d.membrane_lambda = 2.0e3f;
    d.bending_stiffness = 1.0e-4f;
    d.damping = 20.0f;
    d.thickness = 0.005f;
    d.friction = 0.5f;
    d.drag = 0.6f;
    return d;
}

/* Starts world with a sheet of cells by rows, its corner at origin and its
 * edges along u and v, bowed by `bow` meters along z. With `self` it cannot
 * pass through itself. 0 substeps or iterations selects silk's own number.
 * False leaves nothing to destroy. */
static bool web_sheet(sl_world *world, sl_cloth_solver solver,
                      uint32_t substeps, uint32_t iterations, sl_vec3 origin,
                      sl_vec3 u, sl_vec3 v, uint32_t cells, uint32_t rows,
                      float bow, bool self)
{
    const uint32_t n = sl_mesh_grid_vertex_count(cells, rows);
    const uint32_t t = sl_mesh_grid_triangle_count(cells, rows);
    sl_vec3 *positions = malloc(n * sizeof(*positions));
    uint32_t *indices = malloc(3u * t * sizeof(*indices));
    sl_world_config c;
    memset(&c, 0, sizeof(c));
    c.solver = solver;
    c.substep_count = substeps;
    c.iteration_count = iterations;
    c.vertex_capacity = n;
    c.triangle_capacity = t;
    c.cloth_capacity = 1u;
    c.self_contact_capacity = self ? 8u * n : 0u;
    c.gravity = sl_vec3_make(0.0f, -9.81f, 0.0f);
    sl_cloth_desc d = web_material();
    d.positions = positions;
    d.vertex_count = n;
    d.indices = indices;
    d.triangle_count = t;
    uint32_t id = 0;
    bool ok =
        positions != NULL && indices != NULL &&
        sl_mesh_grid(origin, u, v, cells, rows, positions, n, indices, 3u * t);
    for (uint32_t i = 0; ok && i < n; i++) {
        const float down = (float)(i / (cells + 1u)) / (float)rows;
        positions[i].z += 4.0f * bow * down * (1.0f - down);
    }
    ok = ok && sl_world_init(world, &c) && sl_world_cloth_add(world, &d, &id);
    free(positions);
    free(indices);
    if (!ok) {
        sl_world_destroy(world);
    }
    return ok;
}

/* Hangs a cloth of width by height meters, centered on the origin, from pins
 * along its top edge. Pins sit `gather` times as far apart as on the flat
 * cloth and alternate by `fold` meters in depth, so that it hangs in folds;
 * 1 and 0 leave it flat. If `lands` is set, there is a floor at its foot and a
 * wall behind it, so that it ends up in a heap when let go. Returns 0 on
 * failure. */
EMSCRIPTEN_KEEPALIVE int web_create(uint32_t cells, uint32_t rows, float width,
                                    float height, float gather, float fold,
                                    int lands)
{
    web_destroy();
    if (cells < WEB_PIN_COUNT - 1u || cells > 256u || rows < 1u ||
        rows > 256u || !(width > 0.0f && width <= 10.0f) ||
        !(height > 0.0f && height <= 10.0f) ||
        !(gather > 0.0f && gather <= 1.0f) || !(fold >= 0.0f && fold <= 1.0f)) {
        return 0;
    }
    if (!web_sheet(&web.world, SL_CLOTH_SOLVER_GLOBAL, 0u,
                   lands != 0 ? WEB_LANDING_ITERATIONS : 0u,
                   sl_vec3_make(-0.5f * width, 0.5f * height, 0.0f),
                   sl_vec3_make(width, 0.0f, 0.0f),
                   sl_vec3_make(0.0f, -height, 0.0f), cells, rows, 0.0f,
                   true)) {
        web_destroy();
        return 0;
    }
    const sl_collider room[2] = {
        { SL_COLLIDER_PLANE, sl_vec3_make(0.0f, -0.5f * height - 0.01f, 0.0f),
          sl_vec3_make(0.0f, 1.0f, 0.0f), 0.0f, 0.5f },
        { SL_COLLIDER_PLANE, sl_vec3_make(0.0f, 0.0f, WEB_WALL_Z),
          sl_vec3_make(0.0f, 0.0f, 1.0f), 0.0f, 0.3f },
    };
    for (uint32_t k = 0; lands != 0 && k < 2u; k++) {
        uint32_t id = 0;
        if (!sl_world_collider_add(&web.world, &room[k], &id)) {
            web_destroy();
            return 0;
        }
    }
    web.has_floor = lands != 0;
    web.columns = cells + 1u;
    web.vertex_count = (cells + 1u) * (rows + 1u);
    web.width = width;
    web.height = height;
    const sl_vec3 *x = sl_world_cloth_positions(&web.world, 0u);
    for (uint32_t k = 0; k < WEB_PIN_COUNT; k++) {
        const sl_vec3 p = x[web_pin_vertex(k)];
        web.pins[3u * k] = gather * p.x;
        web.pins[3u * k + 1u] = p.y;
        web.pins[3u * k + 2u] = (k % 2u == 0u) ? fold : -fold;
        web.held[k] = true;
        (void)sl_world_vertex_pin_set(&web.world, 0u, web_pin_vertex(k), true);
    }
    return 1;
}

/* Takes the floor away from under a cloth that landed. */
EMSCRIPTEN_KEEPALIVE void web_floor_open(void)
{
    if (web.has_floor) {
        const sl_collider far_below = { SL_COLLIDER_PLANE,
                                        sl_vec3_make(0.0f, -100.0f, 0.0f),
                                        sl_vec3_make(0.0f, 1.0f, 0.0f), 0.0f,
                                        0.5f };
        (void)sl_world_collider_set(&web.world, 0u, &far_below);
    }
}

static sl_collider web_ball_shape(void)
{
    const sl_collider c = { SL_COLLIDER_SPHERE, web.ball, sl_vec3_zero(),
                            WEB_BALL_RADIUS, 0.5f };
    return c;
}

/* Holds a level 1 m sheet over a ball above a floor at y = 0. Returns 0 on
 * failure. */
EMSCRIPTEN_KEEPALIVE int web_ball_create(uint32_t cells)
{
    web_destroy();
    web.ball = sl_vec3_make(0.0f, 0.55f, 0.0f);
    web.ball_goal = web.ball;
    const sl_collider ball = web_ball_shape();
    const sl_collider ground = { SL_COLLIDER_PLANE, sl_vec3_zero(),
                                 sl_vec3_make(0.0f, 1.0f, 0.0f), 0.0f, 0.5f };
    uint32_t id = 0;
    if (cells < 1u || cells > 256u ||
        !web_sheet(&web.world, SL_CLOTH_SOLVER_GLOBAL, 1u, 0u,
                   sl_vec3_make(-0.5f, 0.95f, -0.5f),
                   sl_vec3_make(1.0f, 0.0f, 0.0f),
                   sl_vec3_make(0.0f, 0.0f, 1.0f), cells, cells, 0.0f, true) ||
        !sl_world_collider_add(&web.world, &ball, &id) ||
        !sl_world_collider_add(&web.world, &ground, &id)) {
        web_destroy();
        return 0;
    }
    web.has_ball = true;
    web.columns = cells + 1u;
    web.vertex_count = web.columns * web.columns;
    web.width = 1.0f;
    web.height = 1.0f;
    return 1;
}

/* Sets where the ball heads for. */
EMSCRIPTEN_KEEPALIVE void web_ball_move(float x, float y, float z)
{
    const sl_vec3 goal = sl_vec3_make(x, y, z);
    if (sl_vec3_is_finite(goal)) {
        web.ball_goal = goal;
    }
}

EMSCRIPTEN_KEEPALIVE const sl_vec3 *web_ball(void)
{
    return &web.ball;
}

EMSCRIPTEN_KEEPALIVE float web_ball_radius(void)
{
    return WEB_BALL_RADIUS;
}

static void web_move_anchors(float dt)
{
    const sl_vec3 *x = sl_world_cloth_positions(&web.world, 0u);
    for (uint32_t k = 0; k < WEB_PIN_COUNT; k++) {
        if (web.held[k]) {
            const uint32_t v = web_pin_vertex(k);
            (void)sl_world_vertex_target_set(
                &web.world, 0u, v,
                web_toward(x[v], web_pin_home(k), WEB_PIN_SPEED * dt));
        }
    }
    if (web.grabbing) {
        sl_vec3 held = sl_vec3_zero(); /* where the patch is */
        for (uint32_t k = 0; k < web.grab_count; k++) {
            held = sl_vec3_mul_add(
                held, sl_vec3_sub(x[web.grab_vertices[k]], web.grab_offsets[k]),
                1.0f / (float)web.grab_count);
        }
        web.grab_point =
            web_toward(web.grab_point, web.grab_goal, WEB_GRAB_SPEED * dt);
        web.grab_point = web_toward(held, web.grab_point,
                                    WEB_GRAB_FORCE / WEB_GRAB_STIFFNESS);
        for (uint32_t k = 0; k < web.grab_count; k++) {
            (void)sl_world_vertex_target_set(
                &web.world, 0u, web.grab_vertices[k],
                sl_vec3_add(web.grab_point, web.grab_offsets[k]));
        }
    }
}

/* Advances by steps of 1/60 s with a wind of `wind` m/s toward the viewer. */
EMSCRIPTEN_KEEPALIVE void web_step(uint32_t steps, float wind)
{
    if (web.vertex_count == 0u) {
        return;
    }
    (void)sl_world_wind_set(&web.world, sl_vec3_make(0.25f * wind, 0.0f, wind));
    const uint32_t split = web.has_ball ? WEB_BALL_STEPS : 1u;
    const float dt = WEB_DT / (float)split;
    for (uint32_t k = 0; k < steps * split; k++) {
        web_move_anchors(dt);
        if (web.has_ball) {
            web.ball = web_toward(web.ball, web.ball_goal, WEB_BALL_SPEED * dt);
            const sl_collider ball = web_ball_shape();
            (void)sl_world_collider_set(&web.world, 0u, &ball);
        }
        sl_world_step(&web.world, dt);
    }
}

/* Fastest vertex, m/s: below about 1e-3 the cloth is at rest. */
EMSCRIPTEN_KEEPALIVE float web_speed(void)
{
    const sl_vec3 *v = sl_world_cloth_velocities(&web.world, 0u);
    float fastest = 0.0f;
    for (uint32_t i = 0; i < web.vertex_count; i++) {
        fastest = sl_max(fastest, sl_vec3_length_sq(v[i]));
    }
    return sqrtf(fastest);
}

/* Highest vertex: tells when a dropped cloth has left the view. */
EMSCRIPTEN_KEEPALIVE float web_top(void)
{
    const sl_vec3 *x = sl_world_cloth_positions(&web.world, 0u);
    float top = -SL_POSITION_ABS_MAX;
    for (uint32_t i = 0; i < web.vertex_count; i++) {
        top = sl_max(top, x[i].y);
    }
    return top;
}

EMSCRIPTEN_KEEPALIVE uint32_t web_vertex_count(void)
{
    return web.vertex_count;
}

EMSCRIPTEN_KEEPALIVE uint32_t web_columns(void)
{
    return web.columns;
}

EMSCRIPTEN_KEEPALIVE const sl_vec3 *web_positions(void)
{
    return sl_world_cloth_positions(&web.world, 0u);
}

EMSCRIPTEN_KEEPALIVE const float *web_pins(void)
{
    return web.pins;
}

EMSCRIPTEN_KEEPALIVE uint32_t web_pin_count(void)
{
    return WEB_PIN_COUNT;
}

/* Lets a pinned point go, or catches it and pulls it back home. */
EMSCRIPTEN_KEEPALIVE void web_pin_toggle(uint32_t pin)
{
    if (web.vertex_count == 0u || pin >= WEB_PIN_COUNT) {
        return;
    }
    web.held[pin] = !web.held[pin];
    /* A vertex is either pinned or pulled by the grab, never both. */
    for (uint32_t k = 0; web.held[pin] && k < web.grab_count; k++) {
        if (web.grab_vertices[k] == web_pin_vertex(pin)) {
            web_release();
        }
    }
    (void)sl_world_vertex_pin_set(&web.world, 0u, web_pin_vertex(pin),
                                  web.held[pin]);
}

/* Grabs the patch of cloth around a point on it. */
EMSCRIPTEN_KEEPALIVE void web_grab(float x, float y, float z)
{
    if (web.vertex_count == 0u) {
        return;
    }
    web_release();
    const sl_vec3 point = sl_vec3_make(x, y, z);
    const sl_vec3 *at = sl_world_cloth_positions(&web.world, 0u);
    uint32_t closest = 0;
    float best = SL_POSITION_ABS_MAX;
    for (uint32_t i = 0; i < web.vertex_count; i++) {
        const float d = sl_vec3_length_sq(sl_vec3_sub(at[i], point));
        if (d < best) {
            best = d;
            closest = i;
        }
    }
    /* The patch is round on the flat cloth, so it never takes in a fold
     * that only passes nearby. */
    const uint32_t columns = web.columns;
    const float cell_u = web.width / (float)(columns - 1u);
    const float cell_v = web.height / (float)(web.vertex_count / columns - 1u);
    for (uint32_t i = 0; i < web.vertex_count; i++) {
        const float du =
            cell_u * ((float)(i % columns) - (float)(closest % columns));
        const float dv =
            cell_v * ((float)(i / columns) - (float)(closest / columns));
        if (du * du + dv * dv <= WEB_GRAB_RADIUS * WEB_GRAB_RADIUS &&
            web.grab_count < WEB_GRAB_COUNT_MAX &&
            !sl_world_vertex_is_pinned(&web.world, 0u, i)) {
            web.grab_vertices[web.grab_count] = i;
            web.grab_offsets[web.grab_count] = sl_vec3_sub(at[i], point);
            web.grab_count++;
        }
    }
    for (uint32_t k = 0; k < web.grab_count; k++) {
        (void)sl_world_vertex_attach_set(&web.world, 0u, web.grab_vertices[k],
                                         WEB_GRAB_STIFFNESS /
                                             (float)web.grab_count);
    }
    web.grab_point = point;
    web.grab_goal = point;
    web.grabbing = true;
}

EMSCRIPTEN_KEEPALIVE void web_grab_move(float x, float y, float z)
{
    const sl_vec3 goal = sl_vec3_make(x, y, z);
    if (sl_vec3_is_finite(goal)) {
        web.grab_goal = goal;
    }
}

EMSCRIPTEN_KEEPALIVE void web_release(void)
{
    for (uint32_t k = 0; k < web.grab_count; k++) {
        (void)sl_world_vertex_attach_set(&web.world, 0u, web.grab_vertices[k],
                                         0.0f);
    }
    web.grab_count = 0u;
    web.grabbing = false;
}

/* The scene to time: swing-32 and its larger versions from bench/main.c, a
 * level 1 m sheet swinging from two corners. Scene 1 is a loose one just
 * above a ball it drapes over, scene 2 an upright one that lands on its edge
 * and folds into a heap. use_global selects the global solver, otherwise
 * vertex block descent. Returns 0 on failure. */
EMSCRIPTEN_KEEPALIVE int web_bench_begin(uint32_t cells, int use_global,
                                         int scene)
{
    web_bench_end();
    if (cells < 1u || cells > 256u) {
        return 0;
    }
    const sl_collider sphere = { SL_COLLIDER_SPHERE,
                                 sl_vec3_make(0.0f, 1.19f, 0.5f),
                                 sl_vec3_zero(), 0.3f, 0.5f };
    const sl_collider floor = { SL_COLLIDER_PLANE, sl_vec3_zero(),
                                sl_vec3_make(0.0f, 1.0f, 0.0f), 0.0f, 0.5f };
    const bool heap = scene == 2;
    uint32_t id = 0;
    bool ok = web_sheet(
        &web_bench,
        (use_global != 0) ? SL_CLOTH_SOLVER_GLOBAL : SL_CLOTH_SOLVER_VBD, 0u,
        0u, sl_vec3_make(-0.5f, heap ? 1.05f : 1.5f, 0.0f),
        sl_vec3_make(1.0f, 0.0f, 0.0f),
        heap ? sl_vec3_make(0.0f, -1.0f, 0.0f) : sl_vec3_make(0.0f, 0.0f, 1.0f),
        cells, cells, heap ? 0.04f : 0.0f, heap);
    if (ok && scene != 0) {
        ok = sl_world_collider_add(&web_bench, heap ? &floor : &sphere, &id);
    } else if (ok) {
        ok = sl_world_vertex_pin_set(&web_bench, 0u, 0u, true) &&
             sl_world_vertex_pin_set(&web_bench, 0u, cells, true);
    }
    if (!ok) {
        web_bench_end();
    }
    return ok ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE void web_bench_step(uint32_t steps)
{
    for (uint32_t k = 0; web_bench.state != NULL && k < steps; k++) {
        sl_world_step(&web_bench, WEB_DT);
    }
}

/* FNV-1a over every position's bits: equal on two devices when they
 * computed exactly the same motion. */
EMSCRIPTEN_KEEPALIVE uint32_t web_bench_hash(void)
{
    uint32_t hash = 2166136261u;
    if (web_bench.state == NULL) {
        return hash;
    }
    const unsigned char *bytes =
        (const unsigned char *)sl_world_cloth_positions(&web_bench, 0u);
    const size_t size =
        sl_world_cloth_vertex_count(&web_bench, 0u) * sizeof(sl_vec3);
    for (size_t k = 0; k < size; k++) {
        hash = (hash ^ bytes[k]) * 16777619u;
    }
    return hash;
}

EMSCRIPTEN_KEEPALIVE void web_bench_end(void)
{
    sl_world_destroy(&web_bench);
}
