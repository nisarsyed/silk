# Solver design notes

This records why silk's cloth solver looks the way it does: the research
choice, what was taken from the papers, and what was changed after measurement.
Code comments point here for the evidence behind a decision. Numbers come from
the scenes in `tests/test_solver.c` and `bench/main.c` (1/60 s steps, light
cotton: 0.2 kg/m², thickness 5 mm), with one Gauss–Seidel sweep per substep
unless stated.

## Choice of method

The rewrite started from a survey of current cloth solvers (October 2026):

| Method | Venue | Fit for silk |
| --- | --- | --- |
| XPBD | 2016 | Mature, robust, but does not converge to the true implicit solution and stalls at high resolution (MGPBD, SIGGRAPH 2025, documents the stall). |
| Projective dynamics | 2014 | Robust large steps; needs a prefactored sparse system and refactoring on topology change. |
| IPC / C-IPC / GIPC | 2020–2024 | Penetration-free guarantees, but offline cost. |
| B-spline cloth FEM | SIGGRAPH 2026 | Accuracy-focused with a global linear solve, not a real-time design. |
| **Vertex Block Descent (VBD)** | SIGGRAPH 2024 | Local, per-vertex Newton steps on the variational implicit-Euler energy; graph-colored Gauss–Seidel parallelises without changing results; the cloth solver in NVIDIA Newton. |
| Offset Geometric Contact (OGC) | SIGGRAPH 2025 | Penetration-free cloth self-contact designed for VBD; over 100× faster than prior guaranteed methods. |
| Augmented VBD | SIGGRAPH 2025 | Extends VBD with hard constraints and rigid bodies. |

VBD is the core, with OGC planned for self-contact. It matches the engine
constraints: purely local and allocation-free per step, deterministic in a fixed
color order, and parallel across a color without changing the result, which
keeps the SIMD, threading, GPU, and WASM paths open.

## Head-to-head comparison (October 2026)

No published study compares current cloth solvers directly. To check the
choice above, `bench/compare.c` (`sl_compare`, built with `SL_BUILD_BENCH`)
runs four solvers on silk's own scenes. Everything except the elastic solve is
shared: mesh, rest data, inertial prediction `y`, drag, pins, colliders,
velocity-level friction, edge damping, and the speed cap.

- **VBD:** silk itself.
- **XPBD:** Macklin et al. (2016, 2019). Edge distance constraints with
  stiffness `k = mu + lambda`, the spring constant whose energy matches StVK
  under uniform stretch on this grid. The same quadratic bending is posed as a
  3-row compliant constraint. Colliders are handled by projection.
- **SIPD-Jacobi:** Luo et al., SIGGRAPH Asia 2026 (arXiv 2609.09834),
  following Algorithm 1 of the paper's source: Jacobi successive substitution
  with pairwise tension tensors, the analytic split into positive and negative
  parts, and a global backtracking line search. The paper only covers
  tetrahedra (its cloth demo is a membrane without bending). silk extends it to
  triangles with `F⁺ = (FᵀF)⁻¹Fᵀ`, which gives, for StVK,
  `PF⁺ = mu·FFᵀ + ½·lambda·tr(C)·Π − (mu + lambda)·Π`, where Π is the
  projector onto the deformed plane. The resulting pair forces match silk's FEM
  gradient to float precision.
- **SIPD-GS:** the same update applied vertex by vertex in silk's color order,
  without line search (the paper's "Our-GS").

Each run uses a fixed substep count, bypassing silk's automatic rule. The four
scenes are free fall for 0.5 s, a curtain hung from two corners for 4 s, a
sheet swinging down from a hinged edge for 3 s, and a 1.2 m sheet dropped on a
sphere for 3 s. All use `mu = lambda = 2e3 N/m`, 0.2 kg/m², drag 0.6, edge
damping 20/s, and 1/60 s steps, single-threaded on an Apple M4 Pro.

In the tables below:

- **Gain** is the peak energy above the initial value, as a fraction of the
  energy the motion releases: 0.98 J for the swing, 0.56 J for the drape. Any
  positive value means the solver created energy.
- **Stretch** is mean edge strain / maximum edge strain off the pins, measured
  on the hanging curtain.

**24 × 24 cells (5 cm edges):**

| solver | substeps × sweeps | ms/step | stretch | swing gain | drape gain |
| --- | --- | ---: | --- | ---: | ---: |
| VBD | 8 × 1 | 0.68 | 0.58% / 16.1% | +131% | +592% |
| XPBD | 8 × 1 | 0.49 | 0.36% / 10.0% | +8% | +680% |
| VBD | 16 × 1 | 1.36 | 0.26% / 8.0% | 0 | 0 |
| XPBD | 16 × 1 | 1.03 | 0.12% / 3.7% | 0 | +91% |
| SIPD-GS | 16 × 1 | 2.09 | 0.31% / 9.3% | 0 | diverged |
| SIPD-Jacobi | 16 × 1 | 2.59 | 0.46% / 33% | diverged | diverged |
| VBD | 32 × 1 | 2.61 | 0.08% / 2.9% | 0 | 0 |
| XPBD | 32 × 1 | 2.24 | 0.04% / 1.2% | 0 | 0 |
| SIPD-GS | 32 × 1 | 4.05 | 0.08% / 2.8% | 0 | 0 |
| VBD | 8 × 4 | 2.05 | 0.27% / 8.3% | 0 | 0 |
| XPBD | 8 × 4 | 1.45 | 0.12% / 3.7% | 0 | +70% |
| SIPD-Jacobi | 16 × 4 | 8.14 | 0.13% / 4.3% | 0 | 0 |

**48 × 48 cells (2.5 cm edges), VBD and XPBD only:**

| solver | substeps × sweeps | ms/step | stretch | swing gain | drape gain |
| --- | --- | ---: | --- | ---: | ---: |
| VBD | 16 × 1 | 5.56 | 0.40% / 20.9% | +184% | +737% |
| XPBD | 16 × 1 | 4.31 | diverged | +890% | diverged |
| VBD | 32 × 1 | 10.52 | 0.30% / 15.7% | 0 | 0 |
| XPBD | 32 × 1 | 8.18 | diverged | +1124% | diverged |
| VBD | 64 × 1 | 21.20 | 0.04% / 2.7% | 0 | 0 |
| XPBD | 64 × 1 | 16.51 | 0.04% / 2.5% | 0 | 0 |
| VBD | 16 × 4 | 16.82 | 0.22% / 12.3% | 0 | 0 |
| XPBD | 16 × 4 | 11.93 | 0.13% / 7.4% | 0 | +17% |

"Diverged" means speeds of 25–100 m/s, the cap, or non-finite state.

### Findings

- **SIPD does not fit silk.** Below about 64 sweeps per frame both variants
  diverged; the Jacobi variant diverged even with the line search. SIPD treats
  the compressive part of the stress explicitly, which makes it only
  conditionally stable in `h`. The paper itself runs 20 iterations at 1 ms
  steps, about 340 sweeps per 1/60 s frame. On this single-threaded CPU it was
  also 1.5–1.9× slower per sweep than VBD. The paper's 1.6× speed-up over VBD
  is a GPU register and occupancy effect that this target does not have.
- **XPBD is cheaper per sweep and stretches less at equal sweeps.** Its sweeps
  cost about 25% less than VBD's, and stretch at the same substep count was
  roughly half. The materials differ slightly: an edge-spring network rather
  than StVK, calibrated only for uniform stretch.
- **VBD stays energy-stable at lower budgets wherever there is contact or fine
  resolution.**
  - In the 24-cell drape, XPBD gained energy at impact up to 16 × 1 and at
    8 × 4. Disabling friction did not change this; projected contacts stretch
    neighbouring edges faster than one sweep resolves.
  - At 48 cells, XPBD with one sweep per substep diverged even in plain free
    fall up to 32 substeps; it stayed still in zero gravity and was fine at
    24 cells. That is the same unconverged-`y` mechanism found for VBD above,
    with no stiffness rule to control it. With hard constraints (zero
    compliance) it diverged too.
  - The cheapest stable configurations favour VBD: 16 × 1 against 32 × 1 at
    24 cells (1.36 ms against 2.24 ms), and 32 × 1 against 64 × 1 at 48 cells
    (10.5 ms against 16.5 ms).
- **Decision: keep VBD.** Robust contact matters most for cloth. VBD is also
  the solver OGC self-contact is designed for, and it keeps a physically
  parameterised StVK material. XPBD's lower stretch per sweep is the reference
  point for the stretch-error work in the roadmap.

### Caveats

This is one material, one machine, and two resolutions. The XPBD and SIPD
implementations are this repository's: SIPD's cloth extension is new, and
XPBD's material calibration is approximate. Nothing here measures the GPU
setting SIPD targets. To reproduce:

```sh
./build/release/bin/sl_compare
./build/release/bin/sl_compare --no-sipd --cells 48
```

## What is implemented

- **Energy.** StVK membrane (Lamé `mu`, `lambda` in N/m) on each triangle's own
  rest metric, and the quadratic isometric bending model of Bergou et al.
  (2006). That paper's `3 / (A0 + A1)` scale converges to three times the plate
  energy on a rolled cylinder. silk uses `1 / (A0 + A1)`, so `bending_stiffness`
  is the plate modulus (`tests/test_energy.c`, cylinder within 3% at 40 cells
  and converging from below).
- **Vertex block.** Inertia plus the per-element gradient and Hessian, with the
  StVK geometric term `wᵀSw` clamped at zero so every block is positive
  definite. Analytic plane, sphere, and capsule colliders add a penalty
  `k/2 · depth²` inside the block.
- **Order.** Greedy coloring per cloth. Sweeps go color by color, in ascending
  vertex order within a color.
- **Drag.** Per-triangle quadratic drag against the wind, applied explicitly
  to the inertial target. Each corner's velocity change is capped so drag can
  never reverse the relative normal velocity.

## Departures from the paper, with evidence

### Initial guess: `y`, not the adaptive guess

VBD's adaptive guess keeps the part of the last measured acceleration that lies
along gravity. On a free-falling 20×20 sheet (4 substeps × 4 sweeps), it fed
elastic vibration back into the next guess. Acceleration spread grew from
7e-4 m/s² to 9 m/s² in 120 substeps, and the sheet tore apart in free fall.

Guesses that avoid extrapolation are stable but cannot move rigid modes,
because Gauss–Seidel cannot translate a stiff sheet. With `x + h·v`, a free
sheet reached 1–4% of free-fall speed after 0.5 s; starting from the previous
position, 0%.

The inertial target `y = x + h·v + h²·g` is exact in free flight and when
sliding rigidly, and `tests/test_solver.c` pins free fall to backward Euler.
Starting contacting vertices from `x + h·v` instead made resting contact
flicker: the ground scene settled with only half its vertices in contact and
5 mm/s jitter.

### Damping: edge stretch impulses, not implicit Rayleigh damping

Rayleigh damping inside the vertex block uses the vertex's own Hessian times
its own displacement, so it damps rigid translation. With `mu = 1e4 N/m` the
sheet could barely fall. A strain-rate form, zero for rigid motion, fixes that,
but it still stiffens every block, so one sweep converges less. On a sheet
swinging from one edge, energy gain grew with the damping coefficient: +0.5 J
undamped, +433 J at 0.005 s, and +1.6 MJ at 0.05 s.

silk instead applies equal and opposite impulses along every edge after the
substep, removing `1 − exp(−damping·h)` of the relative velocity along the
edge. That conserves momentum, leaves rigid spin intact (`tests/test_solver.c`),
and can only remove kinetic energy.

### Friction: velocity level, per vertex

Friction inside the block, as the smoothed lagged-Coulomb term from IPC and
VBD, could not hold a sheet on a 20° slope at μ = 0.8. Every neighbour starts at
`y`, already slipped, so stopping one vertex fights the stretched membrane
rather than that vertex's own load. A closed-form Coulomb projection in the
block failed for the same reason.

silk applies Coulomb friction to each contacting vertex's tangential velocity
after the substep, using the penalty force at its final penetration as the
normal load. The slope test holds at μ = 0.8 and slides 1.22 m in 1 s at μ = 0.1
(theory: 1.2 m).

Re-deriving positions from the corrected velocity stopped all creep but pumped
energy into a sphere drape (1.41 J → 2.08 J; still 1.81 J when limited to
stuck vertices). Positions are therefore left as solved. Held cloth creeps by
at most `h·|g|·sin(slope)` per second of contact, about 3.5 mm/s on 20° at
16 substeps.

### Automatic substeps for stability

One sweep that starts at `y` acts explicitly on the mid-frequency stretch
modes it cannot remove. Stability therefore follows a CFL-like ratio.
`sigma` is each vertex's rest elastic stiffness (the trace of its rest Hessian
block) over `3m`, which is `8·mu / (density·edge²)` on a regular grid with
`lambda = mu`. Sphere drapes from 24 to 64 cells:

| `mu` (N/m) | first energy gain at `h²·sigma` | stable at |
| --- | --- | --- |
| 2e3 | 43 (+45%) | 39 |
| 1e4 | 30 (+6%) | 23 |

Heavy edge damping, up to 1e5/s, did not move the threshold, and neither did
a per-vertex line search: the gain is not a local overshoot.
`SL_STIFFNESS_STEP_MAX = 20` keeps a margin below the stiffer case.
`sl_world_step` raises the configured minimum substep count to satisfy it,
up to `SL_SUBSTEP_COUNT_MAX`, and reports the count used and whether the cap
was hit.

At equal cost, small steps beat iterations for stretch error. On a 20×20
sheet hung from two corners for 4 s (`mu = 2e3 N/m`, automatic substeps
bypassed):

| substeps × sweeps | mean edge strain | max strain off the pins |
| --- | --- | --- |
| 1 × 16 | 2.19% | 40.0% |
| 4 × 4 | 0.67% | 16.6% |
| 16 × 1 | 0.14% | 4.4% |
| 22 × 1 (the automatic count) | 0.09% | 2.9% |
| 64 × 1 | 0.02% | 0.6% |

### No Chebyshev acceleration

At two sweeps per substep and `rho = 0.9`, Chebyshev's second weight
`2 / (2 − rho²) ≈ 1.68` diverged (velocities hit the speed cap). With the
small-steps default of one sweep, it never runs. It was removed rather than
shipped as a parameter that can explode.

## Self contact: Offset Geometric Contact

silk implements Offset Geometric Contact (OGC; Chen et al., SIGGRAPH 2025)
from the paper's text: `src/cloth/self_contact.c`, `src/cloth/contact.c`,
`src/core/geometry.c`, `src/core/bvh.c`.

### Taken from the paper

- **Contact sets.** Vertex–facet contacts come from the face set `F_OGC`
  (Eq. 12). Edge–edge contacts come from `E_OGC` on the edge-only wireframe
  (Eq. 17). Every contact passes the constructive vertex and edge block
  tests (Eqs. 8, 9, 15).
- **Contact geometry.** Each contact pushes along the separation from the
  closest point to that point. Its feature (vertex, edge, or face interior)
  is fixed at detection. Vertex–facet contacts push both sides. Each
  edge–edge contact pushes only its owning edge, which is how the paper
  treats a pair seen from both sides.
- **Activation.** The two-stage function is quadratic above `τ = r/2` and
  logarithmic below (Eq. 18). The paper prints the log-stage coefficient as
  `τ·k(τ−r)²`; C¹ and C² continuity at τ both require
  `k′ = τ·k(r−τ) = k·τ²`, which `tests/test_contact.c` pins.
- **Bounds.** Conservative displacement bounds use `γ_p = 0.45` (Eq. 21),
  and truncation replaces CCD. Contacts are re-detected once `γ_e = 1%` of
  the vertices are held by their bounds. The paper counts vertices, so
  silk counts distinct vertices, not truncation events.

### Departures, with evidence

- **Translation-relative bounds.** With the paper's absolute bounds, a
  falling sheet used up its bounds within a few substeps: non-adjacent
  primitives of one sheet sit half an edge apart. At one sweep per substep,
  each truncation erased the substep's motion, so the sheet reached
  0.4 m/s after 1 s of free fall instead of 9.8 m/s. The paper names this
  as its limitation (Fig. 22b) and suggests using displacement directions.
  silk bounds each vertex's deviation from its cloth's common translation
  `T_c`. Same-cloth distances do not change under a common translation, so
  every same-cloth pair still moves less than `2b < d`, which is the
  paper's condition. Across cloths, `T_c` is capped so absolute
  displacements stay within a cloth-level bound `B_c`. `B_c` comes from
  inter-cloth distances found inside the query, or from the bounding-box
  gap between cloths when that is larger. Free fall with self contact on
  now matches it off exactly (9.893 m/s both).
- **Detection once per step, not per substep.** The query widens by the
  step's relative motion, `dt·|v − mean(v)|`. The bounds keep the 16–40
  substeps intersection-free, and the 1% rule re-detects as needed:
  1–4 detections per step in the scenes below.
- **Edge pairs push both edges.** OGC stages each edge–edge contact once
  from each edge, and silk first pushed only the detecting edge. Each side
  passes its own feasibility test, though (a vertex-block test when its
  closest point is an endpoint), so one side can be rejected. The other
  edge then felt no reaction, and the forces were no longer the gradient of
  any energy. The sandbox curtain, gathered on kinematic rings, gained
  energy until vertices hit the 100 m/s speed cap and the sheet flew apart
  (472 ms/step, tens of thousands of pairs dropped for capacity). Every
  pair now pushes its whole stencil, and edge pairs carry weight 1/2, so a
  pair accepted from both edges acts exactly as before. The same curtain
  stays at rest after the gather (34 ms/step while still flat, see Known
  limits).
- **Velocity-level friction.** Friction uses the same velocity-level
  Coulomb step as the colliders (see Friction above). Each pair's
  tangential relative velocity is reduced by at most `μ·λ·h·W`, with `λ` the
  barrier force and `W` the stencil's effective inverse mass. That only
    removes kinetic energy and conserves momentum for every pair.
- **Broad phase.** A spatial hash first scanned 130 to 590 edges per
  bucket in a two-layer drape, because its cells must exceed the longest
  edge plus the query. It is replaced by two BVHs, over triangles and
  edges. Each is built once from the topology (deterministic median split)
  and refit at every detection. Edge pairs come from one self traversal, so
  each unordered pair is visited exactly once.
- **Query cap.** The query's motion term is capped at 0.05 triangle
  extents. Three-sheet pile cost by cap: 82 ms/step at 0.25, 61 at 0.1, 50
  at 0.05, 51 at 0. All runs stayed intersection-free.
- **A rounding floor on the bounds.** The bound argument holds in exact
  arithmetic only. A pair can come closer at every detection, by up to 0.9
  of its distance, whenever a pull beats the barrier, whose force stops
  growing below 10⁻⁴ of the contact radius. With cloth stretched to
  several times its length by a fast grab, a vertex came within 6×10⁻⁸ m
  of a triangle two cells away in a flat fold. Its bound held (2.8×10⁻⁸ m),
  but the cloth's 1.8 mm translation carried it across by rounding alone:
  each coordinate near 1 m rounds by about 10⁻⁷ m. A per-substep crossing
  check located the first crossing. Bounds now come from `d − floor`, so
  every pair stays at least the floor apart. The floor is 64 float ulps of
  the largest coordinate, 15 µm for a scene within 2 m of the origin.
  Pairs already within it get no bound and move only with their cloth's
  translation. A test folds a sheet 50 nm onto itself and checks that.
  The pile's trajectory changes with it (`pile-30` hash `a6a746…`), and
  with the floor at 0 the old hash returns exactly. Its detections per
  step varied from 4.9 to 6.7 across floors of 0–256 ulps with no trend,
  which is the pile being chaotic, not a speed change.
- **Flat sheets.** Vertex contacts never act within a flat sheet, at any
  radius (`tests/test_contact.c`). Edge–edge contacts live on the
  wireframe, so the radius must stay below the spacing of non-adjacent
  edges, about 0.7 of an edge on a regular grid.

### Results

A brute-force check of every edge against every non-incident triangle found
no crossings with self contact on, in any scene and at any checked step:
stacked sheets on a sphere, a sheet folded onto itself by a pinned edge,
and drapes. With it off, the same scenes had 225–2763 crossings.

Cost per 1/60 s step, single-threaded on an Apple M4 Pro, release build:

| Scene | without | with self contact | detections/step |
| --- | ---: | ---: | ---: |
| 32×32 sheet in free fall | 4.8 ms | 6.0 ms | 1.0 |
| 40×40 sheet draped on a sphere | 6.9 ms | 12.2 ms | 2.8 |
| two 32×32 sheets on a sphere | 12.2 ms | 27.7 ms | 3.8 |
| three 30×30 sheets piled on a sphere | 11.6 ms | 53.5 ms | 7 |

The pile cost rose from 48.6 ms when edge pairs began pushing both edges.

### Grabbing: attachments, not pins

The sandbox grabbed cloth by pinning a vertex and moving its target with
the mouse. Pinned vertices are kinematic and unbounded, so a fast drag
moved the held vertex and its triangles centimetres per substep while the
rest of the cloth was bounded to millimetres. In a scripted drag through a
draped 40×40 sheet, crossings appeared from 2 m/s on and none at 1 m/s
or below. Every first crossing involved the held vertex (40 of 40). Once
the cloth intersected itself, detection ran every substep, and the cloth
either froze in a crumple or reached the 100 m/s speed cap.

`sl_world_vertex_attach_set` holds a vertex with a spring to an anchor
instead. The vertex stays dynamic, keeps its bounds, and trails the anchor
when dragged faster than they allow:

- **Measured.** With springs of 100, 1,000 and 10⁴ N/m at 3 and 6 m/s,
  there were no crossings in any run, and the cloth settled after release
  (2–5 detections per step). Pins in the same drags left 59 and 126
  crossings.
- **Solved implicitly.** The spring k/2 |x − a|² joins the inertia term:
  weight m/h² + k about (m/h² · y + k·a)/(m/h² + k), up to a constant. The
  block solve then has no attachment term.
  - A branch there, or an inertia-weight array rewritten every substep,
    each cost the contact-free sweep 9–10% (curtain-64, 45 against
    41 ms). Adding the read-only stiffness costs nothing.
  - The guess stays y. Starting from the blended target left 16-iteration
    sweeps 5% off the equilibrium of a sheet held by four springs, against
    0.04%.
- **The sandbox** grabs with 500 N/m, about 5 Hz on its 0.25–0.5 kg cloths
  (the convention of Box2D's mouse joint). A grabbed curtain ring is held
  the same way and pinned again where it is dropped.

### Known limits

- Pinned vertices are kinematic and unbounded. A target that drags cloth
  through cloth is not prevented; hold cloth with an attachment
  (`sl_world_vertex_attach_set`) when it may move fast.
- Cloth that already intersects itself stays tangled: detection assumes an
  intersection-free state, and nothing untangles it.
- An exactly planar sheet compressed within its plane (a flat curtain
  gathered on rings, with nothing to push it out of plane) crumples inside
  the plane. Coplanar triangles then overlap at distance 0, the vertices
  there get zero bounds and freeze, and detection runs every substep. A
  1 cm out-of-plane pleat removes it: 8.8 ms/step with one detection per
  step instead of 34 ms with 27.
- Vertices held at their bounds wait for the next detection. In dense
  piles this shows as brief sticking.
- There is no smoothing of nearly parallel edge–edge contacts (IPC's
  mollifier).
- The force jumps where a point enters a block through an open boundary on
  a concave side, as the paper's own limitation notes.

## Threading

A world given a `parallel_for` callback (`sl_world_config`) runs its
independent work through it. silk never creates threads: the host supplies
the callback, and `examples/pool` is a small pool for the benchmark and
sandbox. Portable C17 has no thread API the core may use (POSIX is excluded,
and macOS has no `<threads.h>`), which is also how Box2D and Box3D handle
it. The contract: results are bitwise identical for any partition, order,
and thread count, including running everything on the calling thread.

### What runs in parallel

- **The sweep, one color at a time.** The mesh coloring separates vertices
  that share a triangle or bending stencil, so without self contact a block
  reads no vertex its color writes, and a color can be solved concurrently
  in place with exactly the serial result. Contact-free hashes did not
  change.
- **The self-contact sweep, buffered per color.** A contact pair can join
  two vertices of the same color, which the mesh coloring cannot prevent.
  In place, one block would read a partner while another thread writes it.
  Each color is solved into a buffer and committed afterwards, so
  same-color contact partners see start-of-color positions (a Jacobi step
  within the color) while mesh neighbours see the latest positions as
  before. This changed self-contact results once, by design. A test folds
  one sheet onto itself so same-color pairs exist; solving in place makes
  its scrambled run differ.

- **Drag, gathered per vertex.** Drag scatters each triangle's force to its
  corners. With threads, each vertex sums its incident triangles in
  ascending order instead, receiving the same additions in the same order,
  so results are identical. That evaluates each triangle three times (10%
  slower on one thread), so the serial path keeps the loop over triangles.
- **Per-vertex substep loops:** the inertial targets, initial guess,
  velocities, collider friction, and speed clamp.

- **Self-contact detection**, in chunks merged in a fixed order (below).

Still serial: edge damping (below), the bounds, contact friction, and the
BVH refit and merges around detection.

### Parallel detection

Profiling the three-sheet pile (`pile-30`, one thread, 57 ms per step)
before the change:

- **Detection was about 60% of the step,** 5.9 ms per detection at 5.9
  detections per step. The edge–edge traversal took 3.9 ms of that and the
  vertex–triangle queries 1.8 ms. Refit, merge and bounds took 0.1 ms.
- **The rest was the sweeps** (membrane, bending and contact blocks).
- **Detecting less often had no safe headroom.** The pile never settles:
  sheets slide off the sphere at 2–5 m/s for the whole run, and the
  vertices held at their bounds were nearly all in real proximity, since
  only 2 of the 47 at a redetection had bounds capped by the query radius.
  One idea was to translate cloths in contact as one group, which extends
  the per-cloth translation of the bounds. That made it worse: 2,004
  detections against 1,770, with no crossings either way. Raising the 1%
  trigger is known to show as sticking.

So each detection is now split into chunks that run in parallel:

- **Chunks.** The vertex pass uses ranges of 64 vertices. The edge pass
  uses parts of the edge tree's self traversal: node pairs expanded
  breadth-first until there are at least 256 of them. The traversals
  started from them yield every leaf pair once, which a test checks
  against the full traversal.
- **Records.** A chunk only reads. It writes every primitive it finds
  within the query radius, and any contact, as 16-byte records into its
  own region of a buffer sized at init (8 records per vertex of capacity).
- **Merge.** A serial merge applies the records chunk by chunk: the
  nearest distances, which set the bounds, then the contacts. The merge
  order is the same for every split, so threaded results are bitwise
  identical to serial ones. The pile's hash did not change at all.
- **Overflow.** Regions are equal, so dense chunks can overflow. A chunk
  counts everything it finds, though. After the first round, the records
  that fit are compacted, and each overflowed chunk runs again into an
  exact-size slot. In the pile this reruns about 18 chunks per detection.
  Only when the buffer is short does a chunk run inline during the merge.
  A test cuts the buffer to force both cases and checks the hash.

Alternatives measured and rejected:

- **Per-edge queries** instead of the self traversal, so that each edge
  owns its results. The edge pass took 6.1 ms against 3.9 ms on one
  thread, a regression for single-threaded hosts such as WebAssembly.
- **Fixed contact slots per vertex and edge** (the GPU layout). About
  0.8 KB per vertex for 16 slots each, nearly all empty.
- **Counting before filling.** It doubles the detection work.
- **Contiguous, leaf-ordered element records** for the traversal. No gain
  (3.8 ms against 3.4 ms), so memory layout is not the limit.
- **Smaller BVH leaves.** 4 elements per leaf took the edge pass from 3.9
  to 3.3 ms but changes the rigid broad phase too. Not taken.

Kept from the same profiling: before an element of one leaf scans another
leaf, its box is tested against that leaf's whole box, grown by a rounding
margin. That cut element visits from 722k to 301k per detection and the
edge pass by 13%, with identical results.

### Edge damping stays serial

Damping applies impulses edge by edge in ascending order, each seeing the
velocities earlier edges changed. Edge coloring (edges of one color share no
vertex) would let a color run in parallel, and it was tried: greedy coloring
at cloth add, at most 65 colors, 7 on a grid. It was reverted.

- **Effect:** in color order, damping got much weaker. Consecutive edges in
  ascending order share vertices, so one pass carries the damping along
  chains across the sheet and suppresses long waves; in color order a pass
  reaches only a few edges. Each impulse still removed energy, but far less
  overall.
- **Measured:** the stiff 1.2 m drape onto a sphere (`sphere_drape_outside`,
  μ = 10⁴ N/m) then gained kinetic energy from unconverged substeps faster
  than damping removed it. Its hanging skirt flapped at up to 24 m/s instead
  of settling under 1.5 m/s.
- **How it slipped through:** the test's energy bound still passed (the drop
  releases more potential energy than the skirt gained), and its final
  contact count failed only on x86-64, where the arithmetic differs from
  arm64's fused multiply-adds. The test now also bounds the skirt's speed
  over the last second.

Parallel coloring had looked like the biggest win (curtain 3.5× on 8
threads, against 2.5× without it), and it made the single-threaded path
faster too.

**Reopened (December 2026).** The evidence above is one run per variant, and
this scene is chaotic. Over 340 runs each with vertices jittered by up to
10 µm, the skirt passed 4 m/s in the last second in 45% of runs in serial
order and 43% in a rebuilt color order, a difference well within chance. So
this scene is no evidence against color order. The weaker damping of long
waves may still matter elsewhere; the decision needs an ensemble on more
scenes. The speed bound was removed from the test, because it failed on
correct code and did not separate the two orders (see
[below](#late-speed-spikes-on-stiff-drapes)).

### Granularity

The engine passes a grain hint: 32 vertices per range for block solves
(about 5 µs), and 2048 vertices for plain loops. On
the 64×64 curtain, a grain of 128 left most of 8 threads idle (1.85×); 16 to
64 performed alike.

Each step issues hundreds of short dispatches (colors × substeps), so the
pool's dispatch latency matters:

- Workers that slept on a condition variable between dispatches spent most
  of their time waking up.
- Workers now spin for about a quarter of a millisecond, longer than the
  serial work between dispatches (drag and damping took about 100 µs per
  substep on the 64×64 curtain before drag was parallel).
- The pool's first version also made the caller wait for every worker to
  check in after each dispatch. One descheduled thread then stalled every
  color, and runs varied from 1.07× to 2.19×. Claims now carry the dispatch
  generation, so the caller waits only for its own ranges.

### Results

Best of at least two runs, Apple M4 Pro (8 performance and 4 efficiency
cores), release build, ms per 1/60 s step, December 2026, with the
[precomputed bending rows](#precomputed-bending-rows):

| Scene | 1 thread | 4 threads | 8 threads |
| --- | ---: | ---: | ---: |
| 32×32 curtain | 3.4 | 2.1 (1.6×) | 2.3 (1.5×) |
| 64×64 curtain | 27.6 | 15.3 (1.8×) | 14.0 (2.0×) |
| 64×64 drape | 24.9 | 13.2 (1.9×) | 12.2 (2.0×) |
| 48×48 flag | 10.3 | 5.9 (1.7×) | 5.5 (1.9×) |
| three 30×30 sheets (self contact) | 53.8 | 19.3 (2.8×) | 14.3 (3.8×) |

The rows cut the time of the contact-free scenes by 14–21% on 4 and 8 threads,
against about 32% on one: they shorten the parallel sweeps, so serial damping
is now a larger share of the step and the speedup from threads is lower than
it was (2.5× on the 64×64 curtain with 8 threads before the rows).

Before detection was parallel, the pile ran at 49.2 ms (4 threads) and
49.9 ms (8), against 56.8 ms on one. The threaded hash matches the serial one
in every scene and at every thread count tried (2–12 before the rows, 4 and 8
since). Beyond the performance cores, speed falls:
before the rows, the 64×64 curtain ran at 1.85× on 10 threads and 1.7× on 12, because every
color waits for its slowest range and efficiency cores are slower. Use at
most the number of performance cores.

`tests/` checks the contract without threads: a `parallel_for` that cuts
ranges unevenly and runs them back to front must reproduce the serial hash,
both without self contact and with a self-folded sheet. CI also runs the
benchmark on four threads against the serial hashes, and ThreadSanitizer
found no races in the pool.

## Precomputed bending rows

The bending energy is quadratic with constant rest weights, so its gradient
at vertex i is linear in the positions: `k · Σ_j Q_ij (x_j − x_i)`, with
`Q_ij` the sum over stencils of `scale · weight_i · weight_j`. The rows sum
to zero, so only differences enter. silk builds one row per vertex when a
cloth is added, and the sweep reads that instead of the vertex's stencils.

- **Work.** On the 32×32 grid a vertex averages 9.5 neighbours, against 11.0
  stencils of four positions each.
- **Memory.** 8 bytes per entry, at most 6 entries per triangle: 48 bytes per
  triangle and 8 per vertex, 2.0 MB for the 64×64 grid against 1.6 MB.
- **Accuracy.** Against a double-precision reference on the 32×32 curtain,
  the mean force error is 2.9·10⁻¹⁰ N, against 1.1·10⁻¹⁰ N for the stencils
  and a mean bending force of 2.4·10⁻⁵ N.
- **Results** differ from the stencil loop only by rounding, so every hash
  changed once.
- **Limit.** It holds only for quadratic energies. Dihedral-angle bending
  would need the stencils again.

Milliseconds per 1/60 s step on one thread, Apple M4 Pro, best of 8 to 10
interleaved runs over the first 20 steps:

| Scene | Stencils | Rows | Speedup |
| --- | ---: | ---: | ---: |
| 32×32 curtain | 5.0 | 3.4 | 1.5× |
| 64×64 curtain | 40.0 | 27.6 | 1.4× |
| 64×64 drape | 35.3 | 23.9 | 1.5× |
| 48×48 flag | 15.2 | 10.3 | 1.5× |

In `sl_compare`, VBD at 64 substeps went from 5.4 to 3.8 ms per step. A VBD
sweep now costs slightly less than an XPBD one (4.0 ms).

The pile (`pile-30`) went from 44 to 54 ms, which is its trajectory and not
the rows: its cost follows the number of detections, and it is chaotic. Over
20 runs each with vertices moved by up to 10 µm, it averaged 6.64 detections
per step with stencils (5.9 to 7.2) and 6.60 with rows (6.0 to 7.5), with no
crossings in either. The unperturbed stencil run, at 4.80, was an outlier.

## Late speed spikes on stiff drapes

In the stiff 1.2 m drape of `sphere_drape_outside` (μ = 10⁴ N/m, 5 cm edges,
no self contact), single vertices of the hanging skirt often shoot off long
after the sheet has landed. Peak vertex speed over the last of three seconds,
with each vertex coordinate jittered by up to 10 µm and no fused
multiply-add:

| Variant | Substeps | Runs | Over 4 m/s | Worst |
| --- | ---: | ---: | ---: | ---: |
| stencil bending (before) | 48 | 340 | 42% | 69 m/s |
| precomputed rows | 48 | 341 | 45% | 70 m/s |
| precomputed rows, color-order damping | 48 | 340 | 43% | 70 m/s |
| precomputed rows | 64 | 96 | 23% | 83 m/s |
| precomputed rows | 80 | 96 | 6% | 42 m/s |
| precomputed rows | 96 | 96 | 0% | 3.1 m/s |
| precomputed rows | 128 | 96 | 2% | 9.0 m/s |

- 48 is the automatic count, so `SL_STIFFNESS_STEP_MAX` does not prevent the
  spikes. Twice as many substeps nearly do.
- **Energy.** In about 3% of runs at 48 substeps the total energy rises above
  its initial 1.4 J, and the cloth is pressed more than half its thickness
  into the contact shell. Stencils and rows do both alike: energy in 6 and 4
  of 150 runs (worst 6.3 J and 0.9 J), depth in 4 of 150 each. The test
  passes because its one run is not among them.
- The cause is not known (#140).
- **Sampling.** The scene is symmetric, so rounding alone picks how the skirt
  folds. Varying gravity keeps that symmetry and samples few fold patterns: it
  gave rates near 20%, and a false difference between builds. Jitter the
  vertices instead.

## The global solver

`SL_CLOTH_SOLVER_GLOBAL` is a second solver for the same equations, meant to
replace VBD. VBD moves one vertex at a time, so stiffness crosses
the sheet slowly, and the stability rule answers with 34 to 128 substeps.
That count sets the cost, and faster kernels cannot change it. The global
solver moves the whole sheet at once and takes one substep.

It minimizes the incremental potential of the step with L-BFGS, starting from
the inverse of a constant matrix (after Liu, Bouaziz and Kavan, "Quasi-Newton
Methods for Real-Time Simulation of Hyperelastic Materials", 2017):

    A = M / h² + (2μ + λ) Σ_t area_t · w_i · w_j + k_bend · Q

The matrix has one number per vertex pair and is factored when a pin, an
attachment or the time step changes (`factor.c`: nested dissection,
supernodes, LDLᵀ). Each iteration costs one solve with the factor and at
least one evaluation of the energy, and a line search accepts only moves that
lower it.

### Results

A level 1 m sheet swinging from two corners (μ = λ = 2·10³ N/m, damping 20,
drag 0.6), one thread, Apple M4 Pro. Error is the RMS distance over all steps
from a converged run (5 to 16 substeps of 40 iterations, over 0.8 to 1.5 s).
"Lost" is how much less kinetic energy the motion has than the converged one.

| Cells | Solver | ms per step | Speedup | Error | Mean strain | Lost |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 32×32 | VBD | 3.70 | | 186 mm | 0.13% | 36% |
| | global, 1 × 4 | 0.27 | 14× | 76 mm | 0.05% | 10% |
| | global, 2 × 6 | 0.74 | 5× | 26 mm | 0.03% | 4% |
| 64×64 | VBD | 29.3 | | 175 mm | 0.13% | 33% |
| | global, 1 × 4 | 1.16 | 25× | 78 mm | 0.04% | 13% |
| | global, 2 × 6 | 3.24 | 9× | 32 mm | 0.02% | 8% |
| 128×128 | VBD | 219 | | 142 mm | 0.11% | 26% |
| | global, 1 × 4 | 4.90 | 45× | 72 mm | 0.04% | 17% |
| | global, 2 × 6 | 13.8 | 16× | 19 mm | 0.03% | 2% |

In the benchmark (`--warmup 10 --steps 60`), the 32×32 curtain takes 0.22 ms (17×), the
64×64 curtain 0.85 ms (34×) and the 48×48 flag 0.61 ms (17×).

Both solvers converge to the same motion: on a 16×16 swing, 32 substeps of 64
VBD iterations and 32 of 60 global ones stay within 3 mm over 0.6 s, where
VBD's defaults are 153 mm off.

### In a browser

The same swing, compiled to WebAssembly with SIMD and run on one thread
(`examples/web`, 1 × 4). A 60 Hz frame is 16.7 ms.

| Cells | iPhone, Safari 27.2 | Apple M4 Pro |
| --- | ---: | ---: |
| 32×32 | 0.86 ms | |
| 48×48 | 1.29 ms | 0.7–0.9 ms |
| 64×64 | 2.25 ms | 1.4–1.5 ms |
| 96×96 | 5.00 ms | 3.1–3.3 ms |
| 128×128 | 8.00 ms | 5.7–6.0 ms |
| 64×64, VBD | 44 ms | 38–40 ms |

Final positions were bitwise identical on the iPhone and in WebKit and
Chromium on the Mac, for both solvers at every size. SIMD made it 1.9 times
faster than scalar WebAssembly, with the same bits. These are one run on the
phone and a few on the Mac. The phone must load the page over `https`; over
`http`, iOS 27 does not compile the code, and it ran 10 to 30 times slower.

### Start from the current position

VBD starts each substep from `y`, the free-fall position. The global solver
must not. Four iterations from `y` leave a different part of gravity unsolved
every step, so a sheet hanging still shimmered at 0.1 to 0.4 m/s, and
undamped stiff sheets gained energy. Starting from the current position, a
hanging sheet stops moving entirely, and at one substep no run gained energy:
90 jittered runs each at 3, 4 and 6 iterations, over three stiffnesses, with
and without drag and damping.

Two other starts were tried. Moving on at the current velocity cut the error
of 1 × 6 from about 65 to 45 mm but gained energy again. Extrapolating the
last acceleration, as VBD's adaptive guess does, blew up.

### Contact with colliders

Each trial step moves vertices that entered a collider's shell back to its
surface. A vertex the potential presses into the surface moves only along it,
and the gradient along the normal is its load. Friction costs μ · load · slip
inside the solve, handled as OWL-QN handles an L1 term (Andrew and Gao, 2007),
so static friction holds exactly. Two vertex block sweeps over the vertices
within 2 edges of a contact then let the cloth follow, before the line search
judges the step. Nothing enters the matrix. With a collider the default is 4
substeps of 4 iterations.

Mean RMS distance from a converged run (16 substeps of 40 iterations) over
0.8 s, median of 10 jittered runs on the coarse cloth and of 4 at 48×48. Times are one
run on one thread of an Apple M4 Pro. μ = λ = 2·10³ N/m, damping 20, drag 0.6.

| Scene | Cells | VBD error | Global error | VBD | Global |
| --- | --- | ---: | ---: | ---: | ---: |
| Sheet over a rail | 24×24 | 100 mm | 84 mm | 1.8 ms | 1.1 ms |
| | 48×48 | 96 mm | 119 mm | 14.6 ms | 4.5 ms |
| Sheet over a sphere | 24×24 | 91 mm | 76 mm | 1.3 ms | 0.9 ms |
| | 48×48 | 64 mm | 81 mm | 10.5 ms | 3.6 ms |
| Landing on a slope | 16×16 | 59 mm | 37 mm | 0.8 ms | 0.9 ms |
| | 48×48 | 62 mm | 128 mm | 21.4 ms | 9.5 ms |
| Falling off a sphere's side | 24×24 | 294 mm | 46 mm | 1.6 ms | 0.8 ms |
| | 48×48 | 272 mm | 120 mm | 12.6 ms | 3.3 ms |

On coarse cloth it is both more accurate and, but for the slope, faster. On
fine cloth it is 2 to 4 times faster and less accurate in three of the four:
contact corrections cross few cells per sweep. Three sweeps over 3 edges gave
95, 80, 75 and 86 mm at 48×48, for about a third more time in a browser.

There, a 48×48 sheet falling over a ball takes 7.3 ms per step and 10 ms at
worst (WebKit, same machine), against 17 and 18 ms for VBD.

On the stiff drape with [speed spikes](#late-speed-spikes-on-stiff-drapes),
over 24 jittered runs of 4 s, VBD passed 4 m/s in the last second in 9 runs
and sank up to 0.59 of the cloth's thickness into the sphere. The global
solver stayed under 1 m/s and outside the sphere in all 24.

What did not work:

- **Penalty springs, with their stiffness in the matrix.** The matrix has one
  number per vertex pair, so it resists sliding as much as sinking: a sheet
  slid 7 cm down a slope instead of 1.2 m. It also needs a factorization
  whenever contact changes.
- **No sweeps.** Moving one vertex to the surface stretches its triangles so
  much that the line search halves the step 4 to 8 times. The error at 24×24
  grew to 229, 81, 130 and 185 mm.
- **1 substep.** Contact changes within a step. Cloth then looks calm but
  floats down: a comparison with a converged run shows it, calmness does not.

### Self contact

All cloths are solved together (`global_self.c`). A search finds the
vertex–triangle and edge–edge pairs within twice the thickness plus a margin.
Each pair keeps its separating plane until the next search:

- **A limit.** The two sides may not approach by more than 0.9 of their
  distance along the plane. Pairs the search did not find are farther apart
  than it looked, so a bound on relative motion, kept in the same tree, covers
  them. Motion the cloth shares is free.
- **A spring and friction,** where the two touch. The spring is 8 times as
  stiff as a vertex's inertia, m / h². At a fixed 10⁴ N/m the line search cut
  most moves, and piles hung 0.13 m too high.

A move that breaks a limit is cut back along its own line, and a new search
follows. The stored pairs are only a cache: with room for 10, the rest are
held apart by the bound, and nothing crosses.

No run of 120 crossed itself: 20 jittered runs of 2 s on each of six scenes
(upright sheets that land in a heap, a sheet over a small ball, a swing, two
and three stacked sheets). None gained more than 0.23 J.

None of those pulls hard. A hanging sheet yanked about by hand crossed itself
in 39 runs of 400, and with room for 40 contacts in 81 of 200. Both causes are
fixed, and neither happened again in as many runs:

- **The plane was tilted.** Pulled hard, edges end up micrometers apart. The
  closest points are rounded to 10⁻⁷ m, so a normal taken from them is then
  off by several percent, and cloth that slides a few millimeters along such a
  plane is through. The normal now comes from the edges or the triangle, and
  the limit is the gap along it, which is safe for any normal.
- **Dropped pairs between neighbours were forgotten.** A patch that lost pairs
  for lack of room still counted as having found none.

Times are the median step over 1.5 s, in 2 runs, on one thread of an Apple M4
Pro. μ = λ = 2·10³ N/m. Height is the mean above the floor after 0.5 s and
1.5 s.

| Scene | VBD | Global | VBD height | Global height |
| --- | ---: | ---: | ---: | ---: |
| Upright sheet, 48×48 | 118 ms | 3.7 ms | 0.17, 0.09 m | 0.47, 0.39 m |
| Sheet over a small ball, 32×32 | 34 ms | 2.0 ms | 0.25, 0.23 m | 0.33, 0.21 m |
| Two stacked sheets, 32×32 | 66 ms | 5.5 ms | 0.68, 0.67 m | 0.83, 0.68 m |
| Three stacked sheets, 24×24 | 52 ms | 6.9 ms | 0.70, 0.68 m | 0.83, 0.70 m |

The benchmark's pile takes 11 ms against 54. In a browser on the same machine
an upright 48×48 sheet takes 7 ms and 17 at worst. On an iPhone (Safari 27.2)
it takes 7.4 ms and 10.3 at worst, and a 64×64 one 13 and 18.8, with the same
final positions, bit for bit.

**It folds up too slowly.** Four iterations do not resolve fast buckling. An
upright 64×40 sheet let go along a wall is at 0.35 m after 2 s, and at 0.14 m
with 8 iterations, which take twice as long. Use those where cloth has to
collapse. Going first to where each vertex would coast did not help.

**Cloth that stops must be in balance.** Cloth whose solver finds no
acceptable move stops in mid-air. It looks calm, and nothing crosses, so
neither check notices. This happened in six ways:

- The line search gave up because pinned vertices inflated what counts as
  rounding.
- A move that was cut short did not lead to a new search.
- Contact moved a vertex by a fixed amount however short the move: the vertex
  sweep where cloth rests on cloth and on a collider at once, or a snap back
  onto the surface. When a trial fails, the next one leaves out both.
- A pair at its limit is pushed a little further back than needed, which a
  short move cannot undo. A new search gives it room again.
- The history asked for a huge move, the limits cut it to nothing, and nothing
  passed for success, for ever.
- A vertex at rest in the corner of floor and wall was sent into the wall, or
  one on the floor against the way it was driven. It stayed, and the move was
  no help without it. Such vertices are now held, and the move is worked out
  again. This stopped 1 sheet in 150, with 5·10⁻⁶ J to gain.

`test_global_self.c` therefore checks that no sheet stops with more than
10⁻⁶ J to gain. At rest it is about 10⁻⁷.

### Keep the history, but not rounding

L-BFGS learns the stiffness from its last 8 moves, and they carry over from
one step to the next, which is what makes four iterations enough. On a stiff
sheet in free fall, though, every move after the first is rounding. Recording
those put the fall off by up to 2.6 mm in 1.3 m, differently in debug and
release builds. A move is now recorded only when its curvature is well above
what rounding the coordinates can cause.

### Cost

- **Memory.** A 128×128 world takes 32 MB against 8 MB. Storage is sized at
  init from the vertex capacity, for `32 + 10 log₂ n` values per vertex.
  Grids up to 300×300 use at most 43% of it and a 128×128 tube 61%. A mesh
  that needs more is rejected when it is added.
- **Setup.** Adding a cloth takes 1.4, 6.5 and 31 ms at 32, 64 and 128
  cells. Factoring takes 0.2, 1.3 and 10 ms, inside the next step after a pin
  or attachment changes, so grabbing a fine cloth costs one slow frame.
- **Threads.** The solve is serial, and threads do not speed it up yet.

### Limits

- **Folds up too slowly**; see [self contact](#self-contact).
- **Sliding cloth on cloth is a little sticky.** On a 20° slope a patch holds
  at a friction of 0.8, creeping 0.1 mm/s. At 0.1 it slides 0.23 m in 0.5 s
  where Coulomb's law gives 0.31, and at 0.3, which should slide, it stays:
  the two meshes catch on each other's edges.
- **Less accurate than VBD on fine cloth in contact**; see the table above.
- **Falls too slowly onto colliders.** A 48×48 sheet dropped on a ball was
  about 0.2 s late half way, though it settled within 2 mm of the converged
  mean height. Stiffer cloth lags more.
- **Much of the cloth in contact** costs the most, since the sweeps then cover
  most of it: see the slope above.
- **Peak stretch** next to a pinned corner is higher at one substep on fine
  cloth than the converged 5 to 7%: 13% at 128×128, though VBD reaches 28%.
- **Energy.** Undamped cloth at μ = 2·10⁴ N/m still gained up to 1.4 J at
  2 substeps of 6 iterations, in all 10 runs. Drag of 0.6 was enough to
  prevent it.

## Known limits

These are VBD's; the global solver's are [above](#limits).

- **Speed spikes** on stiff drapes; see
  [above](#late-speed-spikes-on-stiff-drapes).
- **Stretch error.** One sweep per substep leaves long-wavelength stretch
  error. The hanging sheet above stretches 2.9% off the pins at the automatic
  22 substeps, against 0.6% at 64. More substeps or iterations reduce it.
  A 0.5 m sheet held by four springs settled with the springs stretched 16%
  past the static equilibrium and its centre 7% lower, at the default one
  iteration per substep; 8 iterations brought the springs within 0.3% and
  16 within 0.04%. Accuracy claims against measured fabric need converged
  iterations, or the default's error reported beside them.
  Multigrid (MGPBD-style) or global coarse corrections are the known remedies.
- **Colliders.** Colliders are analytic only. Self and cloth-cloth
  contact are covered above.
- **Moving colliders.** A collider is static within a step, so friction
  ignores its velocity.
- **Bending rest shape.** Bending assumes a flat rest surface.
- **Precision.** Velocity comes from float position differences: about
  `ulp(|x|)/h` of noise per substep.
