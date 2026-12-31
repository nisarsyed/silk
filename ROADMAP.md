# Silk — Roadmap

This is a living document, updated as milestones land. It records direction,
not dates or commitments. Engineering principles and contribution policy live
in [CONTRIBUTING.md](CONTRIBUTING.md). The solver's design evidence lives in
[docs/solver.md](docs/solver.md).

## Vision

Silk aims to be the cloth engine to reach for when results must be exact and
repeatable: cloth that does not pass through itself, bitwise identical on
every platform and thread count, and real time on one consumer CPU, in
portable C17 with no dependencies.

Other engines have part of this. NVIDIA Newton has VBD cloth with newer
contact handling, on the GPU, and makes no determinism claim for that solver.
Jolt is deterministic across platforms, but its soft bodies do not collide
with each other. Rapier, the closest, has cloth with optional self contact;
we found no claim that it is penetration-free, and have not confirmed that its
cross-platform determinism covers soft bodies. Box3D has no cloth. Silk does
not compete on throughput: a GPU wins that. (Checked December 2026.)

Cloth comes first. Rigid bodies exist to interact with it, as a second solver
(Soft Step) coupled to cloth by staggering, because no block-descent
formulation tested handled stacks, friction and chains together
([docs/rigid.md](docs/rigid.md#outcome-under-the-decision-rule)). Soft bodies
and rods come later, if at all.

The target is a single consumer machine, not AAA scale: thousands to tens of
thousands of elements in real time on a laptop-class CPU and in a browser.

**Status:** 0.1.0 is a 3D cloth engine: the VBD cloth solver (Milestone 1),
Offset Geometric Contact for self and cloth–cloth contact (Milestone 2), and
deterministic threading. Rigid bodies have collision detection and a chosen
solver, but no public API.

Silk was an unreleased 2D rigid-body engine through 0.4.0. In October 2026 it
was rewritten from scratch as a 3D engine on the same engineering baseline,
and numbering restarted at 0.1.0. The 2D history remains in git, and its
browser work is archived at the `archive/wasm-2d*` tags.

## How silk grows

- **Research before code.** Each new module starts with a survey of current
  methods and, where the choice is close, a head-to-head prototype on
  shared scenes, recorded in `docs/`. The cloth solver was chosen this way
  (VBD over XPBD and SIPD).
- **Many runs, not one.** Contact scenes are chaotic: rounding alone changes
  how they end. Compare methods over many slightly perturbed runs and report
  the spread. A conclusion drawn from one run has already had to be reopened
  ([docs/solver.md](docs/solver.md#edge-damping-stays-serial)).
- **One core, several modules.** Code moves into the core only when a second
  module uses it.
- **Coupling is the point.** A module is done when it interacts with cloth,
  not when it runs alone.
- **Negative results count.** Work with a stop condition is dropped when it
  meets it, and what was learned is recorded in `docs/`.
- **The baseline holds for every module:** determinism, no allocation per
  step, bounded work, SoA state, and no core dependencies.

## Baseline

| Concern | Direction |
| --- | --- |
| Language | C17, portable ISO C only (`C_EXTENSIONS OFF`) |
| Build | CMake ≥ 3.28 with `debug` / `release` / `sanitize` / `windows` / `sandbox` / `sandbox-release` presets |
| Toolchain | GCC and Clang on Linux CI; Clang on macOS CI; MSVC on Windows CI; warnings are errors in the core |
| Dependencies | None in the core; raylib 6.0 only for the sandbox |
| API | `sl_` prefix, snake_case; SoA state; one arena allocated at init |
| Simulation | Fixed timestep; block descent on the variational implicit-Euler energy; substeps chosen from stiffness; deterministic for a fixed call sequence on a given platform and build |
| Tests | Hand-rolled framework (`tests/silk_test.h`) integrated with CTest; deterministic seeded PRNGs only |
| License | MIT |

## Done

### Milestone 1 — VBD cloth core (0.1.0)

- [x] Solver survey; VBD chosen, with OGC planned for contact ([docs/solver.md](docs/solver.md))
- [x] Head-to-head check: VBD, XPBD, and SIPD (SIGGRAPH Asia 2026) on shared scenes (`sl_compare`). VBD kept; SIPD rejected as conditionally stable and slower on CPU; XPBD stretches less per sweep but needs more substeps to stay stable with contact or at fine resolution ([docs/solver.md](docs/solver.md#head-to-head-comparison-october-2026))
- [x] 3D math: `vec3`, `mat3`, guarded 3×3 solve
- [x] Mesh ingestion: validation without partial mutation, CSR adjacency, interior-edge bending stencils, unique edges, greedy coloring, lumped mass; grid generator
- [x] Energies: StVK membrane with a PSD-clamped vertex Hessian; quadratic bending calibrated to the plate modulus; finite-difference and closed-form tests
- [x] Solver: colored Gauss–Seidel vertex blocks; pinned targets interpolated over substeps; drag and wind; edge stretch damping; velocity-level Coulomb friction; automatic stability substeps
- [x] Colliders: plane, sphere, and capsule with penalty contact
- [x] Verification: free fall, energy stability (drape and swing), friction stick and slide, determinism, and capacity and validation tests
- [x] Tooling: deterministic benchmark, headless example, consumer and package checks, CI
- [x] raylib 3D sandbox: scenes, grabbing, orbit camera, scripted capture

### Milestone 2 — Self contact (0.1.0)

- [x] Broad phase: deterministic BVHs over triangles and edges, built from the topology and refit at each detection, with a self traversal for edge pairs. A spatial hash was tried first and rejected on measured cost.
- [x] Offset Geometric Contact (Chen et al., SIGGRAPH 2025): vertex–facet and edge–edge contacts in the paper's offset blocks, its two-stage barrier, and displacement bounds instead of CCD. Bounds are translation-relative per cloth so moving cloth is not braked ([docs/solver.md](docs/solver.md#self-contact-offset-geometric-contact)).
- [x] Conservative contact forces: every pair pushes its whole stencil
- [x] Cloth–cloth contact between separate cloths in one world
- [x] Velocity-level Coulomb friction for self contact
- [x] Sandbox: self contact in every scene, a pile of three sheets, one step per frame at most, and a self-contact toggle; benchmark pile scene

## Next

Milestone numbers are names, not an order. The order of work is:

| Order | Milestone | Done when |
| --- | --- | --- |
| 1 | 3 — Performance | Closing: one item left |
| 2 | 8 — Deterministic everywhere | GCC, Clang, MSVC and WebAssembly give one hash; restoring a snapshot and replaying is bitwise identical |
| 3 | 9 — Contact | No crossings with fast pins and moving colliders; at most half of today's 6.6 detections per step in the pile, averaged over perturbed runs |
| 4 | 5 — Demo | Anyone can check in a browser that its hash matches the native one |
| 5 | 10 — Convergence | The 64×64 curtain at 17 substeps or fewer (68 today) with no more stretch and no energy gain |
| 6 | 4 — Rigid bodies | Boxes land on cloth and are carried by it without passing through |
| 7 | 11 — Validation | Published error against measured fabric, with scripts that reproduce it |

Contact comes before rigid bodies because colliders are penalty-only today: a
rigid body pressed hard enough would pass through cloth.

### Milestone 3 — Performance

Make what exists fast, in a form the future core can reuse.

- [x] Deterministic threading through a host-supplied `parallel_for`: colored sweeps and per-vertex substep work, bitwise identical for any thread count (2.0× on the 64×64 curtain with 8 threads, now limited by serial damping)
- [x] Precomputed bending rows: the quadratic bending energy has constant coefficients, so each vertex reads one row instead of its stencils, 1.4–1.5× faster without self contact on one thread ([docs/solver.md](docs/solver.md#precomputed-bending-rows))
- [ ] Parallel edge damping: about a sixth of the serial step, and more of the threaded one. Color order was rejected after one unstable drape, but over 340 jittered runs each it was no less stable than the serial order ([docs/solver.md](docs/solver.md#edge-damping-stays-serial)). Decide it again on more scenes.
- [x] Cheaper dense piles: self-contact detection runs in parallel chunks merged in a fixed order, bitwise identical to serial (the 30×30 pile from 1.2× to 3.9× on 8 threads, 56.8 to 14.7 ms per step). Fewer redetections had no safe headroom: the pile never settles, and held vertices are nearly all in real proximity ([docs/solver.md](docs/solver.md#parallel-detection))
- [x] SIMD for the membrane kernel: measured, not adopted. Batches of 4 and 8 in portable C ran 1.1–1.3× as fast as the scalar kernel on an M4 Pro, on a kernel that is only part of the step.
- [x] Faster CI: change-aware quick and full tiers, and optimized debug and sanitizer builds
- [x] Contact debug drawing in the sandbox: self-contact pairs by kind, vertices held at their bounds, and collider contacts, through a small read-only diagnostics query (`sl_world_self_contacts`, `sl_world_vertex_flags`)

### Milestone 8 — Deterministic everywhere

Turn determinism per platform into determinism across platforms, and make it
useful for replay and rollback.

With `-ffp-contract=off`, all five benchmark scenes, self contact included,
already hash identically on arm64 and x86-64 (Apple Clang, x86-64 under
Rosetta) and on arm64 Linux (GCC 14, glibc and musl). It costs 14–17% on the
contact-free scenes. MSVC and WebAssembly are untested.

- [ ] Contraction off in every build, and the guarantee in `AGENTS.md` and `README.md` widened to match
- [ ] Own `expf`, `sinf` and `cosf`: C does not fix their results, so agreement between today's libraries is luck
- [ ] A WebAssembly build of the core with a pinned Emscripten toolchain
- [ ] CI compares one committed hash per scene across compilers and architectures
- [ ] Snapshot and restore of a world into caller-owned memory, with a test that restoring and replaying is bitwise identical

### Milestone 9 — Contact

- [ ] Directional bounds: Divide and Truncate (Chen et al., SIGGRAPH 2026) limits only motion toward the other surface, where today's bounds limit every direction. Combine it with silk's translation-relative bounds, and compare crossings, detections and time per step on the pile
- [ ] Bounded pinned vertices (#134)
- [ ] Moving colliders: velocity in friction, and no tunneling between steps
- [ ] Colliders that cloth cannot be pushed through
- [ ] Recovery of cloth that already intersects itself (#135)

### Milestone 5 — Demo

- [ ] Browser demo of the cloth scenes, desktop first, showing the state hash next to the native one
- [ ] Fixed-step frame pacing, using the lessons from the archived 2D stack; mobile CPUs are far slower
- [ ] Recorded clips of the sandbox scenes for the README

### Milestone 10 — Convergence

Doubling the resolution costs 8×, not 4×, because the stability rule doubles
the substeps too. Breaking that link is the largest speedup available, and
the least certain.

- [ ] Late speed spikes on stiff drapes: at the automatic 48 substeps over 40% of runs throw a vertex past 4 m/s and about 3% gain energy; 96 substeps nearly prevent the spikes ([docs/solver.md](docs/solver.md#late-speed-spikes-on-stiff-drapes)). Find the cause first: a coarse correction must not hide it
- [ ] Prototype a coarse correction for the colored sweeps in `sl_compare`: fixed topology, built when a cloth is added, no allocation per step. JGS2 (2025) and MGPBD (SIGGRAPH 2025) are the starting points; neither reports membrane and bending cloth on a CPU
- [ ] **Stop condition:** drop it if it cannot reach the target above, and record why

### Milestone 4 — Core and rigid bodies

Rigid bodies that cloth can rest on, wrap, and carry.

- [x] Research: rigid-body solvers surveyed, with claims checked against independent evidence ([docs/rigid.md](docs/rigid.md)). AVBD is not adopted on the evidence alone: its joints and coupling are strong, but its paper parameters are tuned to one set of units and its contact stability on a CPU is unproven against Soft Step.
- [x] Collision foundation shared by either solver: box–box and box–plane contacts (separating axis test, clipping, 4-point reduction), warm data persisting by feature id and distance, and a BVH broad phase over bodies ([docs/rigid.md](docs/rigid.md#collision-foundation))
- [x] Head-to-head at equal CPU time (`sl_rigid_compare`): under the pre-set rule, Soft Step. AVBD with inertia-scaled penalties wins stacks, density invariance and chains (4% stretch against 229% at a 1000:1 mass ratio), but slides only half as far as theory on a 35° slope at equal time. Newton's compliant ALM with projected friction slides right but fails stacks and chains, and no VBD variant passed all three ([docs/rigid.md](docs/rigid.md#head-to-head-results-november-2026)). A separate joint pass fixed free chains but broke where joints meet contacts. Rigid bodies become a second solver coupled to cloth by staggering.
- [x] Split the code into a core and modules (`src/core`, `src/cloth`, `src/rigid`), each an object library whose include paths enforce the boundary
- [ ] World composition: a world holding cloth and rigid bodies, designed with the Soft Step solver as its second module
- [ ] Rigid bodies: box, sphere, capsule, and convex-hull shapes; mass properties; contact with friction; stable stacking
- [ ] Joints: ball, hinge, prismatic, and fixed, with limits and motors, solved in Soft Step's loop
- [ ] Later: reduced-coordinate articulations (Featherstone) coupled inside the contact loop, for ragdolls and robots with heavy mass ratios
- [ ] Sleeping and islands, if measurement shows a need
- [ ] Two-way cloth–rigid coupling: cloth draped on and pushed by moving rigid bodies

### Milestone 11 — Validation

- [ ] Compare with captures of real cloth (Blanco-Mulero et al., 2024), after checking the data's license
- [ ] A Cusick drape test against measured fabric
- [ ] Anisotropic warp and weft materials, which real fabric needs
- [ ] A write-up with every scene, script and hash needed to reproduce it

### Ongoing — Cloth quality

Cloth work that can land between milestones:

- [ ] Revisit initial-guess and acceleration ideas (adaptive guess, Chebyshev, Anderson) under the automatic substep rule, keeping the energy-stability tests
- [ ] Dihedral-angle bending for curved rest shapes. It is not quadratic, so it cannot use the precomputed rows; keep both
- [ ] Triangle-mesh and SDF colliders
- [ ] Seams between cloths

## Later

- **Milestone 6, soft bodies:** tetrahedral meshes with hyperelastic volume energies, using the cloth contact.
- **Milestone 7, rods:** ropes, cables and hair, with contact against cloth and bodies.
- Gradients through the solver. Shu et al. (2026) differentiate VBD exactly without converging it, but leave friction open.
- Scene queries: raycasts, overlaps, and shape casts across all modules.
- Character controller built on the queries.
- Particles, granular media, and fluids. These share little with the
  block-descent core: fluids need a global pressure solve over a volume and
  usually a GPU, so they would be a separate solver on the shared world and
  colliders.
- A GPU backend for the color sweeps (WebGPU, Vulkan, or Metal), behind no
  abstraction until a backend exists.

## Non-goals

- AAA scale: millions of elements, or GPU-first design.
- Breadth for its own sake: a module that cloth does not need waits.
- Third-party dependencies in the core.
- Rendering or platform APIs inside the core.
- Wall-clock time or non-deterministic stepping in simulation results.
- Speculative abstractions, dispatch layers, or GPU and rendering backends
  before a concrete requirement exists.
