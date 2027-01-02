# Silk — Roadmap

This is a living document, updated as stages land. It records direction,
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
deterministic threading. A second, global cloth solver is available and is
meant to replace VBD (stages 1 and 4 below). Rigid bodies
have collision detection and a chosen solver, but no public API.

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
| Simulation | Fixed timestep; the variational implicit-Euler energy, minimized by block descent with substeps chosen from stiffness, or by the global solver; deterministic for a fixed call sequence on a given platform and build |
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

### Milestone 3 — Performance

- [x] Deterministic threading through a host-supplied `parallel_for`: colored sweeps and per-vertex substep work, bitwise identical for any thread count (2.0× on the 64×64 curtain with 8 threads, now limited by serial damping)
- [x] Precomputed bending rows: the quadratic bending energy has constant coefficients, so each vertex reads one row instead of its stencils, 1.4–1.5× faster without self contact on one thread ([docs/solver.md](docs/solver.md#precomputed-bending-rows))
- [x] Cheaper dense piles: self-contact detection runs in parallel chunks merged in a fixed order, bitwise identical to serial (the 30×30 pile from 1.2× to 3.9× on 8 threads, 56.8 to 14.7 ms per step). Fewer redetections had no safe headroom: the pile never settles, and held vertices are nearly all in real proximity ([docs/solver.md](docs/solver.md#parallel-detection))
- [x] SIMD for the membrane kernel: measured, not adopted. Batches of 4 and 8 in portable C ran 1.1–1.3× as fast as the scalar kernel on an M4 Pro, on a kernel that is only part of the step.
- [x] Faster CI: change-aware quick and full tiers, and optimized debug and sanitizer builds
- [x] Contact debug drawing in the sandbox: self-contact pairs by kind, vertices held at their bounds, and collider contacts, through a small read-only diagnostics query (`sl_world_self_contacts`, `sl_world_vertex_flags`)

## Next

Speed comes first: silk has to be good to use, and smooth in a browser on a
laptop or a phone. Kernel tuning alone cannot give that, so the global solver
comes before everything else.

| Stage | Work | Done when |
| --- | --- | --- |
| 1 | The global solver in silk, behind a config option, for cloth without contact (#137) | It matches the prototype's speed and accuracy in silk's own tests and benchmark |
| 2 | Browser check (#138) | Frame times on a real laptop and phone are known, and what cloth size stays smooth |
| 3 | Browser demos: a cloth to pull around, and a web page that turns to cloth | They run smoothly on both; they go on a website after stage 4 |
| 4 | Contact in the global solver (#139) | At least as good as VBD on every scene, the pile included; VBD is then removed |
| 5 | Identical results everywhere, with save and restore (#141) | One hash across GCC, Clang, MSVC and WebAssembly |
| 6 | Showcase demo: a hash check and replay links | Anyone can verify a run in their own browser |
| 7 | Rigid bodies, then validation against real fabric | Boxes land on cloth and are carried by it; published error against measured fabric |

### Stage 1 — Global solver

- [x] Prototype: L-BFGS on the same energy, preconditioned by a constant matrix factored ahead of time
- [x] In silk: `sl_world_config.solver`, pins, attachments, drag, wind and damping, no allocation per step, deterministic
- [x] Measured: 14 to 45 times faster than VBD from 32×32 to 128×128 cells, with about half its error or less ([docs/solver.md](docs/solver.md#the-global-solver))
- [ ] Threads: its solve is serial, so extra threads do not help it yet. One thread is enough for 96×96 on a phone (stage 2); look again after contact
- [ ] Undamped stiff cloth can gain energy at two substeps, though not in any run at the default of one

### Stage 2 — Browser check

- [x] A WebAssembly build of the core with a pinned Emscripten toolchain, whose tests run in CI
- [x] Step times on a laptop and a phone at several sizes: 96×96 takes 5 ms on an iPhone ([docs/solver.md](docs/solver.md#in-a-browser))

### Stage 3 — Browser demos

In [examples/web](examples/web/README.md). They go on a website once contact
works: a page that lands in a heap is a better first look than one that falls
out of view. If self contact turns out too slow for phones, they go up with
collider contact alone.

- [x] A small scene, still when nobody touches it, with a fallback for reduced motion
- [x] Fixed-step frame pacing, using the lessons from the archived 2D stack
- [x] Grabbing without contact
- [x] A sheet over a ball to drag
- [x] The page lands in a heap
- [ ] On a website

### Stage 4 — Contact

In this order, judged over many jittered runs:

- [x] Colliders: vertices kept on the surface, and friction inside the solve, without touching the matrix ([docs/solver.md](docs/solver.md#contact-with-colliders))
- [ ] Colliders at least as accurate as VBD on fine cloth too: at 48×48 three of four scenes are still behind
- [x] Late speed spikes on stiff drapes (#140): none in 24 runs
- [x] Self contact and cloth–cloth contact: 5 times faster than VBD on the benchmark's pile, without a crossing in 120 runs ([docs/solver.md](docs/solver.md#self-contact))
- [ ] Cloth that folds up as fast as it should: four iterations do not resolve buckling, and VBD is ahead here
- [ ] Bounded pinned vertices (#134) and recovery of cloth that already intersects itself (#135)
- [ ] Directional bounds: Divide and Truncate (Chen et al., SIGGRAPH 2026) limits only motion toward the other surface, where today's bounds limit every direction. Detection is most of the pile's cost, so this matters more there than the solver
- [ ] Moving colliders, with velocity in friction and no tunneling, and colliders that cloth cannot be pushed through
- [ ] Remove VBD, and with it the automatic substep rule

Parallel edge damping and a coarse correction for VBD were planned and are
dropped: the global solver makes both unnecessary if it replaces VBD, and
they come back if it does not.

### Stage 5 — Identical results everywhere

With `-ffp-contract=off`, all five benchmark scenes, self contact included,
already hashed identically with VBD on arm64 and x86-64 (Apple Clang, x86-64
under Rosetta) and on arm64 Linux (GCC 14, glibc and musl). It cost 14–17% on
the contact-free scenes. MSVC and WebAssembly are untested. This waits for
stage 4, since every solver change alters the hashes.

- [ ] Contraction off in every build, and the guarantee in `AGENTS.md` and `README.md` widened to match
- [ ] Own `expf`, `sinf` and `cosf`: C does not fix their results, so agreement between today's libraries is luck
- [ ] CI compares one committed hash per scene across compilers and architectures
- [ ] Snapshot and restore of a world into caller-owned memory, with a test that restoring and replaying is bitwise identical

### Stage 6 — Showcase demo

- [ ] The cloth scenes in a browser, showing the state hash next to the native one
- [ ] Links that replay a visitor's run exactly
- [ ] Recorded clips of the sandbox scenes for the README

### Stage 7 — Rigid bodies and validation

Contact comes first because colliders are penalty-only today: a rigid body
pressed hard enough would pass through cloth.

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
- [ ] Compare with captures of real cloth (Blanco-Mulero et al., 2024), after checking the data's license
- [ ] A Cusick drape test against measured fabric, with anisotropic warp and weft materials
- [ ] A write-up with every scene, script and hash needed to reproduce it

### Ongoing — Cloth quality

Cloth work that can land between stages:

- [ ] Dihedral-angle bending for curved rest shapes. It is not quadratic, so it cannot use the precomputed rows; keep both
- [ ] Triangle-mesh and SDF colliders
- [ ] Seams between cloths

## Later

- **Soft bodies:** tetrahedral meshes with hyperelastic volume energies, using the cloth contact.
- **Rods:** ropes, cables and hair, with contact against cloth and bodies.
- Gradients through the solver. Shu et al. (2026) differentiate VBD exactly without converging it, but leave friction open.
- Scene queries: raycasts, overlaps, and shape casts across all modules.
- Character controller built on the queries.
- Particles, granular media, and fluids. These share little with the
  block-descent core: fluids need a global pressure solve over a volume and
  usually a GPU, so they would be a separate solver on the shared world and
  colliders.
- A GPU backend (WebGPU, Vulkan, or Metal), behind no abstraction until a
  backend exists.

## Non-goals

- AAA scale: millions of elements, or GPU-first design.
- Breadth for its own sake: a module that cloth does not need waits.
- Third-party dependencies in the core.
- Rendering or platform APIs inside the core.
- Wall-clock time or non-deterministic stepping in simulation results.
- Speculative abstractions, dispatch layers, or GPU and rendering backends
  before a concrete requirement exists.
