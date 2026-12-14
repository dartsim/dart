# DART Plan Dashboard

This dashboard is the operating view for DART development and release planning. It points to
the owner documents that hold detailed packet boards and evidence.

Priority order is document order. Active implementation handoff remains in
`docs/dev_tasks/`; this dashboard only records the roadmap view.

### PLAN-624: DART 6 API Compatibility

- Owner doc: [Release management](../onboarding/release-management.md#release-target).
- Status: Active
- Horizon: Now
- Dimension: Public C++ and Python APIs, simulation behavior, packaging and
  Gazebo/gz-physics compatibility.
- Scope: Develop the next DART 6 minor on `main`. Send patch-compatible
  backports to `release-6.20`. The [earlier Python API proposal](../dev_tasks/dart7_python_first/README.md)
  records implementation history. Its release schedule and exceptions for
  breaking changes no longer apply.
- Next step: Compare the development tree with the released interfaces.
  Check Python imports, binding interoperability, viewer APIs, installed
  headers, package components, parser behavior and simulation defaults.
  Resolve incompatible changes before packaging.
- Gate: Verify source compatibility, numerical behavior, allocation counts,
  package consumers and both Gazebo lanes. Follow the
  [ABI window](../onboarding/release-management.md#abi-window).

### PLAN-625: Dependency Floor And Minimization

- Owner doc: [Dependency project home](../dev_tasks/dart7_dependencies/README.md)
- Status: Active
- Horizon: Now
- Dimension: Dependency footprint, platform floor, packaging, and Gazebo
  compatibility.
- Scope: Ubuntu 24.04 becomes `main`'s oldest supported platform, with
  toolchain, CMake, Python and library floors raised to match; dependencies
  that the gz-facing C++ API does not bind are removed or owned in-tree; and
  DART's own code may build as C++20 while the exported interface stays
  C++17, subject to the maintainer decisions recorded in the project home.
  FCL and the collision-backend lifecycle stay with PLAN-620.
- Next step: the remaining packets, with DEP-21 (DART's own targets as C++20)
  last. Every PR listed in the project home has merged, including both
  release-6.20 backports, and no maintainer decision is queued; see its
  [status](../dev_tasks/dart7_dependencies/README.md#status).
- Gate: Per-packet gates in the project home, two clean reviews, and the
  Gazebo lanes against each packet's base for any change to installed
  headers, exported targets or the package config.

### PLAN-623: Active Contact Performance Generalization

- Owner doc: [performance methodology](../onboarding/profiling.md#performance-methodology)
- Status: Proposed
- Horizon: Next
- Dimension: Performance, determinism, and Gazebo/gz-sim compatibility.
- Predecessor: [PLAN-621: DART 6.20.0 performance closeout](archive.md#plan-621-dart-6200-performance-closeout).
- Next step: Continue the [#3056](https://github.com/dartsim/dart/issues/3056)
  performance work with representative same-host workloads, small-scene
  overhead and time outside `World::step`. Backport applicable fixes to
  `release-6.20`.
- Gate: Same-host DART revision comparisons, detector-specific behavior guards,
  and Gazebo-path compatibility evidence under the performance methodology.

### PLAN-622: DART 6 Deformable Body Feature And Performance

- Owner doc: [deformable body performance](../dev_tasks/dart6_deformable_body_performance/README.md)
- Status: Active
- Horizon: Next
- Dimension: Research feature parity, CPU performance, and compatibility.
- Scope: Jain/Liu point-mass surface flesh only. Volumetric FEM remains
  outside the scope of this work. See the
  [deformable-body design](../design/dart6_deformable_body.md).
- Evidence: Adaptive active vertices, CoP/force variance, and the LCP
  initial-point reset proxy have representative gates. Reduced demos do not
  establish full paper parity.
- Next step: Continue the unmet parity goals on `main` behind the
  compatibility and performance gates. Remaining rows are motor-noise push recovery,
  noisy-floor biped, soft-contact walking, four-link flexible-foot comparison,
  and hand/arm scenes (finger flick, arm fold, pinch grasp). Push recovery remains partial:
  single-trajectory thresholds do not establish robust parity (see #3431).
  Also complete normalized performance acceptance, multicore scaling evidence
  or an approved negative disposition, pre-default detector coverage gates,
  and a complete paired benchmark artifact or approved disposition. New GUI
  examples are Python scenes in the demo catalog (`python/examples/demos`),
  with controllers and demo models written in Python over the engine, IO,
  and GUI bindings. No demo implementation remains in C++.
- Gate: Focused soft-body tests; per-row correctness and same-host CPU evidence;
  one-thread and host-capped multi-thread determinism/scaling; allocation and
  Gazebo gates before any collision, constraint, or backend-default change.
  Parity rows close only with evidence that meets the owner doc's
  [acceptance gates](../dev_tasks/dart6_deformable_body_performance/README.md#acceptance);
  only multicore scaling and the paired benchmark artifact accept an approved
  disposition.

### PLAN-620: Dependency Minimization And Collision Backends

- Owner doc: [DART 6 collision backends](../design/dart6_collision_backends.md)
- Status: Active
- Horizon: Next
- Dimension: Compatibility, dependency footprint, and downstream support.
- Next step: Preserve the current collision defaults. A proposed change
  needs a published shape and query capability matrix, explicit handling of
  unsupported shapes, representative behavior comparisons against FCL, the
  deformable-body coverage gate and maintainer approval. FCL remains a core
  dependency.
- Gate: `pixi run lint`; default configure/build; component/package smoke for
  touched dependencies; `pixi run -e gazebo test-gz` when collision,
  constraint, package, or default-solver behavior can affect gz-physics.
