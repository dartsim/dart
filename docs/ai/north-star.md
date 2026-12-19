# Development Branch North Star

Develop the next DART 6 minor on `main` and maintain patch releases on
`release-6.20`. Preserve C++ and Python source compatibility for users,
including Gazebo/gz-physics and gz-sim. Verify simulation behavior alongside
performance and resolve incompatible changes before release.

Near-term AI-assisted work should prioritize:

- compatibility checks for existing users and backports of applicable fixes;
- one-dependency or one-vendored-tree cleanup PRs;
- compatibility evidence for package components and installed headers;
- development-branch CI and Gazebo gates;
- branch-local model/tool audits that keep durable project context and
  text-first, semantically inspected Filament verification discoverable as agents
  evolve;
- living roadmap state in `docs/plans/dashboard.md`;
- clean handoffs through `docs/dev_tasks/`;
- durable decisions promoted to `docs/design/`, `docs/onboarding/`,
  `docs/background/`, or `docs/readthedocs/` before task cleanup.

Prove the Gazebo-facing compatibility surface directly before treating a
removal as safe.

## Planning Surfaces

- `docs/plans/dashboard.md` owns current development-branch priority, status,
  horizon, next step, and gate.
- `docs/dev_tasks/` owns active multi-session task handoff.
- `docs/design/` owns durable technical and compatibility rationale.
- `docs/background/` owns reusable theory and reference foundations.
- `docs/onboarding/` owns landed maintainer and contributor workflow guidance.
- `docs/readthedocs/` owns published user guidance.
