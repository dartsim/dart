# Release Management

New features and fixes target `main`. Backport merged fixes to a `release-*`
branch using `dart-backport-pr`; release-specific packaging, CI, and branch
guidance may target that branch directly.

## Release Target

This table owns the planned release for this base branch. Each development or
release branch maintains exactly one row; update it when that branch advances to
its next release. Reusable skills and docs link here instead of copying values.

| Branch         | Phase         | Next release |
| -------------- | ------------- | ------------ |
| `main`         | Development   | `6.21.0`     |

Use `Development` on `main`. Release branches use `Stabilization` for their
initial `.0` target and `Maintenance` for later patch targets.

Before creating or updating a PR, resolve its target from the live PR base
(`main` by default for new work), fetch that branch, and read this file from
the fetched base rather than the topic checkout:

```bash
git fetch origin <target-branch>
git show origin/<target-branch>:docs/onboarding/release-management.md
gh api --paginate 'repos/dartsim/dart/milestones?state=open' --jq '.[] | .title'
```

Confirm the row names the target branch and that the exact milestone
`DART <next-release>` exists and is open before a GitHub mutation. If either
is missing, resolve the inconsistency with the maintainer. Use the full next
release in the row, including its patch number; neither the branch name nor
the newest milestone determines it.

A PR that explicitly rolls the branch forward updates the owner row and leading
changelog section together and uses the proposed target's open milestone.
Ordinary PRs continue to use the fetched base's target. CI validates the PR's
resulting row against its event milestone. Changing the base or assigning or
removing a milestone starts a fresh check with the new event payload. Title and
body edits also restart Linux and Windows CI under these event triggers.

The version sources serve different purposes:

- **Compatibility line:** Both branches develop DART 6. Use `main` for the
  next minor release and `release-6.20` for patches. Follow each branch's
  `AGENTS.md` and the [ABI window](#abi-window).
- **Source/package version:** `package.xml`, also exposed as Sphinx `release`;
  `pixi.toml` matches it during packaging. These may retain a previously
  published version while new changes accumulate.
- **Planned release:** this branch's row above. New changelog entries belong
  under its release section; on `main`, checkpoint assembly moves them there
  from `changelog.d/` fragments. Preserve earlier sections when advancing the
  target.
- **Published releases and milestone state:** live GitHub
  [releases](https://github.com/dartsim/dart/releases) and
  [milestones](https://github.com/dartsim/dart/milestones).

At a rollover, update this branch's row and start its changelog section. Leave
other branches' rows, reusable skills, pointer docs, and translated landing
text alone. Update package versions only as part of release packaging.
The target must be the leading release heading in `CHANGELOG.md` and
appear exactly once. No retained heading may be newer than the target.
Its `Unreleased` source versions must precede the target.
`package.xml` uses the literal numeric `<version>X.Y.Z</version>` format consumed
by CMake. The Pixi workspace may also use `.devN`, `.alphaN`, `.betaN`, or `.rcN`
suffixes; an equal numeric version with one of these suffixes precedes the final
release. Packaging may date that heading when `package.xml` and the
`pixi.toml` workspace version both match the target; the row continues to name
that candidate until the next rollover. Stage both version bumps and the heading
date together. A dated heading must link to
`https://github.com/dartsim/dart/milestone/<number>?closed=1`. When a GitHub PR
event is available, every target requires the exact milestone title and a
positive integer milestone number; an `Unreleased` target also requires it to
be open. A heading's canonical milestone link must match that number. Dated
packaging may prepare the closed link while the PR milestone remains open.
Local checks use no network; the live PR workflow
verifies milestone identity before publication and release closeout handles
closing it. Both metadata files must contain readable version strings.

## Compatibility Policy

PRs should:

- preserve the base branch's compatibility rules in `AGENTS.md` unless
  explicitly approved otherwise;
- document package and dependency changes clearly;
- run Gazebo/gz-physics gates when downstream behavior can be affected;
- keep changelog and version metadata changes separate from unrelated cleanup
  when possible.

## Release Closeout

A DART X.Y.Z release on a stabilization or maintenance branch is packaged by
one "Packaging X.Y.Z" PR on its `release-X.Y` branch, including the first
`X.Y.0` release after an early stabilization cut. It bumps `package.xml` and the
`pixi.toml` workspace version, dates the release's `CHANGELOG.md` heading, links
that heading to the closed milestone (`?closed=1`), and adds a short release
summary under it. Its
squash commit is the release candidate: once the gates below pass, tag it
`vX.Y.Z` (annotated, message `DART X.Y.Z`) and publish the GitHub release
`DART X.Y.Z`. Write its notes with each paragraph and list item on one line:
GitHub renders every newline in release notes as a line break, so text copied
from the hard-wrapped changelog breaks mid-sentence.

Pending entries on `main` live in `changelog.d/` fragments
([Changelog](changelog.md)). Before finalizing a release section on `main`,
before any release candidate or tag from `main`, and before cutting
`release-X.Y` from it, merge a PR that runs `pixi run changelog-assemble`, so
the release section is complete and the new branch starts without fragments.
Confirm that `changelog.d/` holds only `README.md` at the candidate or cut
commit. If a fragment landed after the assembly PR, assemble it before the
heading is dated: in the Packaging PR, assemble first, then date the heading.

Before tagging any DART X.Y.Z release, record passing compatibility evidence on
the exact candidate SHA for the forced optional-dependency-off gate and
`pixi run -e gazebo test-gz`, confirming that both `test-gz-physics` and
`test-gz-sim` ran. Evidence from a different SHA is not release evidence. When
activating a new `release-X.Y` branch, confirm its branch protection requires
uniquely named contexts for both gates.

Development and release branches enforce these gates through the required
`Asserts enabled (no -DNDEBUG)` context, owned only by CI Linux and
configuring/building with the optional GUI forcibly disabled, and the required
`ubuntu-latest` context, owned only by CI gz-physics and running both Gazebo
tasks. Keep each required context single-owner when editing workflows.

Before tagging, also record the release performance comparison on the exact
candidate SHA:
`gh workflow run perf.yml --ref main -f tier=release -f head=<candidate-sha>`.
It takes the version from the candidate's `package.xml`, compares the candidate
with the previous release tag on the rows both can run (`-f base=vX.Y.Z` selects
another baseline), and publishes `performance/releases/vX.Y.Z.json`, `.md` and
`index.md` on `gh-pages`. Only `main` candidates list merged changes since that
tag that moved a gated row, broke a row or carried a rationale line;
`release-X.Y` candidates carry the tag comparison only. Read it before
tagging; a FAIL does not block by itself but needs an explanation. After
publishing the GitHub release, check that the record names the tagged commit,
then attach both files as `dart-perf-vX.Y.Z.json` and `dart-perf-vX.Y.Z.md`
(commands in [CI/CD](ci-cd.md#performance-records-and-guards)); if the record names a
different candidate, dispatch again with `-f tag=vX.Y.Z` and no `head` first.
Hosted records take precedence over local records. Within the same producer,
the tagged commit's record replaces any stored candidate, including a newer
or diverged one.

A maintainer may cut `release-X.Y` before the first minor-release tag to
stabilize that release while `main` develops the next minor version. In that
case, package and tag the first `X.Y.0` release on the stabilization branch,
as for later patch releases.
Without a stabilization cut, package and tag the minor release on `main`,
then cut a maintenance branch from the tag when patch releases must diverge.
Protect each new release branch and verify that its required check contexts,
including both Read the Docs builds, are emitted by release-target PRs before
relying on the merge gate. The `Nightly` workflow remains scheduled on `main`;
its `nightly-failure` issues track `main`.

The DART 6.20 stabilization branch was cut at
`5179ee945ada735c49eab772476cd7981ce239ad`, before the Python tutorial migration,
so its first minor release retains the C++ tutorials. This records the cut;
the table above owns the next release target.

### ABI window

DART uses `MAJOR.MINOR` for `SOVERSION` (`cmake/DARTMacros.cmake`). Additive
private members and layout changes are permitted on a release line only
before its `X.Y.0` is first packaged; `X.Y.z` patches must preserve class
layouts. For example, 6.20.x patches preserve the 6.20.0 layouts. Downstream-subclassed vtables remain
frozen throughout that window. Prefer implementation-private or function-local
storage for new scratch state.

## Verifying Changes

Verify before merging: `pixi run test-all` for the complete default CMake graph.
The branch configuration pins `BUILD_TESTING=ON`, so `ALL` builds the default
targets and invokes `tests_and_run` and `pytest`. Use `pixi run test` or
`pixi run test-py` for focused failure attribution; both use the same sanitized
CTest/pytest runners as the aggregate. Run `pixi run lint` separately because
`test-all` does not format or check lint. For any
collision/constraint/parser/default-solver/public-header change, also run
`pixi run -e gazebo test-gz`. Run the **full** `pixi run check-lint`
(clang-format with gersemi, black/isort, and codespell) — the CI "Check Lint"
step runs the whole aggregate, so checking only the sub-check you touched
misses failures.

Platform gotchas the default Linux/gcc build does not catch:

- macOS arm64 and FreeBSD build with clang `-Werror`. They flag
  `-Wdeprecated-declarations` (wrap deliberate deprecated-API use, e.g. binding
  Assimp shims, in `DART_SUPPRESS_DEPRECATED_BEGIN/END`) and
  `-Wpotentially-evaluated-expression` (`typeid(*smart_ptr)` →
  `typeid(*raw_ptr)`) that gcc ignores.
- MSVC does not zero-initialize — an unset count/index (e.g. an Assimp
  `mNumMaterials` / `mMaterialIndex`) can surface as `std::bad_alloc` on Windows
  only.
- The FreeBSD VM applies `tools/freebsd/patches/*` with `patch -p0`; reformatting
  `CMakeLists.txt` (e.g. gersemi) shifts context and breaks those patches —
  regenerate them against the current source.

When a sibling lane has open PRs, do not edit files in their diff; if a new lint
gate would trip on their pre-existing issues, skip those files temporarily with a
labeled "remove once that lane merges" note.
