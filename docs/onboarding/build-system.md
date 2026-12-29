# Build System Notes

DART uses CMake through Pixi tasks. Dependency cleanup must preserve
exported CMake package behavior unless a maintainer explicitly accepts a
compatibility break.

Shared compiler policy lives in `cmake/dart_defs.cmake`. MSVC setup runs before
dependency discovery; GCC/Clang warning and build-type settings run afterward
through `dart_configure_compiler_options()`. The shared MSVC C++ parsing options
feed directory builds, exported header requirements, and the isolated header
probe, with each caller retaining its existing compiler and language guards.
The shared parsing list excludes warning and code-generation settings. The
probe keeps its isolated flags, which the infrastructure checker independently
validates.

Important checks:

- `pixi run config`
- `pixi run build`
- `pixi run test`
- `pixi run -e gazebo test-gz` for Gazebo/gz-physics compatibility surfaces

When moving optional dependencies out of the default environment, verify both
dependency-present and dependency-absent configure paths where practical.

On `main`, one `find_package(DART CONFIG REQUIRED ...)` exports three
primary C++ libraries:

| Component | Target | Contents |
| --------- | ------ | -------- |
| `dart` | `dart` | Headless core and enabled collision backends |
| `io` | `dart-io` | SKEL, MJCF, URDF and optional SDF loading |
| `io-sdf` | `dart-io-sdf` | Forwarding component requiring SDF support in `dart-io` |
| `gui` | `dart-gui` | Filament GUI and ImGui integration |

The nanobind `dartpy` module includes all three libraries. See
[Python bindings](python-bindings.md) for the binder contracts and wheel checks.

Legacy library targets also remain buildable through
`cmake --build <build-directory> --target <legacy-target>`; they build the
corresponding canonical library.

Gazebo compatibility covers rebuilding released `gz-physics` and `gz-sim`
without source changes. Existing binary plugins must be rebuilt against the
new library layout.

## Dependency Sources

`DART_USE_SYSTEM_DEPENDENCIES=ON` seeds the defaults of `DART_USE_SYSTEM_FCL`,
`DART_USE_SYSTEM_GOOGLETEST`, `DART_USE_SYSTEM_GOOGLEBENCHMARK`,
`DART_USE_SYSTEM_TRACY`, and `DART_USE_SYSTEM_GLFW` to use installed packages.
The umbrella defaults to `OFF`; other dependency switches keep their existing
defaults. ODE and Bullet already default to system packages. Each option keeps
its cached value: set the umbrella on the first configure of a fresh
build tree, or explicitly set each per-dependency switch when reconfiguring.
An explicit per-dependency `-D` always wins over the umbrella. Packagers start
from [Packaging the development branch](building.md#packaging-the-development-branch).

For offline builds, set `FETCHCONTENT_FULLY_DISCONNECTED=ON` and either use
installed dependencies through their system switches or pre-seed source
trees with `FETCHCONTENT_SOURCE_DIR_<NAME>` (uppercase name). DART stops with
an actionable error if a fetch needs a missing source tree, including with
CMake older than 3.30; on 3.30 and newer it also enables CMP0170. The check
runs right after each `FetchContent_MakeAvailable`, so a registered
dependency provider (CMake 3.24+) can still fulfill a request without a source
tree; source-consuming dependencies such as the Filament SDK keep enforcing
their own SDK and license requirements. Existing
populated source directories in the build tree are accepted. The stable
FetchContent names are `googletest`, `benchmark`, `tracy`, `nanobind`,
`dart_imgui`, `dart_filament_sdk`, `glfw`, `ode`, `bullet`, `dart_libccd`, and
`dart_fcl`. With
`DART_USE_SYSTEM_FILAMENT=ON`, an installed SDK without Filament's `notices/`
tree takes its license notices from the Filament source tree that
`FETCHCONTENT_SOURCE_DIR_DART_FILAMENT_SDK` names. Without that tree,
configure uses DART's bundled copy of the pinned notices
([Offline builds](building.md#offline-builds)). The umbrella does not select
system nanobind, ImGui, or Filament; set those switches separately when
needed. Pixi configure tasks use the umbrella, except
`pixi run -e profile config-tracy`, which sets `DART_USE_SYSTEM_TRACY=OFF`:
conda-forge's Tracy 0.14.1 client is built without `TRACY_ENABLE`, so its
library is empty. A fetched Tracy is the 0.14.1 tag archive, downloaded
over HTTPS and checked against a pinned SHA-256 hash, with `TRACY_ENABLE=ON`
(Tracy 0.14 turned it off by default). System Tracy must be 0.14.1 or a later
0.14 release: that is the first release whose installed package reports its
version, and upstream's version file accepts no other minor series. It must
also be built with `TRACY_ENABLE=ON`, or configure stops and says so.

`DART_USE_SYSTEM_FCL=OFF`, the default unless `DART_USE_SYSTEM_DEPENDENCIES=ON`,
fetches the FCL 0.7.0 and libccd 2.1 release archives over HTTPS with pinned
SHA-256 hashes. The first configure builds them in their own CMake runs, with
DART's generator, compilers, flags, build type and install layout, which takes a
few minutes; the log is `fcl-source-build.log` in the build tree. libccd is a
shared, double-precision library, and FCL is built against it with the GJK fix
that the Linux wheels carry
(`docker/wheels/patches/fcl-0.7.0-gjk-zero-direction.patch`); applying the fix
needs the `patch` program, and it patches a pre-seeded
`FETCHCONTENT_SOURCE_DIR_DART_FCL` tree in place. FCL gets octree support from
the octomap that DART uses, so FCL-backed `VoxelGridShape` collisions work as
with distribution FCL packages; without octomap, DART builds without voxel grids
anyway.

Multi-configuration generators, such as Visual Studio and Xcode,
default to the installed FCL, because the fetched build has one configuration.
Configure stops before downloading when DART uses Eigen 5, which FCL 0.7.0's
C++11 build cannot compile. It also stops when a system ODE could load an
installed single-precision libccd beside the fetched one.

DART installs the fetched headers, libraries, CMake packages and pkg-config files
beside its own, so the `CMAKE_INSTALL_*DIR` variables must be relative. Their
pkg-config files locate the prefix relative to themselves, as `dart.pc` does.
The installed DART finder
looks for FCL and libccd in the directories where DART installed them before
the consumer's search paths, including when the package is relocated or found
through `DART_DIR`. FCL's CMake targets have no namespace, so a consumer that
finds another FCL before DART links that one instead. Pixi tasks and package
managers set `DART_USE_SYSTEM_DEPENDENCIES=ON` or `DART_USE_SYSTEM_FCL=ON` to
use the environment's FCL; Gazebo-facing builds must, so that DART and Gazebo
load the same FCL.

## Support Tiers

Ubuntu 24.04 LTS is the oldest supported platform. What a platform builds
depends on how much of the dependency set it supplies:

| Tier | Environment | What builds | Enforced by |
| ---- | ----------- | ----------- | ----------- |
| 1 | Stock Ubuntu 24.04: apt packages plus OSRF's sdformat | `dart` and `dart-io`, headless | The nightly `CI Stock Ubuntu 24.04 (apt)` lane |
| 2 | Ubuntu 24.04 plus DART's fallbacks (network at configure, Clang 20 from noble-updates) | Adds `dart-gui` and dartpy | The nightly `CI Ubuntu 24.04 with fallbacks` lane |
| 3 | Pixi, conda-forge and wheels | Everything | The Pixi lanes and the wheel builds |

The Tier 1 lane is `.github/workflows/ci_stock_noble.yml`, which `nightly.yml`
calls every night. A pull request that changes the file runs it too, and
`gh workflow run ci_stock_noble.yml --ref <branch>` runs it alone. In an
`ubuntu:24.04` container it installs the compiler, CMake, Ninja and every
dependency from the Ubuntu archive, then `libsdformat14-dev` from the OSRF apt
repository: the archive has no sdformat, and 14 (from 14.8) is the oldest major
DART accepts. It configures with `DART_USE_SYSTEM_DEPENDENCIES=ON`,
`DART_BUILD_GUI=OFF`, `DART_BUILD_DARTPY=OFF` and `DART_BUILD_UTILS_ASSETS=ON`.
`DART_REQUIRE_OPTIONAL_DEPENDENCIES=ON` fails the configure if SDF, ODE or
Bullet is missing, and `FETCHCONTENT_FULLY_DISCONNECTED=ON` fails it if
anything would be fetched, so the lane cannot go green on less than it claims.
It builds `all`, `tests` and the benchmarks, with the Release default of
warnings as errors, against the archive's GoogleTest 1.14 and Benchmark 1.8.3,
then runs CTest. The job caches the compiler output (ccache) between nights.
To reproduce it, run its steps by hand in
`docker run --rm -it -v "$PWD":/src -w /src ubuntu:24.04 bash`.

The lane excludes `test_Distance`, an expected external failure. Ubuntu's FCL
0.7.0 is built with assertions on, and libccd's GJK distance of two touching
ellipsoids aborts in `doSimplex2` ("A is not in region 1") in
`Distance.testBasicInterface` and `Distance.Options`; the file's other three
cases pass. DART fixes only the FCL it builds itself, in the Linux wheel image
and with `DART_USE_SYSTEM_FCL=OFF` (see the FCL note in
`docs/readthedocs/dart/developer_guide/build.rst`), so system FCL stays
unpatched. Remove the exclusion when the distribution's FCL
stops aborting.

The Tier 2 lane is `.github/workflows/ci_noble_fallbacks.yml`, which
`nightly.yml` also calls every night. A pull request that changes the file runs
it too, and `gh workflow run ci_noble_fallbacks.yml --ref <branch>` runs it
alone. Like the Tier 1 lane, it runs in an `ubuntu:24.04` container without
pixi, and it installs the Tier 1 packages and `libsdformat14-dev`. It adds these
packages:

| Packages | Why |
| -------- | --- |
| `clang-20` | Builds the private Filament SDK. It comes from noble-updates; the `noble` pocket stops at Clang 18. |
| `libgl-dev` | Required. It pulls in `libglx-dev`, which provides the `GL/glx.h` that Filament includes. |
| `libx11-dev`, `libxcursor-dev`, `libxext-dev`, `libxi-dev`, `libxinerama-dev`, `libxrandr-dev` | Build the fetched GLFW 3.4, which uses X11 only. |
| `libpng-dev`, `libjpeg-dev` | Decode textures and write PNG captures. |
| `python3-dev`, `python3-numpy`, `python3-pytest` | Build and test dartpy. |
| `mesa-vulkan-drivers`, `libvulkan1` | Provide Lavapipe, the software Vulkan driver. |
| `libgl1`, `libegl1`, `libgl1-mesa-dri`, `xvfb`, `xauth` | Run the native-window tests under Xvfb. |
| `fonts-dejavu-core` | Supplies the DejaVu Sans font that `test_GuiParity` loads by default. |

The CMake route to dartpy needs no pip packages: configure fetches nanobind
3.1.0, and apt supplies Python, NumPy and pytest. Apt names Lavapipe's ICD
`/usr/share/vulkan/icd.d/lvp_icd.json`, where conda names it
`lvp_icd.x86_64.json`, so the lane sets `VK_DRIVER_FILES` to the apt path. The
Tier 1 list already has `git`, which a dartpy test needs for `git rev-parse`.

Configure adds `DART_BUILD_GUI=ON`, `DART_BUILD_DARTPY=ON`,
`DART_ENABLE_GUI_SMOKE_TESTS=ON`, `DART_USE_SYSTEM_FILAMENT=OFF` and
`DART_USE_SYSTEM_GLFW=OFF` to the Tier 1 switches, and it drops
`FETCHCONTENT_FULLY_DISCONNECTED`. The lane sets the Filament and GLFW switches
explicitly, so it keeps testing the fallbacks if their defaults change.
Configure then downloads the Filament 1.77.3 sources (828 MB) and builds the SDK
with Clang 20 and libstdc++. It also fetches GLFW 3.4, Dear ImGui and nanobind.
A missing Clang 20 stops configure only after the download, and a missing
`libgl-dev` only after about 15 CPU-minutes of SDK build.

The lane builds `all`, `tests`, `dartpy` and `dartpy_gc_test`, then runs these
steps in order:

1. CTest without the `gui-device` tests and `test_Distance`.
2. The GUI CTest tests (`-L gui -LE filament-native`) on Lavapipe, with no
   display.
3. `python/tests/unit/gui` and `python/tests/integration`, also on Lavapipe.
4. The native-window tests and `offscreen_capture_smoke` under `xvfb-run`.
5. `scripts/test_gui_install.py`, which installs the GUI, relocates the
   installation and builds a C++17 consumer.
6. The `pytest` target, which runs the other dartpy tests.

Expect about 40 minutes cold on a 4-vCPU hosted runner. The compiler cache
(ccache, which also covers the Filament SDK) holds about 100 MB. To reproduce
the job, run its steps by hand in the same `docker run` command as for Tier 1. A
dartpy test runs `git rev-parse`, so mount a regular clone, not a linked
worktree, and run `git config --global --add safe.directory /src` first, as
`actions/checkout` does in CI.

## Test Tooling

With `BUILD_TESTING=ON` and the default `DART_USE_SYSTEM_GOOGLETEST=OFF` and
`DART_USE_SYSTEM_GOOGLEBENCHMARK=OFF`, DART fetches GoogleTest 1.17.0 and Google
Benchmark 1.10.0 over HTTPS with pinned SHA-256 hashes. GoogleTest uses its release
archive; Benchmark uses its tag archive because that release has no attached
source archive. Fetched test tooling is not installed. On CMake 3.24 and newer,
archives extract with current timestamps so changing an archive rebuilds its
objects; older CMake versions need a fresh build directory after an update.
The pins live in `tests/CMakeLists.txt` and `tests/benchmark/CMakeLists.txt`.
To update a pin, download the new archive with `curl -fLO` and compute its hash
with `sha256sum`.

`DART_USE_SYSTEM_GOOGLETEST=ON` and
`DART_USE_SYSTEM_GOOGLEBENCHMARK=ON` select installed packages instead, as the
default Pixi tasks do. The supported system floors remain Ubuntu 24.04's
GoogleTest 1.14 and Google Benchmark 1.8.3. For offline configures, pre-seed
`FETCHCONTENT_SOURCE_DIR_GOOGLETEST` and `FETCHCONTENT_SOURCE_DIR_BENCHMARK`
with local source trees, or use the system switches. The Linux CI
fetched-test-tooling job configures both switches `OFF`, builds the C++ tests
and benchmarks, runs CTest, and checks that installation excludes test tooling.

## Eigen Compatibility

DART supports Eigen >= 3.4.0 and < 6. Every Pixi environment pins Eigen 3.4.0
through the `eigen34` feature; the toolchain CI lane rewrites that pin to build
and test Eigen 5 with warnings as errors.
The installed CMake package records the major used to build DART and rejects
a consumer using a different major; pkg-config consumers must match majors
themselves. Eigen 3.4.90 development snapshots are treated as Eigen 3.
Eigen 3 and 5 are ABI-incompatible for DART's public Eigen types: select the
same major or rebuild DART and its consumers.

`DART_USE_SYSTEM_ODE=OFF` fetches ODE 0.16.6 from its GitHub release tag,
builds a shared, double-precision library with libccd and without the
libccd box-cylinder collider, and installs ODE's headers, library and CMake
package alongside DART. Installed `collision-ode` consumers must include that
prefix in `CMAKE_PREFIX_PATH`. ODE links the fetched libccd when FCL is fetched
too, so the process loads one libccd, and the system libccd otherwise. System
ODE must also use double precision; configuration rejects single-precision
packages.
For a nonstandard prefix on Linux, include its library directory in
`LD_LIBRARY_PATH` or configure an install RPATH.
The compatibility policy minimum needed by ODE under CMake 4 is scoped to the
dependency's configure, without changing DART's policy settings.

`cmake --build <build-directory> --target dart-uninstall` removes files listed
in DART's install manifest, including dependencies installed by that build.
With system dependencies, `uninstall` forwards to `dart-uninstall`. Fetched
ODE defines its own `uninstall` target, which retains ODE's upstream behavior;
it expects an ODE sub-build install manifest and does not uninstall DART.
Use `dart-uninstall` to remove the complete DART installation in that case.
Uninstall uses the prefix recorded by the last installation and honors `DESTDIR`.

## Package Version Compatibility

The installed `DARTConfigVersion.cmake` accepts plain version requests from
6.0 through the installed DART version, including requests for an earlier
major version. Requests below 6.0 are incompatible. `EXACT` requires the full
installed version. Version ranges follow CMake's `AnyNewerVersion` rules with
the same 6.0 floor; an excluded upper bound such as `6.10...<7` rejects DART 7
and newer. The version file retains CMake's pointer-size suitability check.
When a request for an earlier major resolves to DART, the package prints a
short status message unless `QUIET` is set.

`package.xml` normally supplies every C++ version value. The CMake cache
variable `DART_VERSION_OVERRIDE` defaults to empty and is **CI-only; never use
it for packaging**. A nonempty override must be `X.Y.Z` and at least the
`package.xml` version. It supplies `DART_VERSION`, its major/minor/patch
values, generated headers, package files and the `MAJOR.MINOR` SOVERSION.
Reset the override with `-DDART_VERSION_OVERRIDE=`.

The Gazebo compatibility tasks read the `main | Development` release target
from [release management](release-management.md), fail if it cannot be read,
and set the override when that target is newer than `package.xml`. This
exercises the upcoming DART version before release packaging updates the
metadata. Historical comparison sources without override support keep their
own version.

## Headless Core

`DART_BUILD_IO=OFF`, `DART_BUILD_GUI=OFF`, and `DART_BUILD_DARTPY=OFF` configure
the standalone headless `dart` library. The complete GUI directory is skipped,
including ImGui and graphics discovery. The legacy `DART_BUILD_GUI_OSG=OFF`
also selects this headless build (it caches `DART_BUILD_GUI=OFF`), while
`DART_BUILD_GUI_OSG=ON` fails because the development branch removed the OSG GUI; set
`DART_BUILD_GUI=ON` to re-enable the GUI in a reused build directory.

Optional Bullet and ODE implementations compile into core. Their legacy CMake
components and targets forward to `dart` for rebuilt consumers; the former
collision shared-library filenames are no longer installed. `DART_SKIP_BULLET`
and `DART_SKIP_ODE` disable the respective backends, including bundled downloads.
The FCL default and public detector classes remain unchanged.
By default a missing optional dependency (Bullet, ODE) only warns and drops its
backend. Gazebo-facing packagers, whose gz-physics needs both, should pass
`-DDART_REQUIRE_OPTIONAL_DEPENDENCIES=ON` so configure fails instead; the error
names the dependency and the component, and an explicit `DART_SKIP_<NAME>=ON`
still disables one on purpose. The Gazebo pixi task (`config-dart-gz`) and
the compat lanes set it.

With system Bullet 3.17 or newer, `DART_BULLET_FLOAT64` (default `ON`) links
the `-float64` libraries installed beside the single-precision ones, because
single-precision Bullet's absolute GJK tolerances lose contacts of
centimeter-scale shapes ([gz-physics#1117](https://github.com/gazebosim/gz-physics/issues/1117)).
DART rejects mixed library variants and conflicting scalar precision in linked
project-built Bullet components. Filename variants and scalar ABI are recorded
separately: unsuffixed libraries can use either precision. Imported libraries
must pass exactly one of the single/double C++ link probes, covering both
Collision and LinearMath; project-built components use their compile definitions.
Installed CMake components verify the recorded scalar ABI and filename variant.
C-only consumers use an isolated CXX probe without enabling CXX in the parent;
unsupported toolchain or target contexts remain unverified. Cross-directory
link scopes also remain unverified because their target names can bind to
directory-local imports or aliases; the finder rejects them before probe export
and fallback metadata serialization. Unsupported potentially active target
generator expressions, ambiguous or failed probes, and unknown linked-header
versions fail dependency validation rather than claiming compatibility. Inactive
install/platform branches and absent optional targets contribute nothing.
The installed version floor comes from the linked target's headers: 3.17 when
DART uses its newer heightfield constructor, otherwise 3.05.

Empty single-config builds keep their empty configuration when selecting
`dart.pc` libraries and use CMake's `NOCONFIG` imported-file mappings.

`dart.pc` requires `bullet-float64` when pkg-config finds that module and otherwise
publishes the selected libraries and include directories in its public flags.
Paths are escaped, and compile/link sysroots are removed at path boundaries.
Absolute library search paths from interface link options precede ordinary link
directories, matching CMake's ordering. The fallback accepts joined `-L` and
MSVC `LIBPATH` search options; unsupported interface options report an error
instead of publishing incomplete flags. A matching `bullet-float64.pc` module
supplies its own link flags and bypasses that fallback.
On Linux, sysroot library flags retain the exact selected filename using `-l:`;
unsupported platform/sysroot library serialization reports an error.
Scalar ABI checks retain normal interface targets and mapped link options in an
isolated target graph, independently of pkg-config serialization.
The two precisions
share GNU unique symbols, such as the static in `btTransform::getIdentity()`,
even across `RTLD_LOCAL` plugins, so a process must load only one Bullet
precision.

`DART_USE_SYSTEM_BULLET=OFF` fetches Bullet 3.25 and builds and installs only
the shared `BulletCollision` and `LinearMath` libraries and their headers,
with double precision enabled. DART installs the headers directly under
`<prefix>/include`, not upstream's `include/bullet`. Bullet 3, extras, demos, Python bindings and
upstream unit tests are disabled. The CMake 4 policy minimum is scoped to
Bullet's configure. This is a collision-only SDK; the installed pkg-config
file lists only these two libraries, and upstream's full Bullet CMake package
is not installed.

The installed DART finder requires only Bullet's headers, `BulletCollision`
and `LinearMath`, so this collision-only SDK also supports DART consumers
without BulletDynamics or BulletSoftBody installed. It looks for them, and
their Debug libraries, in the include and library directories where DART
installed them before the consumer's search paths, so a consumer that finds
DART through `DART_DIR`, lists another Bullet first, or finds one itself before
DART, still links the Bullet that DART was built with; the consumer's own
Bullet variables stay as it found them. It uses them only when the headers and
both Release or both Debug libraries are all there, and a Debug-only
installation serves every configuration. Otherwise it finds Bullet as it would
without them, instead of completing DART's files with another Bullet's.

Run `pixi run test-package-core` for a core-only build, isolated installation,
and external world/factory consumers. See the
[package checks](../../tools/package/README.md) for static builds, legacy
components, and parent-project embedding.

## IO

`dart-io` contains the SKEL, SDF, MJCF and URDF loaders. Enable it with
`DART_BUILD_IO=ON` (the default); it requires tinyxml2 10.0.0 or newer (the
Ubuntu 24.04 LTS floor) and urdfdom. SDF
support is optional and uses the environment's sdformat 14 (at least 14.8),
15 or 16. Missing sdformat warns and builds IO without SDF; set
`DART_SKIP_SDFORMAT=ON` to disable SDF deliberately. Standalone builds do not
fetch sdformat. Pixi and package-manager builds continue using the installed
library; Pixi uses sdformat 16.1 or newer within major 16 and urdfdom 6.
SDF loading uses sdformat's validation, schema conversion and frame resolution;
tinyxml2 remains required by the other XML loaders.
CMake selects major 16, then 15, then 14 when several SDKs are available,
using versioned or unversioned package names. Shared `dart-io` links sdformat
privately, so installed consumers do not need its development package. Static
IO exports the selected package and major as a dependency and requires that
same major. Core builds with IO disabled do not discover sdformat.

Source builds using urdfdom below 5.1 should load only trusted URDF: those
versions can interpret URDF text as a printf format string in parser error
logging (fixed upstream in urdfdom 5.1.0, ros/urdfdom#243 and #244). Pixi
builds use urdfdom 6 and are unaffected. Linux wheels bundle urdfdom 6.0.1
and urdfdom_headers 3.0.1, with sdformat rebuilt against them.

Set
`DART_BUILD_GUI=OFF` and `DART_BUILD_DARTPY=OFF` for a headless core plus IO
build.

Use `find_package(DART CONFIG REQUIRED COMPONENTS io)` and link `dart-io`.
Consumers requiring SDF should request `COMPONENTS io-sdf` and link
`dart-io-sdf`, which forwards to `dart-io`. An SDF-off installation reports
that component as not found. `HAVE_SDFORMAT` in `dart/config.hpp` records
whether SDF is enabled; the SDF headers and parser symbols are installed only
when enabled. The other `dart::utils` APIs and header paths are preserved.
Legacy `utils` / `utils-urdf` components and `dart-utils` / `dart-utils-urdf`
targets forward to `dart-io`; applications linked to their former shared
libraries must rebuild.

`DART_BUILD_UTILS_ASSETS=ON` adds the optional online model retriever to
`dart-io` and requires `DART_BUILD_IO=ON`, libcurl 8.5.0 or newer and OpenSSL
Crypto 3.0.13 or newer (the Ubuntu 24.04 LTS versions). Its `utils-assets`
component and `dart-utils-assets` target forward to `dart-io`. Shared installs
link libcurl and OpenSSL privately; only static installs make consumers find
them.

## GUI

Main uses Filament after M6a merged in #3696. The `gui-osg` component fails
with migration text instead of forwarding to `dart-gui`; see the
[renderer implementation record](../dev_tasks/dart7_python_first/README.md#m6a-interface).

`dart-gui` combines the Filament GUI and ImGui and depends directly on core. It
supports `DART_BUILD_IO=OFF` when Python is disabled. `DART_BUILD_GUI=ON` (the
default) requires Filament 1.77.3, GLFW 3.4, libpng, libjpeg, and Dear ImGui
1.92.8 or newer. `DART_USE_SYSTEM_FILAMENT=ON` (the default) uses an installed
Filament SDK; `OFF` uses DART's pinned private SDK, which Linux builds from
source with Clang 20 or newer and Ninja, and macOS arm64 and 64-bit Windows
download as prebuilt archives. `DART_USE_SYSTEM_GLFW=ON`, which Pixi and the
wheel builds select, uses an installed GLFW 3.4. `OFF`, the standalone default,
fetches the SHA-256-pinned GLFW 3.4 release archive and builds it static, with
only the X11 backend on Linux; there it needs the X11 development headers
(`libx11-dev`, `libxrandr-dev`, `libxinerama-dev`, `libxcursor-dev`,
`libxi-dev`, and `libxext-dev` on Ubuntu). A shared `dart-gui` keeps that
GLFW's symbols hidden, and a static build installs GLFW's library and CMake
package beside DART for its exported `dart-gui`. macOS always uses an
installed GLFW (the switch defaults to `ON` there and rejects `OFF`): a GLFW
built into DART, its dartpy module or a downstream library would register the
same Objective-C classes as any other GLFW in the process. For offline
configures,
extract that archive and pass its folder with `FETCHCONTENT_SOURCE_DIR_GLFW`.
The bundled ImGui, the default, is the Dear ImGui v1.92.8 docking release,
which configure fetches as a SHA256-pinned
tag archive, unpatched; its installed `dart/external/imgui/` headers use the
docking layout. For offline configures, extract that archive and pass the
folder that contains `imgui.h` with `FETCHCONTENT_SOURCE_DIR_DART_IMGUI`.
`DART_USE_SYSTEM_IMGUI=ON` uses an installed ImGui instead; a vanilla system
ImGui builds `dart-gui` without docking.

When updating Filament, refresh the paths and file hashes in
`cmake/DARTFilamentNotices.cmake` from the pinned upstream tag. Rebuild the
notice archive from that tag's source directory with GNU tar and gzip.
From DART's root, set `FILAMENT_SOURCE` to the extracted source directory and
use the matching version in the archive name.

```bash
set -o pipefail
sed -nE 's/^ +"([^|]+)\|[a-f0-9]{64}"$/\1/p' cmake/DARTFilamentNotices.cmake |
  tar --format=ustar --mtime=@0 --owner=0 --group=0 --numeric-owner --mode=0644 \
    -C "$FILAMENT_SOURCE" -cf - -T - |
  gzip -n -9 > cmake/filament-notices-1.77.3.tar.gz
sha256sum cmake/filament-notices-1.77.3.tar.gz
```

Update the archive name and SHA-256 in the module. Update the paths in
`NOTICE` and the notice tests. Run
`pixi run python -m pytest tests/test_wheel_filament_license.py` to check
the archive contents and staging behavior.

Use `find_package(DART CONFIG REQUIRED COMPONENTS gui)`, link `dart-gui`, and
include `dart/gui/gui.hpp`. ImGui compatibility headers keep their
`dart/external/imgui/` paths; include ImGui as `<dart/external/imgui/imgui.h>`.
For target-based consumers, if the install prefix also holds another ImGui,
such as a Conda environment's, a bare `<imgui.h>` reaches the bundled header
only when `dart-gui` precedes the other DART targets in `target_link_libraries`;
otherwise it finds that ImGui, whose struct layout differs from the docking
release. The legacy variables `DART_INCLUDE_DIRS` and `DART_LIBRARIES` also
support GUI consumers:
with bundled ImGui and a requested `gui` component, `DART_INCLUDE_DIRS` puts
`<prefix>/include/dart/external/imgui` before `<prefix>/include`, so
`include_directories(${DART_INCLUDE_DIRS})` selects the docking header for a
bare `<imgui.h>`. System-ImGui builds and component requests without `gui`
keep their existing include directories. The legacy
`external-imgui` component and `dart-external-imgui` target forward to
`dart-gui`; applications linked to the former ImGui shared library must
rebuild. The OSG `gui-osg` component, `dart-gui-osg` target, and `dart/gui/osg`
headers are removed; requesting `gui-osg` reports the migration instead of
forwarding to `dart-gui`. The
[visualization guide](../readthedocs/dart/user_guide/visualization.rst) covers
porting.
