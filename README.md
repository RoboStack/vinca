# vinca

Generates the [rattler-build](https://rattler.build) recipes of a ROS
distribution, and the GitHub Actions workflow that builds them, for
[RoboStack](https://robostack.github.io). A Rust rewrite of the Python vinca, reusing
[pixi-build-ros](https://github.com/prefix-dev/pixi/tree/main/crates/pixi_build_ros)'s
`package.xml` parsing and rattler-build's own crates for rendering.

Status: experimental. It generates the same recipes as the Python vinca for
RoboStack's humble, about 20 times faster (see
[Differences from Python vinca](#differences-from-python-vinca)).

The Python vinca lives on in the [`python`](https://github.com/RoboStack/vinca/tree/python)
branch; its last release is [v0.3.0](https://github.com/RoboStack/vinca/releases/tag/v0.3.0).

## Usage

```bash
# recipes for one target platform, without those already published on the
# configuration's skip_existing channels (same name, version and build string)
vinca generate --config vinca.yaml --platform linux-64 --out recipes

# every recipe, published or not
vinca generate --platform linux-64 --all

# the CI jobs that build ./recipes: as JSON, {"stages": [[{"id", "name", "recipes",
# "needs"}]]} (RoboStack/vinca#201's format), and/or a workflow from a template
vinca workflow --platform linux-64 --recipes recipes --timings build_timings.json \
  --json jobs.json \
  --template .github/build-template.yaml --out .github/workflows/build.yaml \
  --var distro=humble --var branch=buildbranch_humble_linux_64

# pin a distribution's releases with their dependencies (rosdistro_snapshot.yaml)
vinca snapshot --distro jazzy --rosdistro-ref jazzy/2026-10-05

# every selected package's requirements, as JSON (for dependency/pinning tools)
vinca requirements --platform linux-64

# solve recipes' host environments, one JSON request per line on stdin, with the
# repodata kept in memory (RoboStack's check-deps: 161 s -> 30 s for humble)
echo '{"recipe": "fake/recipe.yaml"}' | vinca solve --platform linux-64 -c conda-forge
```

As a conda package: `pixi add -c https://prefix.dev/tobias-fischer/robostack-tools vinca` (every
release is published there), `pixi build`, or a source dependency of another pixi workspace.

## Configuration

A distribution is configured by its `vinca.yaml`, which can `extends:` another one
(e.g. a base shared by several distributions):

- package lists are combined, `mutex_package` is merged, every other key replaces
  the base's;
- selectors (`if`/`then`/`else`) are resolved for the target platform;
- unknown keys are errors.

Each layer (each `vinca.yaml`) can have these next to it; for the per-package files,
the extending layer's entry of a package wins:

| file | |
|---|---|
| `<patch_dir>/<pkg>.patch`, `<pkg>.<platform>.patch` | source patches; `<platform>` is `linux`, `osx`, `win`, `unix` or `emscripten` |
| `tests/<pkg>.yaml` | the package's tests |
| `files/<pkg>/` | copied into the package's recipe directory (e.g. `ros_workspace`'s activation scripts) |
| `pkg_additional_info.yaml` | per package: `build_number`, `additional_cmake_args`, dependency fixes (`add_host`, `remove_run`, …) |
| `conda_index` files (e.g. `robostack.yaml`) | rosdep key → conda packages |

`<pkg>` is a ROS or a conda name. Entries for packages that aren't in the
distribution are warned about.

The keys of `vinca.yaml`:

| key | |
|---|---|
| `ros_distro` | the rosdistro distribution |
| `rosdistro_snapshot` | pinned releases with their dependencies (`vinca snapshot`) |
| `rosdistro_additional_recipes` | packages from elsewhere: `url`, `tag` or `rev`, `version`, `additional_folder`, `package_xml_name`, `submodules`, `override` |
| `packages_select_by_deps` | the packages to build, with their dependencies |
| `packages_exclude` | not built, and dropped from other packages' dependencies |
| `packages_skip` | not built; dependents keep the dependency |
| `conda_index` | rosdep key → conda packages (`robostack:` per platform) |
| `patch_dir` | where the patches are |
| `build_number`, `mutex_package`, `package_name_mode` | |
| `skip_existing` | channels whose builds aren't built again |
| `conditional_python_dependency` | only packages with Python content (ament_python, message packages, Python dependencies) get Python in host/run and with it the Python variants; the others are built once, with a test that they install no Python modules |

An additional recipe that replaces a release of the snapshot needs
`override: <reason>` (RoboStack/vinca#126); vinca warns when the release is newer.

## The workflow

vinca decides what each job builds and which jobs it waits for. How a job builds
belongs to the caller: the template's `jobs.build` is copied once per job, in its
place, with `@recipes@` replaced by the job's recipes (`@name@` for any
`--var name=value`, in string values); its own `needs` and the template's other
jobs are kept.
Keep the job small (e.g. a composite action) so that many jobs fit GitHub's 500 KiB
workflow limit.

- Each job **needs only the jobs that build its recipes' dependencies**, not a whole
  previous stage, so it starts once those are built, and a failure only skips the
  recipes that depend on it.
- Recipes are clustered into jobs by **earliest finish time**, taken in order of the
  work that depends on them. Several schedules, from many small jobs to few large
  ones, are simulated on the available runners (`runners` in the timings; 20, or 5
  on macOS), and the fastest one that fits the size limit is written.
- Legacy-name aliases (`ros-<distro>-<pkg>`) are built in their package's job. They count
  towards `--max-batch`, but are never split from their package to keep to it.
- The jobs are called `job_0`, `job_1`, ...; a template job with such a name is an error.

## Differences from Python vinca

These are the Python vinca's recipes for RoboStack's humble (vinca 74d1e85 / RoboStack/vinca#200):

- Same recipes on linux-64, osx-arm64 and win-64 (2531 / 2181 / 1837): patches,
  sources, tests and metadata are identical.
- Platform selectors are resolved at generation, so each recipe carries the
  target's build script (`script: build_ament_cmake.sh`), not both.
- The build scripts are pixi-build-ros's: one bash script per build type (ament_cmake,
  ament_python, cmake, catkin), run with brush on Windows.
- Packages that only wrap a conda-forge package (`generate_dummy_package_with_run_deps`)
  only depend on it and the mutex.
- Every ament package gets a `package_contents` test for its `package.xml` (RoboStack/vinca#108).
- Licenses: an explicit table maps the common non-SPDX names, and everything else
  has to be valid SPDX.

`vinca snapshot` writes the same snapshot as the Python vinca-snapshot (checked for jazzy at
`jazzy/2026-10-05`: 2469 packages, identical), in 23 s instead of 6 min. Snapshot
entries without `dependencies` are an error: regenerate the snapshot. A package whose
`package.xml` can't be read is an error too, and no snapshot is written; leave out one that
is really gone with `--allow-missing <package>`.

Not ported: GitLab/Azure pipelines, `vinca-migrate`, `variants_mode: local`,
`skip_testing`, single-file recipes, archive and GitLab sources, remote `conda_index`,
`-n` (skip-existing compares exact build strings).

## For contributors

```bash
pixi run test         # cargo test
pixi run lint         # cargo fmt, cargo clippy --all-targets -- -D warnings
pixi run typos
pixi run toml-format
pixi run toml-lint
```

Data flow of `generate`, one module each:

| module | |
|---|---|
| `config` | the `vinca.yaml` layers (`extends`), selectors resolved for the platform, and per layer the patches, tests, `pkg_additional_info.yaml` and `conda_index` files, keyed by `package_key` (the ROS name) |
| `distro` | the snapshot (versions, sources, dependency graph) and the package.xml files: rosdistro's release cache, else the pinned tag on GitHub; REP 149 conditions in a fixed environment |
| `generate` | selection, rosdep → conda names, RoboStack's per-package configuration (dependency fixes, tests, sources), aliases, wrappers and the mutex |
| `recipe` | the typed recipe and its directory (recipe.yaml, scripts, patches, test files) |
| `skip_existing` | drops the recipes whose builds are on the `skip_existing` channels |
| `workflow` | jobs, their needs and the GitHub Actions workflow, from a directory of recipes (no network) |

Besides: `snapshot` (writes `rosdistro_snapshot.yaml`), `solve` (the `solve`
subcommand: host environments against channels' repodata), `selectors`. License mapping (SPDX), the rosdep lookup, the requirement rules and the build scripts are pixi-build-ros's (shared with `pixi build`), which builds are published rattler-build's.

Network: `generate` and `requirements` fetch rosdistro's index and release cache
(and package.xml files the cache doesn't match), `skip_existing` and `solve` the
channels' repodata, `snapshot` rosdistro. `workflow` and the tests need none.

The golden test (`src/golden.rs`) generates the offline distribution in
`tests/fixture` for linux-64 and win-64 and compares with
`tests/fixture/expected`; after an intended change, rewrite it with
`VINCA_UPDATE_GOLDEN=1 cargo test golden` and review the diff.

To check that a change leaves real recipes alone, generate a distribution
(e.g. RoboStack's `distros/<distro>/work`) with the old and the new binary and
`diff -r` the two directories.
