# vinca

rattler-build recipe (i.e. conda recipe v1) generator for ROS packages

**vinca 0.3.0 is the last release of the Python vinca.** Its successor is a Rust
rewrite ([vinca-rs](https://github.com/Tobias-Fischer/vinca-rs)), which takes over
this repository after the release; the Python version stays available at the
`v0.3.0` tag.

**WARNING**:
This project is actively mantained and can frequently change based on the needs of the RoboStack project.

## Concept

The tool generates `conda` rattler-build recipes to capture all the selected ROS packages.

## Example

The repo contains a `vinca` tool that reads a `vinca.yaml` file that contains all its metadata.

For an up-to-date example of how to write a `vinca.yaml`, check the repos of the maintained RoboStack distros:
* https://github.com/RoboStack/ros-noetic/
* https://github.com/RoboStack/ros-humble
* https://github.com/RoboStack/ros-jazzy/

## Selecting and excluding packages

`packages_select_by_deps` lists the packages to build; their dependencies are added
automatically. Two keys exclude packages again, as plain names or under a selector
(`- if: win` / `then: [...]`), and both also take them out of
`packages_select_by_deps`, so one selection can be narrowed per platform or per
configuration:

* `packages_exclude`: not built, and dropped from the dependencies of every other
  package. Use it for a package that doesn't build on a platform and isn't needed.
* `packages_skip`: not built, but packages that depend on it keep the dependency, for
  example on a build that is already published.

```yaml
packages_select_by_deps:
  - desktop
  - foxglove_bridge
packages_exclude:
  - if: win
    then:
      - foxglove_bridge
```

They replace `packages_skip_by_deps` and `packages_remove_from_deps`: a package that
was in `packages_remove_from_deps` goes into `packages_exclude`, one that was only in
`packages_skip_by_deps` into `packages_skip`. The old keys still work as before, with a
deprecation warning.

A ROS package whose name a `conda_index` maps to a conda package (for example
`tl_expected` mapped to `cpp-expected`) is not built: dependencies on it resolve to the
conda package, and a ROS build would shadow that package under the same name.

## Sharing configuration between distributions

A `vinca.yaml` can build on another one with `extends: <path>` (relative to the file),
for example one configuration per ROS distribution on top of a shared one:

```yaml
# distros/jazzy/vinca.yaml
extends: ../../shared/vinca.yaml
ros_distro: jazzy
mutex_package:
  version: 0.19.0
  run_constraints:
    - libprotobuf 7.35.*   # replaces the shared libprotobuf constraint
packages_exclude:
  - if: win
    then: [some_package]
```

- `packages_select_by_deps`, `packages_exclude` and `packages_skip` are combined (the
  base's entries first).
- `mutex_package` is merged: the extending file's keys win, and its `run_constraints`
  replace the base's constraint on the same package and add the others.
- Any other key of the extending file replaces the base's.
- Files next to each configuration are combined too, relative to that
  configuration's directory: `pkg_additional_info.yaml` and `<patch_dir>/dependencies.yaml`
  per package (the extending file's keys win), patches and `tests/` per package (the
  extending file's file wins), and `conda_index` files (the extending file's mappings
  are looked up first).

A base configuration can itself extend another one. Paths (`patch_dir`,
`rosdistro_snapshot`, `rosdistro_additional_recipes`, `conda_index` files) are relative
to the file that sets them.

## Package tests

`tests/<package>.yaml` (next to `vinca.yaml`, or next to a configuration it extends)
becomes the `tests` section of the package's recipe. Selectors that test `ros_distro`
are resolved by vinca, so one test file can serve several distributions; all other
selectors are left to rattler-build:

```yaml
tests:
  - script:
      - if: ros_distro in ["humble", "jazzy"]
        then:
          - if: osx
            then: export ROS_LOCALHOST_ONLY=1 && launch_test smoke_test.py
        else:
          - launch_test smoke_test.py
```

## Package naming

The optional `package_name_mode` setting controls the transition from legacy distro-qualified names such as `ros-humble-rclcpp` to ROS-major-version names such as `ros2-rclcpp`:

* `legacy` (default): generate only distro-qualified package names.
* `both`: generate the new names and compatibility packages under the legacy names. Each compatibility package depends on the corresponding new package at the same version.
* `new`: generate only the new names.

Existing configurations remain on `legacy` when this setting is omitted. To start migrating a distribution to the new names, use:

```yaml
package_name_mode: both
```

Once users and downstream projects have migrated, switch to `new` to stop generating the compatibility packages. New ROS 1 package names use the `ros-` prefix; new ROS 2 package names use `ros2-`.

## Python dependency

By default every generated recipe has `python` in `build`, `host` and `run` (and
`numpy`/`pip` in `host`), so building for several Python versions rebuilds every
package once per version. With

```yaml
conditional_python_dependency: true
```

only packages that need Python get it in `host`/`run`: `ament_python` packages, members
of `rosidl_interface_packages`, and packages that depend (build, exec, run or test) on
`rclpy`, `pybind11`, `python_cmake_module`, `ament_cmake_python` or a rosdep key
containing `python` or starting with `pybind`. All other packages only get a build-time
interpreter pinned to `python_min`, which does not create a Python variant.

## Variants mode

The optional `variants_mode` setting controls how rattler-build receives the
repository-level `conda_build_config.yaml`:

- `global` (default) leaves generated recipes unchanged. Builds must pass the
  root configuration explicitly, for example with
  `rattler-build build ... -m ./conda_build_config.yaml`.
- `local` generates a `variants.yaml` beside every `recipe.yaml`. Vinca converts
  legacy comment selectors to v1 selectors and keeps only pins used by that
  package. Builds must not pass the root configuration with `-m`, because an
  explicit variant file takes precedence over the recipe-local file.

```yaml
variants_mode: local
```

Local mode requires `conda_build_config.yaml` next to `vinca.yaml`. Optional
per-package additions or replacements can be declared in
`pkg_additional_info.yaml`:

```yaml
my_ros_package:
  variant_overrides:
    c_stdlib_version:
      - '2.28'
```

## Configuring setup-pixi in generated workflows

Generated GitHub Actions workflows use `prefix-dev/setup-pixi@v0` by default. Override the action version in `vinca.yaml` when needed:

```yaml
setup_pixi_version: latest
pixi_version: latest
```

`setup_pixi_version` selects the `prefix-dev/setup-pixi` action release and defaults to `v0`. `pixi_version` selects the Pixi binary installed by that action and defaults to `latest`. Semantic versions may be written with or without the `v` prefix; Vinca adds exactly one `v` when needed. Symbolic references such as `latest` and GitHub Action commit hashes are passed through unchanged, so a pinned action is also supported:

```yaml
setup_pixi_version: 0123456789abcdef0123456789abcdef01234567
pixi_version: v0.78.0
```

Pinning a release or full action commit hash is recommended for reproducible workflows.

## Managing conda-forge pinning

RoboStack repositories can keep their global pins reproducible without copying and
manually editing conda-forge's full pinning file. Add a `vinca_pinning.yaml` file:

```yaml
conda_forge_pinning_version: 2026.08.20.20.38.26
migrations:
  - libboost190
pinning_overrides:
  python:
    - 3.14.* *_cp314
  # Override every member of a zip_keys group together.
  is_python_min:
    - false
  python_impl:
    - cpython
  # Remove a pin inherited from conda-forge-pinning.
  docker_image: null
```

Render the build-tool input with:

```shell
vinca-pinning-render
```

The renderer downloads that exact `conda-forge-pinning` package and starts with its
`conda_build_config.yaml`. It sorts the named migrations by `migrator_ts`, just as
`conda-smithy` does, and combines each one using the [CFEP-9 variant algebra](https://github.com/conda-forge/cfep/blob/main/cfep-09.md).
An override set to `null` removes that key from the generated config, including
pins added by migrations. To remove a key in a `zip_keys` group, set every member
of that group to `null`; the group is removed as well.

For a full rebuild, update the base and eligible migrations with:

```shell
vinca-pinning-update --render
```

The updater updates the base `conda_forge_pinning_version` to the latest one, but keeps `pinning_overrides` unchanged. It uses existing generated recipes
when available; otherwise it collects the would-be recipe dependencies for Linux,
macOS, and Windows without fully generating the recipes. The ROS distro model and
parsed group dependencies are reused across platforms. For each active, non-paused
conda-forge migration, it checks the public
conda-forge migration status and applies it only after all feedstocks producing the
external dependencies of the selected ROS recipes are marked done. Previously
applied migrations remain selected while they are active; migrations incorporated
into a newer base disappear from the list automatically.

Use repeatable `--platform` options to limit dependency discovery, and use `-d` when
the RoboStack repository is not the current directory.
