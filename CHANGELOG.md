# Changelog

All notable changes to this project are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.2.2] - 2026-12-03

Fix the release workflow: release builds no longer fail on linker warnings
from the musl cross builds, and the unsupported i686 manylinux wheel (CentOS 7
is end-of-life) is no longer built.

## [0.2.1] - 2026-12-03

Fix CI: drop the redundant `package.homepage` from `Cargo.toml`, which newer
Cargo warns about (and CI denies warnings).

## [0.2.0] - 2026-10-30

Sensor viewers and no more `ros2` CLI: `v` opens a viewer for images, point
clouds, scans, maps, GNSS, IMU, diagnostics, TF, odometry, paths, joint
states and batteries, and both apps do all ROS access through one
long-lived `rclpy` helper instead of starting `ros2` processes.

### Added
- Topics: TF tree viewer for `/tf` and `/tf_static`: frames as a tree with
  rate, age, stamp delay and transform, the selected frame's chain and pose
  in its root, and checks for stale frames, frames with two parents, cycles
  and disconnected trees.
- Topics: odometry viewer (pose, speed, distance travelled, jumps,
  covariance, a trail and velocity plots), path viewer, joint state viewer
  (joints merged by name, ranges, plots of the selected joint) and battery
  viewer (charge, time left, health, cell balance, voltage and current
  plots).
- Test publishers: `robot_publisher` publishes a TF tree with problems that
  come and go, odometry, a planned path, joint states and a battery; the
  launch file now also starts `dummy_publisher`.
- Topics: image viewer for `sensor_msgs/msg/Image` and
  `sensor_msgs/msg/CompressedImage` topics, opened with `v`. Renders with the
  kitty graphics protocol (Ghostty, kitty, WezTerm), including over SSH, and
  with colored half blocks elsewhere. Supports color, mono, YUV422, Bayer and
  depth encodings plus JPEG, PNG and `compressedDepth`, with an adjustable
  frame rate limit and topic/display rate readouts.
- Topics: point cloud viewer for `sensor_msgs/msg/PointCloud2` topics, also
  opened with `v`: top-down, orbiting perspective and side views with orbit,
  pan and zoom keys, coloring by rgb, intensity, height or distance, a ground
  grid, and statistics (point count, valid share, fields, bounds). Braille
  dots replace kitty graphics where the terminal lacks them.
- Topics: `LaserScan` topics open in the point cloud viewer, with the scan's
  angle span, range limits and measured ranges as statistics.
- Topics: diagnostics viewer for `diagnostic_msgs/msg/DiagnosticArray` topics:
  statuses merged from all publishers into one table sorted by severity, with
  per-status details, a problems-only filter and stale detection after 5 s.
- Topics: `OccupancyGrid` maps and costmaps open in the image viewer, north
  up, with resolution, size, origin and coverage statistics.
- Topics: GNSS viewer for `sensor_msgs/msg/NavSatFix` with fix status,
  satellite systems, accuracy and a track of recent fixes.
- Topics: IMU viewer for `sensor_msgs/msg/Imu` with orientation, turn rate,
  acceleration, a gravity check against the orientation and 10 s plots.
- Topics: viewers subscribe transient local when all publishers are, so
  latched topics such as maps arrive even if published earlier.
- Topics: the mouse wheel zooms the point cloud viewer; the mouse is captured
  only while it is open.
- Topics: a `◉` in the new `V` column marks topics that can be viewed.
- Test fixtures: an `image_publisher` node publishing an animated camera image
  (raw and JPEG) and a depth image, a `lidar_publisher` node simulating a
  32-beam lidar, a 2D laser scanner and a colored cloud, a
  `diagnostics_publisher` node simulating several drivers' diagnostics, and a
  `nav_publisher` node publishing a latched map, a costmap, a GNSS fix and an
  IMU, all started by `dummy_publishers.launch.py`.

### Changed
- Topics: all ROS access goes through one long-lived `rclpy` helper instead
  of a `ros2` CLI process per topic list refresh, watched topic (`hz` and
  `delay`), echo and viewer. Watching a topic no longer starts two processes
  of about 100 MB each, and its first rate shows after about a second
  instead of three.
- Topics: rates and delays are measured over the last 10 seconds, so a topic
  that stops publishing drops to 0 Hz instead of keeping its old rate.
- Topics: subscriber counts no longer include the app's own subscriptions.
- Topics: the echo pane shows at most 20 messages per second.
- Params: all parameter access goes through one long-lived `rclpy` helper
  that calls the nodes' parameter services directly, instead of a
  `ros2 node list` plus a `ros2 param dump`, `set` or `load` process per
  node and request. A refresh queries all nodes at once, a node that does
  not answer is skipped after 5 seconds, and the first parameters show as
  soon as nodes are discovered. Neither app needs the `ros2` CLI any more.
- Params: setting a value keeps the parameter's type where it can: an
  integer sets a double parameter, and any text sets a string parameter.
- Params: array types show as `Integer[]`, `Double[]` and so on.

### Fixed
- Topics and params: moving past the first or last item no longer wraps
  around to the other end of the list; `PgUp`/`PgDn` jump to the first and
  last item instead.
- Topics and params: the list uses the full terminal height and scrolls
  only as far as needed to keep the selection on screen, with a scrollbar on
  its right border. It assumed a 20-row screen before, so on taller
  terminals it jumped back towards the top and left rows unused, and
  collapsing groups no longer leaves empty rows while items above are hidden.
- Params: a failed set stays on screen until it expires; the next periodic
  refresh hid it within seconds.
- Params: the live tests wait for the test nodes to be discovered, which
  made them fail in CI.
- Params: `Ctrl+l` opens the load dialog; the `l` navigation key took it before.
- Params: loading a dump skips parameters that already have the file's
  value, so read-only parameters no longer make it fail.
- Topics: if the ROS helper exits, it is restarted and the watched topics,
  echo and open viewer are restored; watched topics stay listed even if a
  topic list misses them.
- Test fixtures: `multi_publisher` now publishes real JPEG camera images,
  point clouds with x/y/z fields and valid `32FC1` depth images instead of
  placeholder bytes, and builds the depth image with numpy instead of a
  per-pixel Python loop that loaded the CPU.

## [0.1.10] - 2026-10-29

Re-release of 0.1.9, which was tagged before its version bump and therefore
never reached crates.io or PyPI. Contains all 0.1.9 changes.

### Fixed
- `Cargo.lock` pinned `num_threads` 0.1.9, which does not exist on crates.io,
  breaking every build from a clean registry (including the Docker image).
- The release workflow now checks that the tag matches the `Cargo.toml`
  version and that `Cargo.lock` resolves before building or publishing.

## [0.1.9] - 2026-10-29

### Changed
- Params: a refresh now dumps up to 8 nodes' parameters concurrently instead
  of one at a time. With 32 nodes a full refresh drops from ~60 s to ~6 s, so
  values no longer lag several refresh intervals behind on larger graphs.

### Fixed
- Topics: watching a topic without a header no longer respawns
  `ros2 topic delay` every 2 seconds; delay monitoring stops once the topic is
  known to have no stamp.

## [0.1.8] - 2026-10-29

### Added
- ROS2 Lyrical Luth support. Both TUIs and the `ros2_tui_test` fixtures are
  verified against Lyrical; `docker/run.sh` now honours `ROS_DISTRO`
  (e.g. `ROS_DISTRO=lyrical ./docker/run.sh topics`, default `humble`).

- CI `ros-integration` job that runs the full test suite, including the live
  graph tests, against the dummy publishers on Humble and Lyrical.
- `--no-initial-fetch` is now honoured by both TUIs.

### Changed
- Updated dependencies to their latest releases (ratatui 0.30.2, clap 4.6.7,
  tokio 1.54.1, crossbeam 0.8.5, regex 1.13.1, serde 1.0.229, ...) and
  refreshed `Cargo.lock`.
- Removed the unused `clap_complete`, `itertools`, and `serde_json`
  dependencies.

### Fixed
- Topics: unwatching a topic or quitting no longer leaves `ros2 topic hz` /
  `ros2 topic delay` / `ros2 topic echo` processes running in the background.
- Topics: delay now shows "no stamp" for header-less messages instead of
  loading forever (the CLI reports this on stderr, which was never read).
- Topics: `Space`, `r`, and `F5` now refresh the topic list as documented.
- Topics: `Enter` in the detail view toggles the topic being viewed, not
  whichever row the list selection has drifted to.
- Topics: re-watching a topic whose measurement had ended no longer stays
  stuck loading; late metric updates no longer show values on unwatched topics.
- Topics: "collapse/expand all" (`c`) is no longer undone by the next refresh.
- Topics/params: the selected row stays put when a refresh adds rows above it.
- Params: periodic refreshes now update displayed values and drop parameters
  of nodes that have gone away.
- Params: editing parameters of namespaced nodes (e.g. `/robot/driver`) sends
  the correct node and parameter name to `ros2 param set`.
- Params: dump/load default to a relative file name (`robot_driver.yaml`
  instead of `/robot_driver.yaml` at the filesystem root) and work from a
  parameter namespace group, targeting its owning node.
- Params: any key now dismisses the warning popup (`q` used to quit).
- `--refresh 0` and non-numeric refresh values are rejected with an error
  instead of busy-looping or being silently replaced by the default.
- The terminal is restored if either TUI panics.
- Docker builds no longer copy the host `target/` directory into the image.
- Dropped the obsolete `tests_require` option from the test publisher's
  `setup.py`, which newer setuptools reports as an unknown option.

## [0.1.6] - 2026-06-17

### Security
- Params command layer no longer builds shell command strings. `set`, `dump`,
  `load`, and `list` now pass node names, parameter values, and file paths
  directly to the `ros2` process, eliminating shell word-splitting and
  command-injection vectors. `ros2 param dump` writes its output file in Rust
  instead of a shell `>` redirect, so paths containing spaces work correctly.

### Fixed
- Every one-shot `ros2` CLI call now runs with a timeout. A single unresponsive
  node (one whose parameter or topic services never answer) previously stalled
  an entire refresh and froze the UI; such a node is now skipped after the
  timeout while the rest of the graph continues to load.

### Changed
- Replaced the deprecated and unmaintained `serde_yaml` dependency with its
  maintained drop-in fork `serde_yaml_ng`.

### Added
- Async unit tests for the command helper (timeout and no-shell-interpretation
  guarantees) and `#[ignore]`-gated live ROS2 integration tests for the
  parameter fetch and dump-to-path-with-spaces flows.

## [0.1.5] - 2026-06-17

### Added
- Dockerized test environment (`docker/run.sh`) that builds a ROS2 Humble image
  with the dummy publishers, so the TUIs can be tried without a local ROS2
  install.

### Changed
- Upgraded `ratatui` to 0.30 (and refreshed `clap`, `clap_complete`,
  `itertools`, `once_cell`, and `regex`).
- `topics` and `params` now report their version from `CARGO_PKG_VERSION`
  instead of a hardcoded string.

### Fixed
- Resolved a Clippy `collapsible_match` failure that broke CI.
- Fixed the `multi_publisher` test node hanging parameter queries: it now runs
  on a `MultiThreadedExecutor` with its publish timers in a dedicated callback
  group, keeping parameter services responsive.

## Earlier releases

Releases [0.1.0] through [0.1.4] predate this changelog. See the
[GitHub releases](https://github.com/TillBeemelmanns/ros2_tui/releases) for
their history.

[Unreleased]: https://github.com/TillBeemelmanns/ros2_tui/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/TillBeemelmanns/ros2_tui/compare/v0.1.10...v0.2.0
[0.1.10]: https://github.com/TillBeemelmanns/ros2_tui/compare/v0.1.9...v0.1.10
[0.1.9]: https://github.com/TillBeemelmanns/ros2_tui/compare/v0.1.8...v0.1.9
[0.1.8]: https://github.com/TillBeemelmanns/ros2_tui/compare/v0.1.7...v0.1.8
[0.1.6]: https://github.com/TillBeemelmanns/ros2_tui/compare/v0.1.5...v0.1.6
[0.1.5]: https://github.com/TillBeemelmanns/ros2_tui/compare/v0.1.4...v0.1.5
[0.1.4]: https://github.com/TillBeemelmanns/ros2_tui/releases/tag/v0.1.4
[0.1.0]: https://github.com/TillBeemelmanns/ros2_tui/releases/tag/v0.1.0
