# LiDAR parallelization work

Scope: ray preparation, independent parallel ODE queries, parallel point construction,
and a compute / construct / convert-and-publish pipeline. Keep PCL-to-ROS conversion.

## Implementation

- Directions and visualization cells are computed once per CSV entry. Scan metadata
  is prepared in parallel. Original ODE ray updates are needed only for serial
  fallback or validation.
- OdeQueryScene copies source geometry/poses/intensity under the physics mutex.
  It retains no source geometry for later access. Workers own persistent ODE spaces,
  geoms, mesh data/BVHs, rays and results. Static mesh arrays are immutable and shared.
- Private queries support box, sphere, capsule, cylinder, plane and triangle meshes.
  Unsupported shapes or custom mesh callbacks explicitly fall back to a complete
  serial-frame query. Mesh caches detect collision/data/count/scale replacement;
  arbitrary in-place vertex deformation is outside the current rigid-mesh scope.
- All four formats use parallel point construction and stable scan order. Visualization
  is skipped when disabled/unconnected and otherwise reduced in scan order.
- Three stages overlap: sensor compute, point builder, ROS conversion/publisher.
  Bounded queues use backpressure and a finite reusable frame pool. PCL conversion
  remains unchanged. Each stage exclusively owns its frame while modifying it.
- Sampling time and sensor pose share the snapshot boundary. Custom timebase now
  includes full seconds; per-point offsets preserve downsample and rejected samples.
- Optional profiling splits preparation, physics-lock wait/hold, private query,
  queue wait, construction, conversion and publication.
- Callback gates guard queued callbacks during plugin removal. A pending physics-lock
  acquisition can be cancelled by teardown, avoiding a physics-lock/callback-lock cycle.
- CMake enables OpenMP, generated-message dependencies and discovered protobuf.

## Verification

- Source verification: installed libgazebo_ode 11.15.1 reports ODE_EXT_mt_collisions.
  Official ode.cpp registers this flag only under dTLS_ENABLED; the corresponding
  collision_trimesh_internal.h selects thread-local rather than global collider caches.
  Sources: https://github.com/gazebosim/gazebo-classic/blob/gazebo11_11.15.1/deps/opende/src/ode.cpp
  and https://github.com/gazebosim/gazebo-classic/blob/gazebo11_11.15.1/deps/opende/src/collision_trimesh_internal.h
- Direction equivalence: all 800,000 CSV samples, nonidentity installation rotation,
  maximum vector error 1.4571e-15.
- Release/OpenMP plugin build passed; protobuf and libgomp resolve.
- Queue CTest passed: FIFO, backpressure, draining and close wakeups.
- Headless mixed mesh/primitive scene: private versus original queries passed at
  1e-5 m and 1e-6 intensity tolerances; all four formats receive ordered frames.
- Cross-format coordinate/order and per-point timestamp checks passed.
- Actual Gazebo visualization-grid publication checked through a transport subscriber.
- Final dynamic suite passed on the final query implementation: physical movement,
  synchronized teleports, insertion/deletion, reset, active sensor removal and
  actual visualization-grid publication. No serial fallback occurred.
- Rejected-angle and scan-wrap fixture passed on the final build. It also checks
  stable point compaction, uncompressed sample offsets and out-of-range hit intensity.
- Legacy MultiRayShape defaults imply a larger query extent than plugin maxDist.
  Private queries preserve that extent and GetMinRange offset before output clipping.
  Raw distance and intensity comparisons now cover this boundary behavior.
- Shutdown now receives Gazebo's SigInt notification so stages stop submitting
  work before Gazebo/ROS transport teardown. Final high-rate shutdown checks passed.
- A teleport test exposed a reference/snapshot mismatch. Gazebo ROS SetModelState
  changes poses without taking the physics mutex; the test now pauses/drains scans
  around teleports, while ordinary physics movement remains enabled during queries.
  Source: https://github.com/ros-simulation/gazebo_ros_pkgs/blob/noetic-devel/gazebo_ros/src/gazebo_ros_api_plugin.cpp
- Final six-second measurement windows, 20,000 points, small mixed scene:
  original 101.06 frames/s; new serial query 115.32; private 1 worker 207.97;
  private 4 workers 319.60. No observed receive sequence gaps; all exited normally.
  See docs/BENCHMARK_RESULTS.md and docs/benchmark-results.json for methods/results.

## Completion review

- Items 1, 2, 3 and 5 are implemented; PCL conversion remains unchanged.
- Current build, queue tests, full mixed-scene/dynamic/visualization validation,
  rejected-angle/far-range validation and four-scenario benchmark have passed.
- Source review confirms private geoms/BVHs and immutable frame handoff, ordered
  publication, bounded queues/buffers and cancellable teardown waits.
- Remaining boundaries are documented: unsupported geometry fallback, rigid-mesh
  cache scope, external teleport synchronization and scene-specific speedups.

Tests live under livox_laser_simulation/tests. Runtime logs and build artifacts are
in /tmp/mid360-*. No commits or external publication have been requested.
