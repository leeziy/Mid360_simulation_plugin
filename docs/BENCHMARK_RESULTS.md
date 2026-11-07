# ODE parallelization validation

Tested on 2026-11-07 with ROS Noetic, Gazebo 11.15.1, PCL 1.10,
GCC 9.4, Release builds and four available logical CPUs.

## Throughput

The fixture is `livox_laser_simulation/tests/query_validation.world`, reduced to
one sensor. It contains a rotated closed triangle mesh, box, sphere, cylinder
and plane. Each message has 20,000 points in Livox PointCloud2 format.
Visualization and reference validation are disabled. The requested sensor rate
is 1,000 simulation Hz, and physics is unthrottled to expose computation capacity.
Normal model defaults (10 Hz) are unchanged by this implementation.

Each configuration warms up, then measures received messages for six wall seconds.
Configurations run sequentially on the same machine. These are short measurements
in a small scene, not predictions for large meshes or other machines.

| Configuration | Received frames/s | Observed sequence gaps | Median physics lock held, ms | Median private query stage, ms |
| --- | ---: | ---: | ---: | ---: |
| Original plugin | 101.06 | 0 | Not instrumented | Not applicable |
| New pipeline, original serial ODE query | 115.32 | 0 | 8.0961 | Not applicable |
| Private ODE query, 1 worker | 207.97 | 0 | 0.0024 | 4.3814 |
| Private ODE query, 4 workers | 319.60 | 0 | 0.0029 | 2.5550 |

The four-worker end-to-end receive rate is about **3.16 times** the original.
Physics lock timing in serial mode includes ray reset/update, reference query
and copying results. Private mode holds the lock for the snapshot; the private
query stage includes proxy synchronization, intersection and result processing.
Initial mesh extraction/build cost is excluded from steady-state medians.

The original source was archived from commit
`a73c6a8f2918900ea243507a485664f29e4add11`. Its only build changes were using the
installed protobuf library and adding generated-message dependencies; its runtime
source was unchanged. All four final benchmark configurations exited normally.
Raw results are in [benchmark-results.json](benchmark-results.json).
The JSON clock-advance metric is derived from message stamps, not Gazebo world
statistics; the original header uses the ROS clock while the new header records
the snapshot's simulation time. Do not treat it as a direct accuracy comparison.

To reproduce after sourcing ROS and the current devel space:

```bash
python3 livox_laser_simulation/tests/benchmark.py --baseline-lib /path/to/original/lib --seconds 6
```

## Correctness and lifecycle checks

- All 800,000 Mid360 directions checked with a nonidentity mounting rotation;
  maximum vector difference from the original expression was 1.4571e-15.
- Release/OpenMP plugin build passed; protobuf and libgomp resolve.
- CTest `bounded_queue_test`: FIFO, blocking backpressure, drain-on-close and
  waking both blocked producers and consumers on close passed.
- `query_validation.py`: raw distances and intensities match original ODE queries
  captured under the same lock, to 1e-5 m and 1e-6 respectively. Tests cover the
  mixed scene, mounting rotation, downsample=2, continuous physical motion,
  synchronized teleports, insertion/deletion, world reset and active sensor removal.
- Four output modes agree on coordinates and scan order; point times and lines
  are checked. A Gazebo subscriber receives the 5,000-cell visualization grid.
- `filter_validation.py`: out-of-bounds angles, scan-pattern wrap, varying compacted
  point counts, preserved sample offsets and retained intensity for out-of-range
  hits passed. Both test suites exited normally on the final implementation.
- Final four-scenario high-rate test observed no receive sequence gaps and normal
  shutdown. Earlier shutdown issues prompted callback lifetime guards, cancellable
  physics-lock acquisition and early quiescence on Gazebo's SigInt event.

## Boundaries

Private proxies support box, sphere, capsule, cylinder, plane and triangle meshes.
Unsupported shapes and meshes with custom collision callbacks use an explicit
complete-frame serial fallback. The runtime checks ODE's thread-local collision
configuration. Arbitrary in-place mesh deformation is not tracked by the rigid
mesh cache; replacement, triangle-count and scale changes invalidate it.

Gazebo ROS SetModelState changes poses without taking the physics mutex. Teleport
tests therefore pause physics and drain in-flight scans around pose changes;
ordinary physics-driven motion remains enabled during query validation.

For compatibility the original MultiRayShape query extent/range offset is retained
before plugin output-range clipping, including original out-of-range intensity.
