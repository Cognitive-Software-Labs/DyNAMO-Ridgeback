# Isaac Sim backend overview

Isaac Sim 6.1 is one of the shared autonomy stack's three backends, alongside
Gazebo and physical hardware. The bounded migration compatibility gate passed;
statistical exploration qualification remains open. The
[project backlog](../BACKLOG.md) owns exploration and robot work. The
target-distance benchmark runs on Isaac with `backend:=isaac`. Its semantics are
in [target-distance benchmarking](../target_distance_benchmarking/overview.md),
and its open Isaac work is in the
[benchmarking backlog](../target_distance_benchmarking/BACKLOG.md#benchmark-shutdown-qualification).
Historical controls are not current performance baselines.

## Current references

| Document | Owns |
|---|---|
| [Shared robot geometry](../robot/geometry.md) | Mounts, dimensions and provenance |
| [Collision model](../robot/collision_model.md) | Physical envelope, Nav2 footprint and backend distinctions |
| [Isaac robot model](robot-model.md) | USD import, articulation and PhysX colliders |
| [Experimental wheel-contact drive](mecanum-drive.md) | Isolated physical-drive harness, assumptions and qualification gates |
| [LiDAR pipeline](lidar-pipeline.md) | Scan assembly, ROS contract and qualification procedure |
| [Camera depth](camera-depth.md) | D455 modes, ROS contract, validation and troubleshooting |
| [Benchmark repeatability fixes](../target_distance_benchmarking/isaac_repeatability.md) | Renderer, monocular startup and scene-cleanup rationale; test evidence and limits |
| [Exploration evaluation](../exploration/evaluation.md) | Coverage, navigation outcomes, and run procedure |
| [Ground-truth maps](../../src/ridgeback_autonomy/sim/ground_truth_maps/README.md) | Map generation and provenance |
| [Environment selection](rollback.md) | Selected 6.1 environment, retired local 6.0.1 fallback and verification limits |

## Archived evidence

- [Isaac 6.0 first-drive snapshot](../../archive/engineering/2026-07-11-isaac-first-drive.md)
- [6.1 migration](../../archive/engineering/2026-09-13-isaac-6.1-migration.md)
- [LiDAR qualification](../../archive/engineering/2026-09-17-isaac-lidar-qualification.md)
- [Gazebo lidar integration](../../archive/engineering/2026-09-18-gazebo-lidar-integration.md)
- [World seating](../../archive/engineering/isaac_world_seating.md)
- [Investigation history](../../archive/engineering/port-history.md)
