# Vanav-diel Architecture

This document summarizes the structure of the codebase, core runtime/data flows, and key design constraints for navmesh conversion and routing.

## Purpose

Vanav-diel is a C++ workspace for:

- Converting FFXI OBJ zone geometry into Recast/Detour navmesh binaries (`.bin`/MSETs)
- Querying intra-zone and world routes
- Diagnosing navmesh connectivity and pathing issues
- Visualizing generated navmeshes

## Repository Layout

- `src/conversion/`: OBJ -> navmesh conversion pipeline
- `src/pathfinding/`: CLI/server request handling and route orchestration
- `src/pathfinding/routing/`: zone/world routing core logic
- `src/debugging/`: connectivity diagnostics and debug APIs
- `src/utilities/`: utility binaries (for example vertex extraction)
- `src/visualization/`: raylib-based navmesh viewer
- `test/`: Catch2 unit/integration/regression tests
- `MSETs/`: generated navmesh binaries
- `OBJs/`: source geometry and zone connection metadata (`*_connections.json`)

## Build-Time Architecture

Top-level build uses CMake (`CMakeLists.txt`) and composes shared libraries plus binaries.

### External Dependencies

- Recast/Detour (via `FetchContent`)
- SQLite3 (required for routing CLI/server; optional for converter/viewer/tests features)
- Catch2 (when `BUILD_UNIT_TESTS=ON`)
- raylib (when `BUILD_BIN_VISUALIZER=ON`)

### Internal Libraries

- `vanav_navmesh_core`: navmesh I/O and shared conversion/pathfinding primitives
- `vanav_navmesh_debug`: common debug helpers
- `vanav_navmesh_debug_tool`: higher-level debug tooling API
- `vanav_zone_router`: zone routing logic used by CLI/server/viewer/tests

### Binaries

- `vanav_convert`: conversion entrypoint, includes preprocessing/generation/postprocessing
- `vanav_query`: zone and world routing CLI
- `vanav_server`: HTTP routing server
- `vanav_debug`: connectivity/diagnostic CLI
- `vanav_viewer`: visualization tool
- `vanav_extract_verts`: utility that extracts walkable verts from navmesh data
- `vanav_tests`: Catch2 test runner

## Conversion Pipeline

Conversion code is intentionally stage-separated:

1. Preprocessing (`src/conversion/preprocessing/`)
   - OBJ-focused cleanup and mesh conditioning (winding, welds, component filtering, frame prep)
2. Generation (`src/conversion/generation/`)
   - Recast voxelization and Detour navmesh build (monolithic and tiled paths)
3. Postprocessing (`src/conversion/postprocessing/`)
   - Navmesh-only operations such as component pruning and revoxelization-based refinement

Primary conversion orchestration lives in:

- `src/conversion/obj_to_mset.cpp`
- `src/conversion/obj_to_mset_cli.cpp`

## Pathfinding and Routing Architecture

### Zone Routing

- Uses Detour navmesh query over a single zone mesh
- Provides corridor + straight-path style waypoint generation
- Shared core is exposed through `vanav_zone_router`

### World Routing

- Uses world graph + DB/metadata-backed transitions between zones
- Coordinates per-zone route segments and transition points
- Surfaced by `vanav_query` and `vanav_server`

### Request/IO Surfaces

- CLI: `src/pathfinding/query_cli.cpp`
- Server: `src/pathfinding/vanav_server.cpp`
- Shared request parsing/helpers: `src/pathfinding/route_request_utils.*`

## Debugging and Diagnostics

Debug tools are isolated from conversion/pathfinding runtime paths:

- `vanav_debug` CLI for point snapping, component diagnostics, and gap analysis
- Shared implementations in `src/debugging/`

This separation keeps diagnostic instrumentation available without coupling it tightly into production routing commands.

## Testing Strategy

Tests are Catch2-based and include:

- Conversion/CLI behavior checks
- Pathfinding regression suites
- Expansion/zone coverage inventories (see `test/pathfinding/README.md`)

The project favors targeted validation of touched functionality instead of always running a full rebuild + full regression matrix.

## Coordinate Frames and Axis Sensitivity (High-Level)

One of the most important architectural constraints is that Recast voxelization is axis-sensitive.

### Coordinate Context

- FFXI collision coordinates use a Y-down convention
- Recast/Detour operate in Y-up convention
- The common transform between spaces is Rx(180 degrees): `Y -> -Y`, `Z -> -Z`

### Why Axis Sensitivity Matters

Recast rasterizes geometry into an axis-aligned voxel grid before region/portal construction. Changing orientation relative to grid axes changes discretization and, therefore, polygon/portal topology.

That means:

- Pre-rotation (geometry rotated before voxelization) and
- Post-rotation (vertex transform after voxelization)

are not topologically equivalent, even if the final vertices appear to be in the same frame.

### Practical Trade-off

- Post-generation coordinate flips often preserve desirable connectivity characteristics, but can produce jagged waypoint paths because portal decisions were made in a different frame.
- Full voxelization in the target frame can improve path smoothness/portal quality, but may alter component structure.

### `--revoxelize` Design Pattern

The converter retains a legacy two-pass option (`--revoxelize`):

1. Build navmesh with standard conversion path and axis handling
2. Extract transformed walkable geometry from the navmesh surface
3. Re-voxelize in the target frame so Recast rebuilds topology there

The second pass is lossy: it lacks the original obstacle and detail geometry
and re-erodes the first mesh. It can change heights and connectivity, and
improved path smoothness is not guaranteed.

## Data and Artifact Boundaries

- Source geometry + zone metadata live under `OBJs/`
- Generated navmeshes live under `MSETs/`
- Runtime graph/anchor data may be sourced from `zone_graph.db`
- Build output is isolated under `build/`

Keeping these boundaries distinct allows repeatable conversion, targeted regeneration, and stable routing/test workflows.

## Architectural Principles

- Keep stage boundaries explicit (preprocess, generate, postprocess)
- Prefer shared libraries for reusable routing/debug functionality
- Keep CLIs thin; put core behavior into reusable modules
- Preserve coordinate-space correctness end-to-end (generation, pruning, snapping, routing)
- Validate behavior with focused regressions closest to changed modules
