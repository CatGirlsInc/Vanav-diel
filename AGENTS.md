# AGENTS

Guidance for AI coding agents working in this FFXI navmesh conversion and routing utility.

## Start Here

- Project overview, build options, and CLI behavior: [README.md](README.md)
- Recast axis-sensitivity details and rationale: [RECAST_AXIS_SENSITIVITY.md](RECAST_AXIS_SENSITIVITY.md)
- Pathfinding regression inventory: [test/pathfinding/README.md](test/pathfinding/README.md)

## Fast Commands

- Configure/build:
  - `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release`
  - `cmake --build build -j`
- Unit tests (when enabled):
  - `cmake --build build --target vanav_tests`
  - `./build/vanav_tests`

Prefer the narrowest validation for the files touched; avoid full rebuilds unless required.

## Component Boundaries

- Conversion pipeline:
  - `src/conversion/preprocessing/` (OBJ conditioning)
  - `src/conversion/generation/` (Recast/Detour generation)
  - `src/conversion/postprocessing/` (navmesh-only processing)
- Routing/debug tools:
  - `vanav_query` for zone/world routing
  - `vanav_debug` for connectivity diagnostics

Keep changes scoped to the relevant stage/tool and avoid cross-cutting refactors unless necessary.

## Project-Specific Pitfalls

- Coordinate transform is critical: conversion defaults to FFXI-to-Recast transform (see [README.md](README.md)).
- Recast voxelization is axis-sensitive; path quality can change by orientation. See [RECAST_AXIS_SENSITIVITY.md](RECAST_AXIS_SENSITIVITY.md).
- Dead-component pruning and NPC-anchor behavior are converter options with routing impact; verify option interactions before changing defaults (see [README.md](README.md)).

## Editing Expectations

- Make the smallest correct change.
- Preserve existing style and architecture.
- Do not duplicate detailed docs in instructions; link to source docs.