# Vanav-diel

Unified workspace for FFXI navmesh generation, routing, and visualization.

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

### Options

- `BUILD_BIN_CONVERT` – OBJ to navmesh converter (default: ON)
- `BUILD_BIN_ROUTING_CLI` – zone routing CLI (default: ON)
- `BUILD_BIN_DEBUG_TOOL` – debug connectivity tool (default: ON)
- `BUILD_BIN_VISUALIZER` – navmesh visualizer (default: ON)
- `BUILD_UNIT_TESTS` – unit tests (default: ON)
- `VANAV_MSET_DIR` – path to navmesh directory (default: ./MSETs)

Example:

```bash
cmake -S . -B build -DBUILD_BIN_VISUALIZER=OFF -DBUILD_UNIT_TESTS=ON
```

## Binaries

- **vanav_convert** – OBJ to baked zone navmesh generator
- **vanav_query** – world and zone routing CLI
- **vanav_debug** – connectivity diagnostic tool
- **vanav_viewer** – 3D navmesh visualizer

## Conversion Features

Conversion code is split by stage:

- `src/conversion/preprocessing/` - OBJ-only mesh conditioning (flip, winding, weld, OBJ component pruning)
- `src/conversion/generation/` - Recast/Detour navmesh generation
- `src/conversion/postprocessing/` - navmesh-only processing (revoxelize, dead-component pruning, navmesh OBJ extraction)

### --flip-yz: Coordinate Frame Transformation

Convert FFXI's Z-up coordinate system to Recast's Y-up space:

```bash
./vanav_convert --flip-yz zone.obj zone.bin
```

Applies Rx(180°) rotation (Y→-Y, Z→-Z) to OBJ geometry before voxelization.

### --revoxelize: Optimal Pathfinding

When used with `--flip-yz`, re-voxelizes the transformed navmesh surface in-process (inside `vanav_convert`) for optimal paths:

```bash
./vanav_convert --flip-yz --revoxelize zone.obj zone.bin
```

**Why This Matters:** Recast's voxelization is axis-sensitive—the portal topology changes when geometry orientation changes relative to the voxel grid. Re-voxelizing in the rotated frame ensures pathfinding uses the intended portal topology.

**Results:**
- Al'Taieu: 11 waypoints → 3 waypoints (3.7× improvement)
- Castle Oztroja: 36 components → 17 components, 64% file size reduction

See [RECAST_AXIS_SENSITIVITY.md](RECAST_AXIS_SENSITIVITY.md) for detailed technical analysis of why pre-rotation and post-rotation produce different results.

## Tests

```bash
cmake --build build --target vanav_tests
./build/vanav_tests
```

Requires `BUILD_UNIT_TESTS=ON`.
