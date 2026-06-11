#pragma once

#include "../generation/navmesh_generation_common.h"

#include <array>
#include <filesystem>
#include <vector>

class dtNavMesh;

// Extracts walkable navmesh polygons into an OBJ-style triangle mesh.
bool ExtractObjMeshFromNavMesh(const dtNavMesh* navMesh, ObjMesh& outMesh);

// Writes the extracted walkable navmesh surface as an OBJ file.
bool WriteNavMeshObj(const std::filesystem::path& outPath,
                     const dtNavMesh*             navMesh);

// Post-generation dead component pruning on a built dtNavMesh.
// Builds connectivity via Detour links, snaps anchors to nearest polys, and
// zeroes flags for components with no matched anchors.
DeadComponentPruneStats PruneDeadNavMeshComponents(
    const dtNavMesh*                          navMesh,
    const std::vector<std::array<float, 3>>& anchors,
    const float                               extents[3],
    int                                       minKeepPolys = 0);

// Variant for tiled generation: only prunes components that are safely inside
// the overall tileset bounds, preserving anything that touches the outer edge
// by edgeMargin world units.
DeadComponentPruneStats PruneDeadNavMeshComponentsSafeInterior(
    const dtNavMesh*                          navMesh,
    const std::vector<std::array<float, 3>>& anchors,
    const float                               extents[3],
    int                                       minKeepPolys,
    float                                     edgeMargin);

// Re-voxelizes an already-built navmesh by extracting its surface into an OBJ
// mesh and rebuilding the navmesh in-process (no external helper binary).
bool RevoxelizeNavMesh(const dtNavMesh* inputNavMesh,
                       const BuildConfig& cfg,
                       dtNavMesh** outNavMesh);
