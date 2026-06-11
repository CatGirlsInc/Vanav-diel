#pragma once

#include "../mesh_io.h"

#include <Recast.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

struct BuildConfig {
    float cs          = 0.40f;
    float ch          = 0.20f;
    float agentHeight = 1.80f;
    float agentRadius = 0.20f;
    float agentClimb  = 0.50f;
    float slopeAngle  = 46.0f;

    int   regionMinSize      = 8;
    int   regionMergeSize    = 20;
    float edgeMaxLen         = 12.0f;
    float edgeMaxError       = 1.3f;
    int   vertsPerPoly       = 6;
    float detailSampleDist   = 6.0f;
    float detailSampleMaxErr = 1.0f;

    float weldTolerance     = 0.0f;
    float edgeWeldTolerance = 0.0f;
    int   minComponentTris  = 0;
    int   minNavComponentPolys = 0;

    // When true (default), apply Rx(180°) (y→−y, z→−z) to the OBJ geometry
    // BEFORE voxelization, converting from FFXI Y-down (Direct3D) to standard
    // Y-up (Recast) space.  NormalizeWinding runs once on the transformed
    // geometry.  Disable with --no-flip-yz when the OBJ is already in Y-up space.
    // Zone-line anchor positions from _connections.json are also transformed.
    bool flipYZ = true;

    // When true, skip the NormalizeWinding step.  Set automatically on the
    // revoxelize second pass, whose input OBJ (extracted from the first-pass
    // navmesh) already has consistent Y-up winding from Recast.
    bool skipWindingNormalize = false;

    // When true with flipYZ enabled, extract the navmesh vertices to a temp OBJ,
    // then re-voxelize that OBJ (without flipYZ, without winding normalization)
    // to produce a cleaner final navmesh.
    bool revoxelize = false;

    // Optional: when set, conversion writes intermediate geometry artifacts
    // (pre-Recast OBJ and selected navmesh-extracted OBJs) to this directory.
    std::filesystem::path debugDumpDir;

    int tileSizeCells   = 64;
    int maxTiles        = 4096;
    int maxPolysPerTile = 4096;
    // When true, do not increase cell size via monolithic fallback ladder.
    // This keeps tunnel detail by enforcing the requested cs, but conversion
    // may fail if that cs cannot produce an acceptable mesh.
    bool lockCellSize = false;

    // ─── Dead component pruning ──────────────────────────────────────────────
    // When enabled, navmesh components (connected polygon islands) that have no
    // anchor position within deadPruneSnapRadius are removed.  Anchors are
    // zone-line boundary positions (from_pos in _connections.json) and,
    // optionally, NPC positions from npcDbPath.
    bool  pruneDeadComponents  = false;
    float deadPruneSnapRadius  = 10.0f;  // max 3-D distance: anchor → poly centroid
    int   deadPruneMinKeepPolys = 200;   // components with ≥ this many polys are always kept
    std::filesystem::path               npcDbPath;         // optional: zone_graph.db for NPC anchors
    std::vector<std::array<float, 3>>   deadPruneAnchors;  // populated before generation in ConvertFile

    // Pre-loaded NPC anchor positions keyed by zone canon name (= OBJ filename
    // stem, e.g. "abyssea_uleguerand").  Loaded once by main() before any worker
    // thread starts so that no thread ever opens the SQLite DB concurrently.
    // When set, ConvertFile uses this instead of opening the DB per-zone.
    std::shared_ptr<const std::unordered_map<
        std::string, std::vector<std::array<float, 3>>>> allNpcAnchors;
};

struct NavComponentPruneStats {
    int totalComponents  = 0;
    int keptComponents   = 0;
    int prunedComponents = 0;
    int keptPolys        = 0;
    int prunedPolys      = 0;
};

struct DeadComponentPruneStats {
    int totalComponents  = 0;
    int keptComponents   = 0;
    int prunedComponents = 0;
    int keptPolys        = 0;
    int prunedPolys      = 0;
};

void ComputeMeshBounds(const ObjMesh& mesh, float pad, float bmin[3], float bmax[3]);

NavComponentPruneStats PruneSmallNavPolyComponents(rcPolyMesh& pmesh,
                                                   int         minComponentPolys);

// Removes navmesh components (connected polygon islands in the rcPolyMesh) that
// have no anchor position within snapRadius.  Intended to discard unreachable
// dead islands that contain neither zone-line boundary points nor NPC positions.
// Polys in pruned components are set to RC_NULL_AREA.
DeadComponentPruneStats PruneDeadNavComponents(
    rcPolyMesh&                              pmesh,
    const std::vector<std::array<float, 3>>& anchors,
    float                                    snapRadius);

std::vector<int> BuildNavComponentPruneThresholds(int baseline);

// Applies an X-axis 180° rotation (y → −y, z → −z) to all tile vertex data,
// detail vertices, off-mesh connection positions, tile header bounds, and BVH
// node quantized bounds.  Also updates the navmesh grid origin.
//
// Converts a navmesh built in FFXI-native (Y-down) unrotated coordinates to
// standard Y-up (rotated) coordinates, preserving correct handedness without
// feeding Recast the problematic rotated geometry.
//
// Only supported for monolithic (single-tile) navmeshes.  Returns false and
// leaves the mesh unchanged if more than one non-empty tile is found.
bool TransformNavMeshRx180(dtNavMesh* navMesh);
