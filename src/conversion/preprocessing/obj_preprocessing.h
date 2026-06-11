#pragma once

#include "../mesh_io.h"

#include <array>
#include <vector>

// ── Vertex welding ────────────────────────────────────────────────────────────

struct WeldStats {
    int originalVerts = 0;
    int finalVerts    = 0;
    int mergedVerts   = 0;  // originalVerts - finalVerts
};

// Merges vertices whose positions are within `tolerance` game units of each
// other by quantizing coordinates to a grid of that size. Rebuilds the index
// buffer in-place so all triangles reference the canonical vertex for each
// position bucket. The vertex array shrinks accordingly.
//
// A tolerance of 0.01 (1 cm) removes floating-point near-duplicates and
// sub-centimetre cracks introduced by FFXI's collision export without merging
// intentionally distinct geometry.
WeldStats WeldVertices(ObjMesh& mesh, float tolerance = 0.01f);

struct EdgeWeldStats {
    int originalVerts         = 0;
    int finalVerts            = 0;
    int mergedVerts           = 0;
    int collapsedEdges        = 0;
    int originalTris          = 0;
    int finalTris             = 0;
    int removedDegenerateTris = 0;
};

// Collapses short edges whose endpoint distance is <= `tolerance` by merging
// both vertices to a shared representative. This can bridge tiny cracks that
// remain after position-quantized vertex welding. Degenerate triangles created
// by merges are removed and the mesh is compacted.
//
// A tolerance of 0 disables this step.
EdgeWeldStats WeldShortEdges(ObjMesh& mesh, float tolerance = 0.0f);

// ── Coordinate transforms ────────────────────────────────────────────────────

// Applies Rx(180°) to every vertex in the mesh (y→-y, z→-z), converting
// between FFXI Y-down (Direct3D) and standard Y-up (Recast) coordinate spaces.
void TransformMeshRx180(ObjMesh& mesh);

// ── Winding normalization ─────────────────────────────────────────────────────

// Flips individual triangles whose XZ-plane normal component (Y in game space)
// is negative so that all triangles nominally face upward. Mixed source winding
// is common in extracted FFXI collision meshes.
// Returns the number of triangles that were flipped.
int NormalizeWinding(ObjMesh& mesh);

// ── Small component pruning ───────────────────────────────────────────────────

struct ComponentPruneStats {
    int totalComponents   = 0;
    int keptComponents    = 0;
    int prunedComponents  = 0;
    int keptTris          = 0;
    int prunedTris        = 0;
};

// Finds connected components in the triangle mesh using edge-sharing adjacency
// (after vertex positions are canonicalized by exact bit-match, so call
// WeldVertices first). Removes components with fewer than `minComponentTris`
// triangles. The largest component is always kept regardless of its size.
// Compacts the vertex and index arrays in-place.
ComponentPruneStats PruneSmallDisconnectedComponents(ObjMesh& mesh,
                                                     int minComponentTris);

// Removes disconnected triangle components that have no vertex within
// `snapRadius` of any position in `anchors`.  Intended to strip floating
// geometry islands (walls, ledges, etc.) that have neither zone-line
// boundaries nor NPCs on them, before Recast voxelizes the mesh.
// The largest component is always kept regardless of anchor coverage.
// Call WeldVertices before this so edge adjacency is consistent.
ComponentPruneStats PruneDeadDisconnectedComponents(
    ObjMesh&                                 mesh,
    const std::vector<std::array<float, 3>>& anchors,
    float                                    snapRadius);

// Variant of dead-component pruning for chunked/tiled workflows.
// A component is only eligible for pruning when its XZ bounds fit entirely
// within a single generation window of size windowSize. Components spanning
// multiple windows are preserved for a later global pass.
ComponentPruneStats PruneDeadDisconnectedComponentsWindowed(
    ObjMesh&                                 mesh,
    const std::vector<std::array<float, 3>>& anchors,
    float                                    snapRadius,
    float                                    windowSize,
    float                                    windowMargin);
