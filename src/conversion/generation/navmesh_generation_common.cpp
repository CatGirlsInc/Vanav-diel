#include "navmesh_generation_common.h"

#include <DetourNavMesh.h>

#include <algorithm>
#include <array>
#include <limits>
#include <unordered_map>
#include <vector>

namespace {

std::uint64_t MakePolyEdgeKey(unsigned int a, unsigned int b)
{
    if (a > b) std::swap(a, b);
    return (static_cast<std::uint64_t>(a) << 32) | static_cast<std::uint64_t>(b);
}

} // namespace

void ComputeMeshBounds(const ObjMesh& mesh, float pad, float bmin[3], float bmax[3])
{
    const float* verts = mesh.verts.data();
    const int nVerts = static_cast<int>(mesh.verts.size()) / 3;

    bmin[0] = std::numeric_limits<float>::max();
    bmin[1] = std::numeric_limits<float>::max();
    bmin[2] = std::numeric_limits<float>::max();
    bmax[0] = -std::numeric_limits<float>::max();
    bmax[1] = -std::numeric_limits<float>::max();
    bmax[2] = -std::numeric_limits<float>::max();

    for (int i = 0; i < nVerts; ++i) {
        bmin[0] = std::min(bmin[0], verts[i * 3 + 0]);
        bmin[1] = std::min(bmin[1], verts[i * 3 + 1]);
        bmin[2] = std::min(bmin[2], verts[i * 3 + 2]);
        bmax[0] = std::max(bmax[0], verts[i * 3 + 0]);
        bmax[1] = std::max(bmax[1], verts[i * 3 + 1]);
        bmax[2] = std::max(bmax[2], verts[i * 3 + 2]);
    }

    for (int i = 0; i < 3; ++i) {
        bmin[i] -= pad;
        bmax[i] += pad;
    }
}

NavComponentPruneStats PruneSmallNavPolyComponents(rcPolyMesh& pmesh,
                                                   int         minComponentPolys)
{
    NavComponentPruneStats stats{};
    if (minComponentPolys <= 0 || pmesh.npolys <= 0 || pmesh.nvp <= 0) {
        return stats;
    }

    std::vector<int> activePolys;
    activePolys.reserve(static_cast<std::size_t>(pmesh.npolys));
    for (int pi = 0; pi < pmesh.npolys; ++pi) {
        if (pmesh.areas[pi] != RC_NULL_AREA) activePolys.push_back(pi);
    }
    if (activePolys.empty()) return stats;

    std::unordered_map<std::uint64_t, std::vector<int>> edgeToPolys;
    edgeToPolys.reserve(activePolys.size() * 3u);

    for (const int pi : activePolys) {
        const unsigned short* poly = &pmesh.polys[pi * 2 * pmesh.nvp];
        int vertCount = 0;
        while (vertCount < pmesh.nvp && poly[vertCount] != RC_MESH_NULL_IDX) ++vertCount;
        if (vertCount < 3) continue;

        for (int vi = 0; vi < vertCount; ++vi) {
            const unsigned int a = poly[vi];
            const unsigned int b = poly[(vi + 1) % vertCount];
            edgeToPolys[MakePolyEdgeKey(a, b)].push_back(pi);
        }
    }

    std::vector<std::vector<int>> adjacency(static_cast<std::size_t>(pmesh.npolys));
    for (const auto& kv : edgeToPolys) {
        const std::vector<int>& polys = kv.second;
        if (polys.size() < 2) continue;
        for (std::size_t i = 0; i < polys.size(); ++i) {
            for (std::size_t j = i + 1; j < polys.size(); ++j) {
                adjacency[polys[i]].push_back(polys[j]);
                adjacency[polys[j]].push_back(polys[i]);
            }
        }
    }

    std::vector<char> visited(static_cast<std::size_t>(pmesh.npolys), 0);
    std::vector<std::vector<int>> components;

    for (const int start : activePolys) {
        if (visited[start]) continue;
        std::vector<int> component;
        component.push_back(start);
        visited[start] = 1;

        for (std::size_t cursor = 0; cursor < component.size(); ++cursor) {
            const int cur = component[cursor];
            for (const int nb : adjacency[cur]) {
                if (visited[nb]) continue;
                visited[nb] = 1;
                component.push_back(nb);
            }
        }

        components.push_back(std::move(component));
    }

    stats.totalComponents = static_cast<int>(components.size());
    if (components.empty()) return stats;

    int largestIdx = 0;
    int largestSz = 0;
    for (int i = 0; i < static_cast<int>(components.size()); ++i) {
        const int sz = static_cast<int>(components[i].size());
        if (sz > largestSz) {
            largestSz = sz;
            largestIdx = i;
        }
    }

    for (int i = 0; i < static_cast<int>(components.size()); ++i) {
        const int sz = static_cast<int>(components[i].size());
        const bool keep = (i == largestIdx) || (sz >= minComponentPolys);
        if (keep) {
            ++stats.keptComponents;
            stats.keptPolys += sz;
            continue;
        }

        ++stats.prunedComponents;
        stats.prunedPolys += sz;
        for (const int pi : components[i]) {
            pmesh.areas[pi] = RC_NULL_AREA;
        }
    }

    return stats;
}

std::vector<int> BuildNavComponentPruneThresholds(int baseline)
{
    std::vector<int> thresholds;
    thresholds.push_back(std::max(0, baseline));
    for (const int threshold : {24, 32, 48, 64, 96, 128}) {
        if (threshold > thresholds.back()) {
            thresholds.push_back(threshold);
        }
    }
    return thresholds;
}

DeadComponentPruneStats PruneDeadNavComponents(
    rcPolyMesh&                              pmesh,
    const std::vector<std::array<float, 3>>& anchors,
    float                                    snapRadius)
{
    DeadComponentPruneStats stats{};
    if (anchors.empty() || pmesh.npolys <= 0 || pmesh.nvp <= 0) {
        return stats;
    }

    // Collect active (non-null) polygon indices.
    std::vector<int> activePolys;
    activePolys.reserve(static_cast<std::size_t>(pmesh.npolys));
    for (int pi = 0; pi < pmesh.npolys; ++pi) {
        if (pmesh.areas[pi] != RC_NULL_AREA) activePolys.push_back(pi);
    }
    if (activePolys.empty()) return stats;

    // Build shared-edge adjacency (same method as PruneSmallNavPolyComponents).
    std::unordered_map<std::uint64_t, std::vector<int>> edgeToPolys;
    edgeToPolys.reserve(activePolys.size() * 3u);
    for (const int pi : activePolys) {
        const unsigned short* poly = &pmesh.polys[pi * 2 * pmesh.nvp];
        int vertCount = 0;
        while (vertCount < pmesh.nvp && poly[vertCount] != RC_MESH_NULL_IDX) ++vertCount;
        if (vertCount < 3) continue;
        for (int vi = 0; vi < vertCount; ++vi) {
            const unsigned int a = poly[vi];
            const unsigned int b = poly[(vi + 1) % vertCount];
            edgeToPolys[MakePolyEdgeKey(a, b)].push_back(pi);
        }
    }

    std::vector<std::vector<int>> adjacency(static_cast<std::size_t>(pmesh.npolys));
    for (const auto& kv : edgeToPolys) {
        const std::vector<int>& polys = kv.second;
        if (polys.size() < 2) continue;
        for (std::size_t i = 0; i < polys.size(); ++i) {
            for (std::size_t j = i + 1; j < polys.size(); ++j) {
                adjacency[polys[i]].push_back(polys[j]);
                adjacency[polys[j]].push_back(polys[i]);
            }
        }
    }

    // Flood-fill connected components.
    std::vector<char> visited(static_cast<std::size_t>(pmesh.npolys), 0);
    std::vector<std::vector<int>> components;
    for (const int start : activePolys) {
        if (visited[start]) continue;
        std::vector<int> component;
        component.push_back(start);
        visited[start] = 1;
        for (std::size_t cursor = 0; cursor < component.size(); ++cursor) {
            const int cur = component[cursor];
            for (const int nb : adjacency[cur]) {
                if (visited[nb]) continue;
                visited[nb] = 1;
                component.push_back(nb);
            }
        }
        components.push_back(std::move(component));
    }

    stats.totalComponents = static_cast<int>(components.size());
    if (components.empty()) return stats;

    // For each component, mark it alive if any polygon VERTEX is within
    // snapRadius of any anchor.  Checking vertices (rather than the centroid)
    // is more robust: zone-line positions land on or near polygon edges, so
    // at least one vertex of the containing polygon will be close, even for
    // large polygons where the centroid might be many units away.
    const float cs     = pmesh.cs;
    const float ch     = pmesh.ch;
    const float ox     = pmesh.bmin[0];
    const float oy     = pmesh.bmin[1];
    const float oz     = pmesh.bmin[2];
    const float snapSq = snapRadius * snapRadius;

    std::vector<bool> componentAlive(components.size(), false);

    for (std::size_t ci = 0; ci < components.size(); ++ci) {
        for (const int pi : components[ci]) {
            const unsigned short* poly = &pmesh.polys[pi * 2 * pmesh.nvp];
            int nv = 0;
            while (nv < pmesh.nvp && poly[nv] != RC_MESH_NULL_IDX) ++nv;

            for (int vi = 0; vi < nv; ++vi) {
                const unsigned short* v = &pmesh.verts[poly[vi] * 3];
                const float wx = ox + v[0] * cs;
                const float wy = oy + v[1] * ch;
                const float wz = oz + v[2] * cs;

                for (const auto& a : anchors) {
                    const float dx = a[0] - wx;
                    const float dy = a[1] - wy;
                    const float dz = a[2] - wz;
                    if (dx * dx + dy * dy + dz * dz <= snapSq) {
                        componentAlive[ci] = true;
                        break;
                    }
                }
                if (componentAlive[ci]) break;
            }
            if (componentAlive[ci]) break;
        }
    }

    // Always keep the largest component as a safety net: even if no anchor
    // was found near it (e.g. a zone with sparse anchor coverage), we never
    // want to prune the main walkable area.
    {
        std::size_t largestCi = 0;
        int largestSz = 0;
        for (std::size_t ci = 0; ci < components.size(); ++ci) {
            const int sz = static_cast<int>(components[ci].size());
            if (sz > largestSz) {
                largestSz = sz;
                largestCi = ci;
            }
        }
        componentAlive[largestCi] = true;
    }

    // Null-out polygons belonging to dead components.
    for (std::size_t ci = 0; ci < components.size(); ++ci) {
        const int sz = static_cast<int>(components[ci].size());
        if (componentAlive[ci]) {
            ++stats.keptComponents;
            stats.keptPolys += sz;
        } else {
            ++stats.prunedComponents;
            stats.prunedPolys += sz;
            for (const int pi : components[ci]) {
                pmesh.areas[pi] = RC_NULL_AREA;
            }
        }
    }

    return stats;
}

// ── TransformNavMeshRx180 ─────────────────────────────────────────────────────

bool TransformNavMeshRx180(dtNavMesh* navMesh)
{
    if (!navMesh) return false;

    // Only supported for monolithic (single-tile) navmeshes.
    int nonEmpty = 0;
    const int maxTiles = navMesh->getMaxTiles();
    const dtNavMesh* cNavMesh = navMesh;  // use const overload of getTile
    for (int ti = 0; ti < maxTiles; ++ti) {
        const dtMeshTile* t = cNavMesh->getTile(ti);
        if (t && t->header && t->dataSize > 0) ++nonEmpty;
    }
    if (nonEmpty > 1) return false;

    for (int ti = 0; ti < maxTiles; ++ti) {
        const dtMeshTile* ctile = cNavMesh->getTile(ti);
        if (!ctile || !ctile->header || ctile->dataSize <= 0) continue;
        dtMeshTile* tile = const_cast<dtMeshTile*>(ctile);

        // Save old bounds before modifying them (needed for BVH formula).
        const float old_bmin_y = tile->header->bmin[1];
        const float old_bmax_y = tile->header->bmax[1];
        const float old_bmin_z = tile->header->bmin[2];
        const float old_bmax_z = tile->header->bmax[2];

        // 1. Update tile header bounds: Rx(180°) negates Y and Z.
        //    Swap and negate so [bmin, bmax] ordering is preserved.
        tile->header->bmin[1] = -old_bmax_y;
        tile->header->bmax[1] = -old_bmin_y;
        tile->header->bmin[2] = -old_bmax_z;
        tile->header->bmax[2] = -old_bmin_z;

        // 2. Transform polygon vertices (world-space floats).
        for (int vi = 0; vi < tile->header->vertCount; ++vi) {
            tile->verts[vi * 3 + 1] = -tile->verts[vi * 3 + 1];
            tile->verts[vi * 3 + 2] = -tile->verts[vi * 3 + 2];
        }

        // 3. Transform detail vertices (world-space floats).
        for (int vi = 0; vi < tile->header->detailVertCount; ++vi) {
            tile->detailVerts[vi * 3 + 1] = -tile->detailVerts[vi * 3 + 1];
            tile->detailVerts[vi * 3 + 2] = -tile->detailVerts[vi * 3 + 2];
        }

        // 4. Transform off-mesh connection endpoints.
        for (int oi = 0; oi < tile->header->offMeshConCount; ++oi) {
            for (int ep = 0; ep < 2; ++ep) {
                tile->offMeshCons[oi].pos[ep * 3 + 1] = -tile->offMeshCons[oi].pos[ep * 3 + 1];
                tile->offMeshCons[oi].pos[ep * 3 + 2] = -tile->offMeshCons[oi].pos[ep * 3 + 2];
            }
        }

        // 5. Update BVH node quantized bounds.
        //
        //    bvQuantFactor = 1/cs; quantization: q = (world - bmin) * bvQuantFactor
        //    (same factor applies to all three axes, including Y, when detail
        //    meshes are present — which is always the case here).
        //
        //    After reflecting Y: new_q_y = total_y_q - old_q_y
        //    where total_y_q = (old_bmax_y - old_bmin_y) * bvQuantFactor.
        //    For a node [bmin_q, bmax_q]:
        //        new_bmin_q = total_q - old_bmax_q
        //        new_bmax_q = total_q - old_bmin_q
        if (tile->header->bvNodeCount > 0 && tile->bvTree) {
            const float qf = tile->header->bvQuantFactor;
            const auto total_y = static_cast<unsigned short>(
                static_cast<int>((old_bmax_y - old_bmin_y) * qf));
            const auto total_z = static_cast<unsigned short>(
                static_cast<int>((old_bmax_z - old_bmin_z) * qf));

            for (int bi = 0; bi < tile->header->bvNodeCount; ++bi) {
                dtBVNode& node = tile->bvTree[bi];
                const unsigned short oy0 = node.bmin[1];
                const unsigned short oy1 = node.bmax[1];
                const unsigned short oz0 = node.bmin[2];
                const unsigned short oz1 = node.bmax[2];
                node.bmin[1] = total_y - oy1;
                node.bmax[1] = total_y - oy0;
                node.bmin[2] = total_z - oz1;
                node.bmax[2] = total_z - oz0;
            }
        }
    }

    // 6. Update the navmesh grid origin so tile-lookup queries map correctly
    //    to the transformed Z range.  For monolithic meshes the first
    //    non-empty tile's new bmin is the right origin.
    dtNavMeshParams* params = const_cast<dtNavMeshParams*>(navMesh->getParams());
    for (int ti = 0; ti < maxTiles; ++ti) {
        const dtMeshTile* t = cNavMesh->getTile(ti);
        if (!t || !t->header || t->dataSize <= 0) continue;
        params->orig[1] = t->header->bmin[1];
        params->orig[2] = t->header->bmin[2];
        break;
    }

    return true;
}
