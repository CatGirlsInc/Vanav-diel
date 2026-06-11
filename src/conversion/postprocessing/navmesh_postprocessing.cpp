#include "navmesh_postprocessing.h"

#include "../generation/navmesh_generation_monolithic.h"
#include "../generation/navmesh_generation_tiled.h"

#include <DetourAlloc.h>
#include <DetourNavMesh.h>
#include <DetourNavMeshQuery.h>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <unordered_map>
#include <vector>

namespace {

std::uint64_t MakePolyEdgeKey(unsigned int a, unsigned int b)
{
    if (a > b) std::swap(a, b);
    return (static_cast<std::uint64_t>(a) << 32) | static_cast<std::uint64_t>(b);
}

struct QuantizedVertexKey {
    std::int32_t x;
    std::int32_t y;
    std::int32_t z;

    bool operator==(const QuantizedVertexKey& o) const
    {
        return x == o.x && y == o.y && z == o.z;
    }
};

struct QuantizedVertexKeyHash {
    std::size_t operator()(const QuantizedVertexKey& k) const
    {
        std::size_t h = 2166136261u;
        auto mix = [&](std::uint32_t v) {
            h ^= static_cast<std::size_t>(v);
            h *= 16777619u;
        };
        mix(static_cast<std::uint32_t>(k.x));
        mix(static_cast<std::uint32_t>(k.y));
        mix(static_cast<std::uint32_t>(k.z));
        return h;
    }
};

struct AnchorSnapChoice {
    bool      found = false;
    dtPolyRef ref   = 0;
    float     snapped[3] = {0.0f, 0.0f, 0.0f};
};

// Boundary/NPC anchors can sit slightly above floor level (or above stacked
// walkable layers). To reduce accidental ceiling selection, probe several
// vertical offsets and choose the lowest nearby snapped surface.
AnchorSnapChoice FindAnchorPolyPreferLowerSurface(dtNavMeshQuery*   query,
                                                  const dtQueryFilter& filter,
                                                  const float        anchor[3],
                                                  const float        extents[3])
{
    static constexpr float kProbeYOffset[] = {0.0f, -1.0f, -2.0f, -3.5f, 1.0f};
    const float maxHorizDistSq = extents[0] * extents[0] + extents[2] * extents[2];

    AnchorSnapChoice best;
    for (const float yOff : kProbeYOffset) {
        float probe[3] = {anchor[0], anchor[1] + yOff, anchor[2]};
        dtPolyRef ref = 0;
        float snapped[3] = {0.0f, 0.0f, 0.0f};
        if (dtStatusFailed(query->findNearestPoly(probe, extents, &filter, &ref, snapped))
                || ref == 0) {
            continue;
        }

        const float dx = snapped[0] - anchor[0];
        const float dz = snapped[2] - anchor[2];
        const float horizDistSq = dx * dx + dz * dz;
        if (horizDistSq > maxHorizDistSq) continue;

        if (!best.found || snapped[1] < best.snapped[1]) {
            best.found = true;
            best.ref = ref;
            best.snapped[0] = snapped[0];
            best.snapped[1] = snapped[1];
            best.snapped[2] = snapped[2];
        }
    }
    return best;
}

} // namespace

DeadComponentPruneStats PruneDeadNavMeshComponentsSafeInterior(
    const dtNavMesh*                          navMesh,
    const std::vector<std::array<float, 3>>& anchors,
    const float                               extents[3],
    int                                       minKeepPolys,
    float                                     edgeMargin);

bool ExtractObjMeshFromNavMesh(const dtNavMesh* navMesh, ObjMesh& outMesh)
{
    outMesh.verts.clear();
    outMesh.tris.clear();
    if (!navMesh) return false;

    std::unordered_map<QuantizedVertexKey, int, QuantizedVertexKeyHash> vmap;
    vmap.reserve(16384);

    auto addVertex = [&](const float* v) {
        constexpr float kScale = 100000.0f;
        const QuantizedVertexKey key{
            static_cast<std::int32_t>(std::llround(v[0] * kScale)),
            static_cast<std::int32_t>(std::llround(v[1] * kScale)),
            static_cast<std::int32_t>(std::llround(v[2] * kScale)),
        };
        const auto it = vmap.find(key);
        if (it != vmap.end()) return it->second;

        const int idx = static_cast<int>(outMesh.verts.size() / 3);
        outMesh.verts.push_back(v[0]);
        outMesh.verts.push_back(v[1]);
        outMesh.verts.push_back(v[2]);
        vmap.emplace(key, idx);
        return idx;
    };

    const int maxTiles = navMesh->getMaxTiles();
    for (int tileIndex = 0; tileIndex < maxTiles; ++tileIndex) {
        const dtMeshTile* tile = navMesh->getTile(tileIndex);
        if (!tile || !tile->header) continue;

        for (int polyIndex = 0; polyIndex < tile->header->polyCount; ++polyIndex) {
            const dtPoly* poly = &tile->polys[polyIndex];
            if (poly->flags == 0 ||
                poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION ||
                poly->vertCount < 3) {
                continue;
            }

            const unsigned int first = poly->verts[0];
            const int i0 = addVertex(&tile->verts[first * 3]);
            for (unsigned int i = 2; i < poly->vertCount; ++i) {
                const unsigned int b = poly->verts[i - 1];
                const unsigned int c = poly->verts[i];
                const int i1 = addVertex(&tile->verts[b * 3]);
                const int i2 = addVertex(&tile->verts[c * 3]);
                outMesh.tris.push_back(i0);
                outMesh.tris.push_back(i1);
                outMesh.tris.push_back(i2);
            }
        }
    }

    return !outMesh.tris.empty();
}

bool WriteNavMeshObj(const std::filesystem::path& outPath,
                     const dtNavMesh*             navMesh)
{
    ObjMesh mesh;
    if (!ExtractObjMeshFromNavMesh(navMesh, mesh)) return false;

    std::error_code ec;
    std::filesystem::create_directories(outPath.parent_path(), ec);

    std::ofstream out(outPath);
    if (!out) return false;

    out.setf(std::ios::fixed);
    out.precision(6);

    const int nVerts = static_cast<int>(mesh.verts.size() / 3);
    for (int i = 0; i < nVerts; ++i) {
        out << "v "
            << mesh.verts[i * 3 + 0] << ' '
            << mesh.verts[i * 3 + 1] << ' '
            << mesh.verts[i * 3 + 2] << '\n';
    }

    const int nTris = static_cast<int>(mesh.tris.size() / 3);
    for (int t = 0; t < nTris; ++t) {
        out << "f "
            << (mesh.tris[t * 3 + 0] + 1) << ' '
            << (mesh.tris[t * 3 + 1] + 1) << ' '
            << (mesh.tris[t * 3 + 2] + 1) << '\n';
    }
    return static_cast<bool>(out);
}

DeadComponentPruneStats PruneDeadNavMeshComponents(
    const dtNavMesh*                          navMesh,
    const std::vector<std::array<float, 3>>& anchors,
    const float                               extents[3],
    int                                       minKeepPolys)
{
    return PruneDeadNavMeshComponentsSafeInterior(navMesh, anchors, extents,
                                                  minKeepPolys, 0.0f);
}

DeadComponentPruneStats PruneDeadNavMeshComponentsSafeInterior(
    const dtNavMesh*                          navMesh,
    const std::vector<std::array<float, 3>>& anchors,
    const float                               extents[3],
    int                                       minKeepPolys,
    float                                     edgeMargin)
{
    DeadComponentPruneStats stats{};
    if (!navMesh || anchors.empty()) return stats;
    if (edgeMargin < 0.0f) edgeMargin = 0.0f;

    std::vector<dtPolyRef> allRefs;
    const int maxTiles = navMesh->getMaxTiles();
    float globalMinX = std::numeric_limits<float>::infinity();
    float globalMinZ = std::numeric_limits<float>::infinity();
    float globalMaxX = -std::numeric_limits<float>::infinity();
    float globalMaxZ = -std::numeric_limits<float>::infinity();
    for (int ti = 0; ti < maxTiles; ++ti) {
        const dtMeshTile* tile = navMesh->getTile(ti);
        if (!tile || !tile->header) continue;
        globalMinX = std::min(globalMinX, tile->header->bmin[0]);
        globalMinZ = std::min(globalMinZ, tile->header->bmin[2]);
        globalMaxX = std::max(globalMaxX, tile->header->bmax[0]);
        globalMaxZ = std::max(globalMaxZ, tile->header->bmax[2]);
        const dtPolyRef base = navMesh->getPolyRefBase(tile);
        for (int pi = 0; pi < tile->header->polyCount; ++pi) {
            const dtPoly* poly = &tile->polys[pi];
            if (poly->flags == 0 || poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION) continue;
            allRefs.push_back(base | static_cast<dtPolyRef>(pi));
        }
    }
    if (allRefs.empty()) return stats;

    std::unordered_map<dtPolyRef, int> polyToComp;
    polyToComp.reserve(allRefs.size() * 2);
    std::vector<int>       componentSizes;
    std::vector<dtPolyRef> bfsQueue;

    for (const dtPolyRef seed : allRefs) {
        if (polyToComp.count(seed)) continue;
        const int compId = static_cast<int>(componentSizes.size());
        int compSize = 0;

        bfsQueue.clear();
        bfsQueue.push_back(seed);
        polyToComp[seed] = compId;

        for (std::size_t qi = 0; qi < bfsQueue.size(); ++qi) {
            const dtPolyRef ref = bfsQueue[qi];
            ++compSize;
            const dtMeshTile* tile = nullptr;
            const dtPoly*     poly = nullptr;
            if (dtStatusFailed(navMesh->getTileAndPolyByRef(ref, &tile, &poly))) continue;
            for (unsigned int li = poly->firstLink; li != DT_NULL_LINK; li = tile->links[li].next) {
                const dtPolyRef nb = tile->links[li].ref;
                if (!nb || polyToComp.count(nb)) continue;
                polyToComp[nb] = compId;
                bfsQueue.push_back(nb);
            }
        }
        componentSizes.push_back(compSize);
    }

    stats.totalComponents = static_cast<int>(componentSizes.size());
    if (stats.totalComponents <= 1) {
        stats.keptComponents = stats.totalComponents;
        stats.keptPolys      = static_cast<int>(allRefs.size());
        return stats;
    }

    int largestComp = 0;
    for (int ci = 1; ci < static_cast<int>(componentSizes.size()); ++ci) {
        if (componentSizes[ci] > componentSizes[largestComp]) largestComp = ci;
    }

    std::vector<bool> compLive(static_cast<std::size_t>(componentSizes.size()), false);
    compLive[static_cast<std::size_t>(largestComp)] = true;
    if (minKeepPolys > 0) {
        for (int ci = 0; ci < static_cast<int>(componentSizes.size()); ++ci) {
            if (componentSizes[ci] >= minKeepPolys)
                compLive[static_cast<std::size_t>(ci)] = true;
        }
    }

    std::vector<float> compMinX(componentSizes.size(), std::numeric_limits<float>::infinity());
    std::vector<float> compMinZ(componentSizes.size(), std::numeric_limits<float>::infinity());
    std::vector<float> compMaxX(componentSizes.size(), -std::numeric_limits<float>::infinity());
    std::vector<float> compMaxZ(componentSizes.size(), -std::numeric_limits<float>::infinity());

    for (int ti = 0; ti < maxTiles; ++ti) {
        const dtMeshTile* tile = navMesh->getTile(ti);
        if (!tile || !tile->header) continue;
        const dtPolyRef base = navMesh->getPolyRefBase(tile);
        for (int pi = 0; pi < tile->header->polyCount; ++pi) {
            const dtPoly* poly = &tile->polys[pi];
            if (poly->flags == 0 || poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION) continue;
            const auto it = polyToComp.find(base | static_cast<dtPolyRef>(pi));
            if (it == polyToComp.end()) continue;
            const int ci = it->second;
            for (unsigned int vi = 0; vi < poly->vertCount; ++vi) {
                const float x = tile->verts[poly->verts[vi] * 3 + 0];
                const float z = tile->verts[poly->verts[vi] * 3 + 2];
                compMinX[ci] = std::min(compMinX[ci], x);
                compMinZ[ci] = std::min(compMinZ[ci], z);
                compMaxX[ci] = std::max(compMaxX[ci], x);
                compMaxZ[ci] = std::max(compMaxZ[ci], z);
            }
        }
    }

    dtNavMeshQuery* query = dtAllocNavMeshQuery();
    if (query) {
        if (dtStatusSucceed(query->init(navMesh, 2048))) {
            dtQueryFilter filter;
            for (const auto& a : anchors) {
                const AnchorSnapChoice snap = FindAnchorPolyPreferLowerSurface(
                    query, filter, a.data(), extents);
                if (snap.found && snap.ref) {
                    const auto it = polyToComp.find(snap.ref);
                    if (it != polyToComp.end()) {
                        compLive[static_cast<std::size_t>(it->second)] = true;
                    }
                }
            }
        }
        dtFreeNavMeshQuery(query);
    }

    if (edgeMargin > 0.0f && std::isfinite(globalMinX) && std::isfinite(globalMinZ)) {
        for (std::size_t ci = 0; ci < componentSizes.size(); ++ci) {
            if (compLive[ci]) continue;
            const bool touchesEdge =
                (compMinX[ci] <= globalMinX + edgeMargin) ||
                (compMaxX[ci] >= globalMaxX - edgeMargin) ||
                (compMinZ[ci] <= globalMinZ + edgeMargin) ||
                (compMaxZ[ci] >= globalMaxZ - edgeMargin);
            if (touchesEdge) {
                compLive[ci] = true;
            }
        }
    }

    for (int ti = 0; ti < maxTiles; ++ti) {
        const dtMeshTile* ctile = navMesh->getTile(ti);
        if (!ctile || !ctile->header) continue;
        dtMeshTile* tile = const_cast<dtMeshTile*>(ctile);
        const dtPolyRef base = navMesh->getPolyRefBase(ctile);
        for (int pi = 0; pi < tile->header->polyCount; ++pi) {
            dtPoly* poly = &tile->polys[pi];
            if (poly->flags == 0 || poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION) continue;
            const auto it = polyToComp.find(base | static_cast<dtPolyRef>(pi));
            if (it == polyToComp.end()) continue;
            if (!compLive[static_cast<std::size_t>(it->second)]) {
                poly->flags = 0;
            }
        }
    }

    for (int ci = 0; ci < static_cast<int>(componentSizes.size()); ++ci) {
        if (compLive[static_cast<std::size_t>(ci)]) {
            ++stats.keptComponents;
            stats.keptPolys += componentSizes[ci];
        } else {
            ++stats.prunedComponents;
            stats.prunedPolys += componentSizes[ci];
        }
    }

    return stats;
}

bool RevoxelizeNavMesh(const dtNavMesh* inputNavMesh,
                       const BuildConfig& cfg,
                       dtNavMesh** outNavMesh)
{
    if (!inputNavMesh || !outNavMesh) return false;
    *outNavMesh = nullptr;

    ObjMesh mesh;
    if (!ExtractObjMeshFromNavMesh(inputNavMesh, mesh)) return false;

    BuildConfig revoxCfg = cfg;
    revoxCfg.flipYZ = false;
    revoxCfg.revoxelize = false;
    revoxCfg.skipWindingNormalize = true;
    revoxCfg.weldTolerance = 0.0f;
    revoxCfg.edgeWeldTolerance = 0.0f;
    revoxCfg.minComponentTris = 0;
    revoxCfg.pruneDeadComponents = false;

    dtNavMesh* navMesh = nullptr;
    const float fallbackSizes[] = {revoxCfg.cs, 0.45f, 0.50f, 0.55f, 0.60f};

    for (const float cs : fallbackSizes) {
        const auto pruneThresholds =
            BuildNavComponentPruneThresholds(revoxCfg.minNavComponentPolys);

        for (const int minPolys : pruneThresholds) {
            if (GenerateMonolithicNavMesh(mesh, revoxCfg, cs, minPolys, &navMesh)) {
                break;
            }
        }
        if (navMesh) break;

        if (cs == revoxCfg.cs) {
            const int tileSizeSeq[2] = {revoxCfg.tileSizeCells, 128};
            const int nTileSizes = (revoxCfg.tileSizeCells == 128) ? 1 : 2;
            for (int ti = 0; ti < nTileSizes; ++ti) {
                BuildConfig tiledCfg = revoxCfg;
                tiledCfg.tileSizeCells = tileSizeSeq[ti];
                if (GenerateTiledNavMesh(mesh, tiledCfg, cs,
                                         revoxCfg.minNavComponentPolys, &navMesh)) {
                    break;
                }
            }
            if (navMesh) break;
        }
    }

    if (!navMesh) return false;
    *outNavMesh = navMesh;
    return true;
}
