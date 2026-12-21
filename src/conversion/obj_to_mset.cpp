// obj_to_mset.cpp
// Converts FFXI collision .obj files to Recast/Detour navigation mesh binary
// files (.bin) in the MSET format consumed by FFXIPathfinding.
//
// Preprocessing pipeline applied before Recast voxelization:
//   1. TransformMeshRx180  -- rotate into Y-up (optional; default on)
//   2. NormalizeWinding    -- optionally flip triangles to face upward
//   3. WeldVertices        -- merge near-coincident vertices within tolerance
//   4. WeldShortEdges      -- collapse tiny residual seam edges (optional)
//   5. PruneSmallComponents -- remove small disconnected islands (if enabled)
// Post-generation:
//   6. PruneDeadNavMeshComponents -- remove navmesh islands with no NPC/zone-line anchor

#include "mesh_io.h"
#include "generation/navmesh_generation_common.h"
#include "generation/navmesh_generation_monolithic.h"
#include "generation/navmesh_generation_tiled.h"
#include "preprocessing/obj_preprocessing.h"
#include "postprocessing/navmesh_postprocessing.h"
#include "obj_to_mset_cli.h"
#include "debugging/navmesh_debug_common.h"
#include "json/connection_metadata.h"

#include <DetourAlloc.h>
#include <DetourNavMesh.h>

#include <atomic>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// ─── Dead component anchor loading ──────────────────────────────────────────

// Reads zone-line boundary positions (from_pos) from the _connections.json
// file adjacent to the source OBJ.  These serve as anchor positions that mark
// navmesh components as reachable.  When flipYZ is true the coordinates are
// transformed with Rx(180°) (y→−y, z→−z) so they match the flipped navmesh.
static std::vector<std::array<float, 3>>
LoadZoneLineAnchors(const std::filesystem::path& objPath, bool flipYZ)
{
    std::vector<std::array<float, 3>> anchors;
    const auto jsonPath =
        objPath.parent_path() / (objPath.stem().string() + "_connections.json");
    std::error_code ec;
    if (!std::filesystem::exists(jsonPath, ec)) return anchors;

    vanav::json::ZoneConnectionData metadata;
    if (!vanav::json::LoadZoneConnectionMetadata(jsonPath, &metadata)) {
        return anchors;
    }
    for (const auto& connection : metadata.connections) {
        anchors.push_back(connection.from);
    }
    if (flipYZ) {
        for (auto& a : anchors) {
            a[1] = -a[1];
            a[2] = -a[2];
        }
    }
    return anchors;
}

#ifdef VANAV_CONVERT_HAS_SQLITE

// SQLite forward declarations (read-only usage; mirrors the pattern in world_route.cpp).
extern "C" {
struct sqlite3;
struct sqlite3_stmt;
int sqlite3_open_v2(const char* filename, sqlite3** db, int flags, const char* zVfs);
int sqlite3_close(sqlite3* db);
int sqlite3_prepare_v2(sqlite3* db, const char* zSql, int nByte, sqlite3_stmt** ppStmt, const char** pzTail);
int sqlite3_bind_int(sqlite3_stmt* pStmt, int col, int val);
int sqlite3_bind_text(sqlite3_stmt* pStmt, int col, const char* val, int n, void(*destructor)(void*));
int sqlite3_step(sqlite3_stmt* pStmt);
int sqlite3_finalize(sqlite3_stmt* pStmt);
const char* sqlite3_errmsg(sqlite3* db);
double sqlite3_column_double(sqlite3_stmt* pStmt, int iCol);
int    sqlite3_column_int(sqlite3_stmt* pStmt, int iCol);
const unsigned char* sqlite3_column_text(sqlite3_stmt* pStmt, int iCol);
}

static constexpr int kSqlOk       = 0;
static constexpr int kSqlRow      = 100;
static constexpr int kSqlDone     = 101;
static constexpr int kSqlReadonly = 0x00000001;

// Loads all NPC positions from the DB in one JOIN query, keyed by the zone's
// canon name (= OBJ filename stem, e.g. "abyssea_uleguerand").
// Called once from main() so that no worker thread ever opens the DB.
static std::shared_ptr<const std::unordered_map<std::string, std::vector<std::array<float, 3>>>>
LoadAllNpcAnchorsByCanon(const std::filesystem::path& dbPath)
{
    auto map = std::make_shared<std::unordered_map<std::string, std::vector<std::array<float, 3>>>>();
    if (dbPath.empty()) return map;

    sqlite3* db = nullptr;
    if (sqlite3_open_v2(dbPath.string().c_str(), &db, kSqlReadonly, nullptr) != kSqlOk) {
        std::cerr << "[npc-db] failed to open " << dbPath << ": "
                  << (db ? sqlite3_errmsg(db) : "allocation failed") << '\n';
        if (db) sqlite3_close(db);
        return nullptr;
    }

    sqlite3_stmt* stmt = nullptr;
    const char* sql =
        "SELECT z.canon, n.pos_x, n.pos_y, n.pos_z "
        "FROM npcs n JOIN zones z ON n.zone_id = z.zone_id;";
    if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) != kSqlOk) {
        std::cerr << "[npc-db] failed to read NPC anchors: " << sqlite3_errmsg(db) << '\n';
        sqlite3_close(db);
        return nullptr;
    }
    int step = 0;
    while ((step = sqlite3_step(stmt)) == kSqlRow) {
        const auto* canon = sqlite3_column_text(stmt, 0);
        if (!canon) continue;
        const std::array<float, 3> p = {
            static_cast<float>(sqlite3_column_double(stmt, 1)),
            static_cast<float>(sqlite3_column_double(stmt, 2)),
            static_cast<float>(sqlite3_column_double(stmt, 3)),
        };
        (*map)[reinterpret_cast<const char*>(canon)].push_back(p);
    }
    if (step != kSqlDone) {
        std::cerr << "[npc-db] failed while reading NPC anchors: " << sqlite3_errmsg(db) << '\n';
        sqlite3_finalize(stmt);
        sqlite3_close(db);
        return nullptr;
    }
    sqlite3_finalize(stmt);
    sqlite3_close(db);
    return map;
}

#endif // VANAV_CONVERT_HAS_SQLITE

// ---- Zone transition metadata ----------------------------------------------

static void LogZoneTransitionSource(const std::filesystem::path& objPath)
{
    const auto connPath = objPath.parent_path() /
                          (objPath.stem().string() + "_connections.json");
    std::error_code ec;
    if (std::filesystem::exists(connPath, ec)) {
        std::cerr << "  [found] " << connPath.filename().string()
                  << " (zone transition metadata source)\n";
    }
}

static bool WriteObjMesh(const std::filesystem::path& outPath, const ObjMesh& mesh)
{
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

static void DumpObjStage(const BuildConfig& cfg,
                         const std::filesystem::path& objPath,
                         const char* stage,
                         const ObjMesh& mesh)
{
    if (cfg.debugDumpDir.empty()) return;
    const std::filesystem::path outPath =
        cfg.debugDumpDir / (objPath.stem().string() + "__" + stage + ".obj");
    if (WriteObjMesh(outPath, mesh)) {
        std::cerr << "  [debug dump] wrote " << outPath << "\n";
    } else {
        std::cerr << "  [debug dump] failed to write " << outPath << "\n";
    }
}

static void DumpNavStage(const BuildConfig& cfg,
                         const std::filesystem::path& objPath,
                         const char* stage,
                         const dtNavMesh* navMesh)
{
    if (cfg.debugDumpDir.empty() || !navMesh) return;

    const std::filesystem::path outPath =
        cfg.debugDumpDir / (objPath.stem().string() + "__" + stage + ".obj");

    if (WriteNavMeshObj(outPath, navMesh)) {
        std::cerr << "  [debug dump] wrote " << outPath << "\n";
    } else {
        std::cerr << "  [debug dump] failed to write " << outPath << "\n";
    }
}

static int CountActiveNavPolys(const dtNavMesh* navMesh)
{
    if (!navMesh) return 0;
    int polys = 0;
    const int maxTiles = navMesh->getMaxTiles();
    for (int ti = 0; ti < maxTiles; ++ti) {
        const dtMeshTile* tile = navMesh->getTile(ti);
        if (!tile || !tile->header) continue;
        for (int pi = 0; pi < tile->header->polyCount; ++pi) {
            const dtPoly* poly = &tile->polys[pi];
            if (poly->flags == 0 || poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION) continue;
            ++polys;
        }
    }
    return polys;
}

static int ComputeAdaptiveDeadPruneMinKeepPolys(int totalPolys, int baseMinKeepPolys)
{
    // Large tiled maps can naturally fragment. Keep a small percentage of
    // medium components to avoid tile-shaped voids while still dropping noise.
    const int adaptiveBySize = std::max(0, totalPolys / 200); // 0.5%
    return std::max(baseMinKeepPolys, adaptiveBySize);
}

// ---- Single-file conversion ------------------------------------------------

static bool ConvertFile(const std::filesystem::path& objPath,
                        const std::filesystem::path& binPath,
                        BuildConfig                   cfg)   // by value: we may populate deadPruneAnchors
{
    // Load anchor positions for dead component pruning before generation so they
    // are available to both monolithic and tiled generation paths.
    if (cfg.pruneDeadComponents) {
        cfg.deadPruneAnchors = LoadZoneLineAnchors(objPath, cfg.flipYZ);
#ifdef VANAV_CONVERT_HAS_SQLITE
        // NPC anchors were pre-loaded from the DB in main() into cfg.allNpcAnchors
        // to avoid concurrent SQLite opens in batch mode.  Look up by canon name.
        if (cfg.allNpcAnchors) {
            const auto it = cfg.allNpcAnchors->find(objPath.stem().string());
            if (it != cfg.allNpcAnchors->end()) {
                cfg.deadPruneAnchors.insert(
                    cfg.deadPruneAnchors.end(),
                    it->second.begin(), it->second.end());
            }
        }
#endif
        if (cfg.deadPruneAnchors.empty()) {
            std::cerr << "  [dead prune] no anchors found for "
                      << objPath.filename().string()
                      << " – skipping dead component pruning\n";
            cfg.pruneDeadComponents = false;
        } else {
            std::cerr << "  [dead prune] loaded " << cfg.deadPruneAnchors.size()
                      << " anchor position(s)\n";
        }
    }
    ObjMesh mesh;
    if (!LoadObj(objPath, mesh)) return false;

    // 1. Apply Rx(180°) to OBJ geometry so Recast works in Y-up space from
    //    the start.
    if (cfg.flipYZ) {
        TransformMeshRx180(mesh);
        std::cerr << "  [flip-yz] applied Rx(180°) (y→-y, z→-z) to OBJ geometry\n";
    }

    // 2. Normalize winding (single pass, in the same coordinate space Recast sees)
    if (cfg.normalizeWinding) {
        const int flipped = NormalizeWinding(mesh);
        if (flipped) {
            std::cerr << "  [winding] flipped " << flipped << " triangles\n";
        }
    }

    // 3. Weld near-coincident vertices
    const WeldStats weldStats = WeldVertices(mesh, cfg.weldTolerance);
    if (weldStats.mergedVerts > 0) {
        std::cerr << "  [weld] " << weldStats.originalVerts << " -> "
                  << weldStats.finalVerts << " verts ("
                  << weldStats.mergedVerts << " merged, tol="
                  << cfg.weldTolerance << ")\n";
    }

    // 4. Collapse very short edges (optional)
    if (cfg.edgeWeldTolerance > 0.0f) {
        const EdgeWeldStats edgeStats = WeldShortEdges(mesh, cfg.edgeWeldTolerance);
        std::cerr << "  [edge weld] " << edgeStats.originalVerts << " -> "
                  << edgeStats.finalVerts << " verts, "
                  << edgeStats.originalTris << " -> " << edgeStats.finalTris
                  << " tris (collapsedEdges=" << edgeStats.collapsedEdges
                  << ", removedDegenerateTris=" << edgeStats.removedDegenerateTris
                  << ", tol=" << cfg.edgeWeldTolerance << ")\n";
    }

    // 5. Prune small disconnected components (optional)
    if (cfg.minComponentTris > 0) {
        const ComponentPruneStats ps =
            PruneSmallDisconnectedComponents(mesh, cfg.minComponentTris);
        std::cerr << "  [component prune] kept " << ps.keptTris
                  << " tris across " << ps.keptComponents << "/"
                  << ps.totalComponents << " components"
                  << " (min=" << cfg.minComponentTris
                  << ", pruned=" << ps.prunedTris << " tris in "
                  << ps.prunedComponents << " components)\n";
        if (mesh.tris.empty()) {
            std::cerr << "All triangles pruned\n";
            return false;
        }
    }

    DumpObjStage(cfg, objPath, "pre_recast", mesh);

    dtNavMesh* navMesh = nullptr;
    float usedCellSize = cfg.cs;
    bool usedTiledFallback = false;

    const auto fallbackSizes = BuildCellSizeCandidates(cfg.cs, cfg.lockCellSize);

    for (const float cs : fallbackSizes) {
        if (GenerateMonolithicNavMesh(mesh, cfg, cs, cfg.minNavComponentPolys, &navMesh)) {
            usedCellSize = cs;
        }
        if (navMesh) break;

        // First-attempt fallback: keep requested cs and try tiled generation
        // before increasing cs.  Attempt tile sizes in order: cfg.tileSizeCells
        // (default 64), then 128 (if different).
        if (cs == cfg.cs) {
            const int tileSizeSeq[2] = {cfg.tileSizeCells, 128};
            const int nTileSizes = (cfg.tileSizeCells == 128) ? 1 : 2;
            for (int ti = 0; ti < nTileSizes; ++ti) {
                BuildConfig tiledCfg = cfg;
                tiledCfg.tileSizeCells = tileSizeSeq[ti];
                std::cerr << "  [fallback] trying tiled generation at cs=" << cs
                          << " tileSize=" << tileSizeSeq[ti] << "\n";
                if (GenerateTiledNavMesh(mesh, tiledCfg, cs, cfg.minNavComponentPolys, &navMesh)) {
                    cfg.tileSizeCells = tileSizeSeq[ti];  // record which size succeeded
                    usedCellSize = cs;
                    usedTiledFallback = true;
                }
                if (navMesh) break;
            }
            if (navMesh) break;
        }
    }

    if (!navMesh) return false;

    if (usedTiledFallback) {
        std::cerr << "  [fallback] used tiled generation (tileSize=" << cfg.tileSizeCells << ")\n";
    }
    if (usedCellSize != cfg.cs) {
        std::cerr << "  [fallback] used cs=" << usedCellSize
                  << " (instead of " << cfg.cs << ")\n";
    }
    LogZoneTransitionSource(objPath);

    // Zone-exit connectivity diagnostic: check that all zone-line exits land on
    // the same navmesh component.  Runs unconditionally when a
    // _connections.json exists so that broken connectivity surfaces in the
    // conversion log even without --prune-dead-components.
    {
        const auto zoneAnchors = LoadZoneLineAnchors(objPath, cfg.flipYZ);
        if (!zoneAnchors.empty()) {
            static constexpr float kExtents[3] = {10.0f, 25.0f, 10.0f};
            const debugnav::ConnectivityIndex connectivity =
                debugnav::BuildConnectivityIndex(navMesh);

            std::unordered_set<int> seenComponents;
            bool anyMissing = false;
            for (const auto& anchor : zoneAnchors) {
                const debugnav::PointComponentLabel lbl =
                    debugnav::LabelPointOnNavMesh(navMesh, connectivity,
                                                  anchor.data(), kExtents);
                if (lbl.onMesh) {
                    seenComponents.insert(lbl.componentId);
                } else {
                    anyMissing = true;
                    std::cerr << "  [zone-conn] WARN: exit at ("
                              << anchor[0] << ", " << anchor[1] << ", " << anchor[2]
                              << ") not found on navmesh\n";
                }
            }
            if (!anyMissing && seenComponents.size() == 1) {
                std::cerr << "  [zone-conn] OK: all " << zoneAnchors.size()
                          << " exits on component " << *seenComponents.begin() << "\n";
            } else {
                std::cerr << "  [zone-conn] WARN: " << zoneAnchors.size()
                          << " exits span " << seenComponents.size() << " components";
                if (anyMissing) std::cerr << " (some exits not on navmesh)";
                std::cerr << "\n";
            }
        }
    }

    DumpNavStage(cfg, objPath, "post_transform_before_revoxelize", navMesh);

    // If revoxelize is enabled, re-voxelize in the rotated frame
    if (cfg.flipYZ && cfg.revoxelize) {
        std::cerr << "  [revoxelize] warning: lossy second pass may shrink walkable areas "
                     "and change heights or connectivity\n";
        std::cerr << "  [revoxelize] extracting navmesh surface and re-voxelizing in-process...\n";
        dtNavMesh* revoxed = nullptr;
        if (!RevoxelizeNavMesh(navMesh, cfg, &revoxed) || !revoxed) {
            std::cerr << "  [revoxelize] failed\n";
            dtFreeNavMesh(navMesh);
            return false;
        }
        dtFreeNavMesh(navMesh);
        navMesh = revoxed;
        DumpNavStage(cfg, objPath, "post_revoxelize", navMesh);
    }

    // Post-generation dead component pruning: build Detour connectivity index,
    // snap each anchor to the nearest poly, and zero poly->flags for components
    // that have neither a zone-line boundary nor an NPC nearby.
    // Anchors were pre-transformed by LoadZoneLineAnchors to match the
    // (possibly flipped) navmesh coordinate space.
    if (cfg.pruneDeadComponents && !cfg.deadPruneAnchors.empty()) {
        const float r = cfg.deadPruneSnapRadius;
        const float extents[3] = {r, r * 3.0f, r};
        const int totalPolys = CountActiveNavPolys(navMesh);
        const int minKeepPolys = ComputeAdaptiveDeadPruneMinKeepPolys(
            totalPolys, cfg.deadPruneMinKeepPolys);
        const DeadComponentPruneStats dps =
            PruneDeadNavMeshComponents(navMesh, cfg.deadPruneAnchors, extents,
                                       minKeepPolys);
        if (dps.totalComponents > 0) {
            std::cerr << "  [dead navmesh prune] kept " << dps.keptPolys
                      << " polys across " << dps.keptComponents << "/"
                      << dps.totalComponents << " components"
                      << " (pruned=" << dps.prunedPolys << " polys in "
                      << dps.prunedComponents << " components"
                      << ", snapRadius=" << r
                      << ", minKeepPolys=" << minKeepPolys << ")\n";
        }
    }

    const bool ok = WriteMset(binPath, navMesh);
    DumpNavStage(cfg, objPath, "final", navMesh);
    dtFreeNavMesh(navMesh);
    return ok;
}

// ---- CLI -------------------------------------------------------------------

static void PrintUsage(const char* exe)
{
    std::cout
        << "Usage:\n"
        << "  " << exe << " <input.obj> <output.bin> [options]\n"
        << "  " << exe << " --batch <obj_dir> <out_dir> [options]\n\n"
        << "Examples:\n"
        << "  " << exe << " ./OBJs/la_theine_plateau.obj ./MSETs/la_theine_plateau.bin\n"
        << "  " << exe << " --batch ./OBJs ./MSETs\n\n"
        << "Options:\n"
        << "  --preset <name>         Apply named conversion settings:\n"
        << "                          minimal : only Recast params +\n"
        << "                                    optional flip-yz (no weld/prune)\n"
        << "                          quality : weld 0.1, edge-weld 0.1\n"
        << "  --cs <f>                Voxel cell size             (default 0.40)\n"
        << "  --ch <f>                Voxel cell height           (default 0.20)\n"
        << "  --height <f>            Agent height                (default 1.80)\n"
        << "  --radius <f>            Agent radius                (default 0.20)\n"
        << "  --climb <f>             Agent max climb             (default 0.50)\n"
        << "  --slope <f>             Max walkable slope deg      (default 46.0)\n"
        << "  --region-min-size <n>   Min region area threshold    (default 8)\n"
        << "  --region-merge-size <n> Merge region area threshold  (default 20)\n"
        << "  --edge-max-len <f>      Max contour edge length      (default 12.0)\n"
        << "  --edge-max-error <f>    Contour simplification error (default 1.3)\n"
        << "  --verts-per-poly <n>    Max verts per poly [3..6]    (default 6)\n"
        << "  --detail-sample-dist <f> Detail sample distance mul  (default 6.0)\n"
        << "  --detail-sample-max-error <f>\n"
        << "                          Detail sample max error mul   (default 1.0)\n"
        << "  --weld-tolerance <f>    Vertex weld distance        (default 0, off)\n"
        << "  --edge-weld-tolerance <f>\n"
        << "                          Collapse short mesh edges     (default 0, off)\n"
        << "  --min-component-tris <n>\n"
        << "                          Remove disconnected components smaller\n"
        << "                          than n triangles            (default 0, off)\n"
        << "  --min-nav-component-polys <n>\n"
        << "                          Remove disconnected navmesh components\n"
        << "                          smaller than n polys        (default 0, off)\n"
        << "  --tile-size-cells <n>   First tile size tried for tiled fallback\n"
        << "                          (default 64); 128 is tried next if this\n"
        << "                          fails, unless this is already 128       \n"
        << "  --max-tiles <n>         Reserved for future tuning    (default 4096)\n"
        << "  --max-polys-per-tile <n>\n"
        << "                          Tiled fallback max polys/tile (default 4096)\n"
        << "  --lock-cs               Keep requested --cs only; disable automatic\n"
        << "                          cell-size fallback ladder (0.45/0.50/...)\n"
        << "  --prune-dead-components Remove navmesh components that have no zone-\n"
        << "                          line boundary or NPC anchor nearby (default off)\n"
        << "  --prune-unanchored-components\n"
        << "                          Alias for --prune-dead-components. Also\n"
        << "                          auto-uses ./zone_graph.db for NPC anchors\n"
        << "                          when present and --npc-db is not set.\n"
        << "  --dead-prune-snap-radius <f>\n"
        << "                          Max 3-D distance from anchor to polygon\n"
        << "                          centroid for dead-component matching\n"
        << "                                                       (default 10.0)\n"
        << "  --dead-prune-min-keep-polys <n>\n"
        << "                          Always keep components with >= n polys even\n"
        << "                          without a nearby anchor; 0 = only keep largest\n"
        << "                                                       (default 200)\n"
        << "                          Note: dead-component pruning is post-generation\n"
        << "                          only. Pre/window/online prune modes were\n"
        << "                          removed to preserve fidelity.\n"
#ifdef VANAV_CONVERT_HAS_SQLITE
        << "  --npc-db <path>         Path to zone_graph.db; adds NPC positions as\n"
        << "                          dead-component anchors (requires\n"
        << "                          --prune-dead-components)\n"
#endif
        << "  --no-flip-yz            Disable the default Rx(180°) pre-voxelization\n"
        << "                          transform (y→-y, z→-z).  Use only when the\n"
        << "                          OBJ is already in Y-up space.  Zone-line\n"
        << "                          anchor coords from _connections.json are\n"
        << "                          also transformed when flip-yz is active.\n"
        << "  --normalize-winding     Legacy mode: flip downward-facing triangles\n"
        << "                          upward, including ceilings (default off).\n"
        << "  --revoxelize            After the default flip-yz, extract the\n"
        << "                          transformed navmesh surface in-process and\n"
        << "                          re-voxelize it in the rotated coordinate\n"
        << "                          frame. This lossy legacy operation may shrink\n"
        << "                          walkable areas and alter heights or connectivity.\n"
        << "                          Not included in any preset; use only for\n"
        << "                          problematic zones. Has no effect when --no-flip-yz is passed.\n"
        << "  --debug-dump-dir <dir>  Write intermediate OBJ artifacts for\n"
        << "                          conversion-stage inspection.\n"
        ;
}

int main(int argc, char** argv)
{
    if (argc < 2) {
        PrintUsage(argv[0]);
        return 1;
    }

    BuildConfig cfg;
    bool batchMode = false;
    std::filesystem::path arg1, arg2;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--batch") {
            batchMode = true;
        } else if (a == "--preset" && i + 1 < argc) {
            const std::string preset = argv[++i];
            if (preset == "minimal") {
                cfg.weldTolerance        = 0.0f;
                cfg.edgeWeldTolerance    = 0.0f;
                cfg.minComponentTris     = 0;
                cfg.minNavComponentPolys = 0;
                cfg.pruneDeadComponents  = false;
                cfg.revoxelize           = false;
            } else if (preset == "quality") {
                cfg.weldTolerance     = 0.1f;
                cfg.edgeWeldTolerance = 0.1f;
                cfg.minNavComponentPolys = 0;
                cfg.revoxelize        = false; // Revoxelize is now opt-in only
            } else {
                std::cerr << "Unknown preset '" << preset
                          << "'. Valid presets: minimal, quality\n";
                return 1;
            }
        } else if (a == "--cs" && i + 1 < argc) {
            cfg.cs = std::stof(argv[++i]);
        } else if (a == "--ch" && i + 1 < argc) {
            cfg.ch = std::stof(argv[++i]);
        } else if (a == "--height" && i + 1 < argc) {
            cfg.agentHeight = std::stof(argv[++i]);
        } else if (a == "--radius" && i + 1 < argc) {
            cfg.agentRadius = std::stof(argv[++i]);
        } else if (a == "--climb" && i + 1 < argc) {
            cfg.agentClimb = std::stof(argv[++i]);
        } else if (a == "--slope" && i + 1 < argc) {
            cfg.slopeAngle = std::stof(argv[++i]);
        } else if (a == "--region-min-size" && i + 1 < argc) {
            cfg.regionMinSize = std::stoi(argv[++i]);
            if (cfg.regionMinSize < 0) {
                std::cerr << "--region-min-size must be >= 0\n";
                return 1;
            }
        } else if (a == "--region-merge-size" && i + 1 < argc) {
            cfg.regionMergeSize = std::stoi(argv[++i]);
            if (cfg.regionMergeSize < 0) {
                std::cerr << "--region-merge-size must be >= 0\n";
                return 1;
            }
        } else if (a == "--edge-max-len" && i + 1 < argc) {
            cfg.edgeMaxLen = std::stof(argv[++i]);
            if (cfg.edgeMaxLen <= 0.0f) {
                std::cerr << "--edge-max-len must be > 0\n";
                return 1;
            }
        } else if (a == "--edge-max-error" && i + 1 < argc) {
            cfg.edgeMaxError = std::stof(argv[++i]);
            if (cfg.edgeMaxError < 0.0f) {
                std::cerr << "--edge-max-error must be >= 0\n";
                return 1;
            }
        } else if (a == "--verts-per-poly" && i + 1 < argc) {
            cfg.vertsPerPoly = std::stoi(argv[++i]);
            if (cfg.vertsPerPoly < 3 || cfg.vertsPerPoly > 6) {
                std::cerr << "--verts-per-poly must be between 3 and 6\n";
                return 1;
            }
        } else if (a == "--detail-sample-dist" && i + 1 < argc) {
            cfg.detailSampleDist = std::stof(argv[++i]);
            if (cfg.detailSampleDist < 0.0f) {
                std::cerr << "--detail-sample-dist must be >= 0\n";
                return 1;
            }
        } else if (a == "--detail-sample-max-error" && i + 1 < argc) {
            cfg.detailSampleMaxErr = std::stof(argv[++i]);
            if (cfg.detailSampleMaxErr < 0.0f) {
                std::cerr << "--detail-sample-max-error must be >= 0\n";
                return 1;
            }
        } else if (a == "--weld-tolerance" && i + 1 < argc) {
            cfg.weldTolerance = std::stof(argv[++i]);
            if (cfg.weldTolerance < 0.0f) {
                std::cerr << "--weld-tolerance must be >= 0\n";
                return 1;
            }
        } else if (a == "--edge-weld-tolerance" && i + 1 < argc) {
            cfg.edgeWeldTolerance = std::stof(argv[++i]);
            if (cfg.edgeWeldTolerance < 0.0f) {
                std::cerr << "--edge-weld-tolerance must be >= 0\n";
                return 1;
            }
        } else if (a == "--min-component-tris" && i + 1 < argc) {
            cfg.minComponentTris = std::stoi(argv[++i]);
            if (cfg.minComponentTris < 0) {
                std::cerr << "--min-component-tris must be >= 0\n";
                return 1;
            }
        } else if (a == "--min-nav-component-polys" && i + 1 < argc) {
            cfg.minNavComponentPolys = std::stoi(argv[++i]);
            if (cfg.minNavComponentPolys < 0) {
                std::cerr << "--min-nav-component-polys must be >= 0\n";
                return 1;
            }
        } else if (a == "--tile-size-cells" && i + 1 < argc) {
            cfg.tileSizeCells = std::stoi(argv[++i]);
            if (cfg.tileSizeCells < 32) {
                std::cerr << "--tile-size-cells must be >= 32\n";
                return 1;
            }
        } else if (a == "--max-tiles" && i + 1 < argc) {
            cfg.maxTiles = std::stoi(argv[++i]);
            if (cfg.maxTiles < 1) {
                std::cerr << "--max-tiles must be >= 1\n";
                return 1;
            }
        } else if (a == "--max-polys-per-tile" && i + 1 < argc) {
            cfg.maxPolysPerTile = std::stoi(argv[++i]);
            if (cfg.maxPolysPerTile < 1) {
                std::cerr << "--max-polys-per-tile must be >= 1\n";
                return 1;
            }
        } else if (a == "--lock-cs") {
            cfg.lockCellSize = true;
        } else if (a == "--no-flip-yz") {
            cfg.flipYZ = false;
        } else if (a == "--normalize-winding") {
            cfg.normalizeWinding = true;
        } else if (a == "--revoxelize") {
            cfg.revoxelize = true;
        } else if (a == "--debug-dump-dir" && i + 1 < argc) {
            cfg.debugDumpDir = argv[++i];
        } else if (a == "--prune-dead-components") {
            cfg.pruneDeadComponents = true;
        } else if (a == "--prune-unanchored-components") {
            cfg.pruneDeadComponents = true;
        } else if (a == "--dead-prune-snap-radius" && i + 1 < argc) {
            cfg.deadPruneSnapRadius = std::stof(argv[++i]);
            if (cfg.deadPruneSnapRadius <= 0.0f) {
                std::cerr << "--dead-prune-snap-radius must be > 0\n";
                return 1;
            }
        } else if (a == "--dead-prune-min-keep-polys" && i + 1 < argc) {
            cfg.deadPruneMinKeepPolys = std::stoi(argv[++i]);
            if (cfg.deadPruneMinKeepPolys < 0) {
                std::cerr << "--dead-prune-min-keep-polys must be >= 0\n";
                return 1;
            }
#ifdef VANAV_CONVERT_HAS_SQLITE
        } else if (a == "--npc-db" && i + 1 < argc) {
            cfg.npcDbPath = argv[++i];
#endif
        } else if (!a.empty() && a[0] == '-') {
            std::cerr << "Unknown option: " << a << '\n';
            PrintUsage(argv[0]);
            return 1;
        } else if (arg1.empty()) {
            arg1 = a;
        } else if (arg2.empty()) {
            arg2 = a;
        }
    }

    if (arg1.empty() || arg2.empty()) {
        PrintUsage(argv[0]);
        return 1;
    }

    if (!std::isfinite(cfg.cs) || cfg.cs <= 0.0f ||
        !std::isfinite(cfg.ch) || cfg.ch <= 0.0f ||
        !std::isfinite(cfg.agentHeight) || cfg.agentHeight <= 0.0f ||
        !std::isfinite(cfg.agentRadius) || cfg.agentRadius < 0.0f ||
        !std::isfinite(cfg.agentClimb) || cfg.agentClimb < 0.0f ||
        !std::isfinite(cfg.slopeAngle) || cfg.slopeAngle < 0.0f || cfg.slopeAngle >= 90.0f ||
        !std::isfinite(cfg.edgeMaxLen) || !std::isfinite(cfg.edgeMaxError) ||
        !std::isfinite(cfg.detailSampleDist) || !std::isfinite(cfg.detailSampleMaxErr) ||
        !std::isfinite(cfg.weldTolerance) || !std::isfinite(cfg.edgeWeldTolerance) ||
        !std::isfinite(cfg.deadPruneSnapRadius)) {
        std::cerr << "Invalid conversion parameters: sizes and height must be positive, "
                     "radius and climb nonnegative, and slope in [0, 90).\n";
        return 1;
    }

    std::vector<ConversionJob> jobs;
    std::string planError;
    if (!BuildConversionJobs(batchMode, arg1, arg2, jobs, planError)) {
        std::cerr << planError << '\n';
        return 1;
    }

#ifdef VANAV_CONVERT_HAS_SQLITE
    if (cfg.pruneDeadComponents && cfg.npcDbPath.empty()) {
        const std::filesystem::path defaultNpcDb = "zone_graph.db";
        std::error_code ec;
        if (std::filesystem::exists(defaultNpcDb, ec)
                && std::filesystem::is_regular_file(defaultNpcDb, ec)) {
            cfg.npcDbPath = defaultNpcDb;
            std::cerr << "[npc-db] using default NPC DB: "
                      << cfg.npcDbPath.string() << "\n";
        } else {
            std::cerr
                << "[npc-db] warning: no NPC DB found (set --npc-db <path>)"
                << " — dead-component pruning will use zone-line anchors only\n";
        }
    }

    // Pre-load all NPC anchors once before spawning any threads.  This avoids
    // concurrent sqlite3_open_v2 calls which can fail on WAL-mode databases.
    if (cfg.pruneDeadComponents && !cfg.npcDbPath.empty()) {
        cfg.allNpcAnchors = LoadAllNpcAnchorsByCanon(cfg.npcDbPath);
        if (!cfg.allNpcAnchors) return 1;
        std::cerr << "[npc-db] pre-loaded NPC anchors for "
                  << cfg.allNpcAnchors->size() << " zone(s)\n";
    }
#else
    if (cfg.pruneDeadComponents) {
        std::cerr
            << "[npc-db] warning: converter built without SQLite support; "
            << "dead-component pruning will use zone-line anchors only\n";
    }
#endif

    if (batchMode) {
        const std::size_t entryCount = jobs.size();
        // Use all physical cores; navmesh generation is CPU-bound and each job
        // owns its own memory, so there is no shared mutable state between workers.
        const unsigned int nThreads = std::max(
            1u,
            std::min(std::thread::hardware_concurrency(),
                     static_cast<unsigned int>(entryCount)));

        std::atomic<int> ok{0}, fail{0};
        std::mutex printMtx;

        // Keep at most nThreads futures in flight at once.
        // drainOne() prefers an already-finished future to avoid blocking the
        // dispatch loop on a slow zone while faster zones sit completed.
        // Only when nothing is immediately ready does it block on the oldest.
        const std::size_t windowSize = nThreads;
        std::vector<std::future<bool>> window;
        window.reserve(windowSize + 1);

        auto drainOne = [&]() {
            if (window.empty()) return;
            // Prefer a future that is already done — no blocking required.
            for (std::size_t i = 0; i < window.size(); ++i) {
                if (window[i].wait_for(std::chrono::seconds(0)) ==
                        std::future_status::ready) {
                    if (window[i].get()) ++ok; else ++fail;
                    window.erase(window.begin() + static_cast<std::ptrdiff_t>(i));
                    return;
                }
            }
            // Nothing ready yet — block on the oldest to bound memory usage.
            if (window.front().get()) ++ok; else ++fail;
            window.erase(window.begin());
        };

        for (const auto& job : jobs) {
            if (window.size() >= windowSize) drainOne();

            window.push_back(std::async(std::launch::async, [job, &cfg, &printMtx]() -> bool {
                const bool result = ConvertFile(job.inputObj, job.outputBin, cfg);
                std::lock_guard<std::mutex> lk(printMtx);
                if (result) {
                    std::cout << "  wrote " << job.outputBin.filename().string() << '\n';
                } else {
                    std::cerr << job.inputObj.filename().string() << " FAILED\n";
                }
                return result;
            }));
        }
        while (!window.empty()) drainOne();

        std::cout << "\nDone: " << ok.load() << " succeeded, "
                  << fail.load() << " failed.\n";
        return fail.load() > 0 ? 1 : 0;
    }

    const ConversionJob& job = jobs.front();
    const bool ok = ConvertFile(job.inputObj, job.outputBin, cfg);
    if (ok) std::cout << "  wrote " << job.outputBin.filename().string() << '\n';
    return ok ? 0 : 1;
}
