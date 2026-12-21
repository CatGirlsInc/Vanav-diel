#include "conversion/mesh_io.h"
#include "conversion/generation/navmesh_generation_monolithic.h"
#include "conversion/generation/navmesh_generation_tiled.h"
#include "conversion/postprocessing/navmesh_postprocessing.h"
#include "routing/zone_route.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <DetourNavMesh.h>
#include <DetourNavMeshQuery.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

struct TemporaryObj {
    std::filesystem::path path = std::filesystem::temp_directory_path() /
        ("vanav-conversion-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()) + ".obj");
    explicit TemporaryObj(const std::string& contents) { std::ofstream(path) << contents; }
    ~TemporaryObj() { std::filesystem::remove(path); }
};

void AddPlane(ObjMesh& mesh, float x0, float z0, float x1, float z1,
              float y, bool upward = true)
{
    const int base = static_cast<int>(mesh.verts.size() / 3);
    mesh.verts.insert(mesh.verts.end(), {x0,y,z0, x0,y,z1, x1,y,z1, x1,y,z0});
    if (upward) {
        mesh.tris.insert(mesh.tris.end(), {base, base+1, base+2, base, base+2, base+3});
    } else {
        mesh.tris.insert(mesh.tris.end(), {base, base+2, base+1, base, base+3, base+2});
    }
}

} // namespace

TEST_CASE("Cell size fallback honors the requested resolution", "[conversion][fallback]")
{
    const auto locked = BuildCellSizeCandidates(0.4f, true);
    REQUIRE(locked.size() == 1);
    CHECK(locked.front() == 0.4f);
    const auto coarse = BuildCellSizeCandidates(0.5f, false);
    REQUIRE(coarse.size() == 3);
    CHECK(coarse[0] == 0.5f);
    CHECK(coarse[1] > coarse[0]);
    CHECK(coarse[2] > coarse[1]);
}

TEST_CASE("OBJ loading rejects invalid data and triangulates concave faces", "[conversion][obj]")
{
    SECTION("out-of-range indices and malformed vertices are rejected") {
        TemporaryObj invalidIndex("v 0 0 0\nv 1 0 0\nv 0 0 1\nf 1 2 4\n");
        TemporaryObj invalidVertex("v 0 0 0\nv 1 0\nv 0 0 1\nf 1 2 3\n");
        ObjMesh mesh;
        REQUIRE_FALSE(LoadObj(invalidIndex.path, mesh));
        REQUIRE_FALSE(LoadObj(invalidVertex.path, mesh));
    }
    SECTION("concave polygons and negative indices preserve their area") {
        TemporaryObj obj("v 0 0 0\nv 0 0 4\nv 2 0 2\nv 4 0 4\nv 4 0 0\n"
                         "f -5 -4 -3 -2 -1\n");
        ObjMesh mesh;
        REQUIRE(LoadObj(obj.path, mesh));
        REQUIRE(mesh.tris.size() == 9);
        double area = 0;
        for (std::size_t i = 0; i < mesh.tris.size(); i += 3) {
            const float* a = &mesh.verts[mesh.tris[i] * 3];
            const float* b = &mesh.verts[mesh.tris[i + 1] * 3];
            const float* c = &mesh.verts[mesh.tris[i + 2] * 3];
            const double signedArea = ((b[2] - a[2]) * (c[0] - a[0]) -
                                       (b[0] - a[0]) * (c[2] - a[2])) / 2.0;
            REQUIRE(signedArea > 0);
            area += signedArea;
        }
        REQUIRE(area == Catch::Approx(12.0));
    }
}

TEST_CASE("Downward ceilings are not generated as floors", "[conversion][winding]")
{
    ObjMesh mesh;
    AddPlane(mesh, 0, 0, 10, 10, 0);
    AddPlane(mesh, 0, 0, 10, 10, 3, false);
    BuildConfig cfg;
    REQUIRE_FALSE(cfg.normalizeWinding);
    dtNavMesh* nav = nullptr;
    REQUIRE(GenerateMonolithicNavMesh(mesh, cfg, cfg.cs, 0, &nav));
    const dtMeshTile* tile = static_cast<const dtNavMesh*>(nav)->getTile(0);
    REQUIRE(tile != nullptr);
    REQUIRE(tile->header != nullptr);
    for (int i = 0; i < tile->header->vertCount; ++i) {
        CHECK(tile->verts[i * 3 + 1] < 1.0f);
    }
    dtFreeNavMesh(nav);
}

TEST_CASE("Routing and pruning select the nearest stacked floor", "[conversion][routing]")
{
    ObjMesh mesh;
    AddPlane(mesh, 0, 0, 10, 10, 0);
    AddPlane(mesh, 10, 0, 15, 4, 0);
    AddPlane(mesh, 0, 0, 10, 10, 3);
    BuildConfig cfg;
    dtNavMesh* nav = nullptr;
    REQUIRE(GenerateMonolithicNavMesh(mesh, cfg, cfg.cs, 0, &nav));
    const float start[3] = {2, 3.2f, 2};
    const float end[3] = {8, 3.2f, 8};
    const auto path = ComputePath(nav, start, end);
    REQUIRE_FALSE(path.empty());
    CHECK(path.front().y == Catch::Approx(3.2f).margin(0.25f));

    const std::vector<std::array<float, 3>> anchors = {{{2, 3.2f, 2}}};
    const float extents[3] = {10, 25, 10};
    const auto stats = PruneDeadNavMeshComponents(nav, anchors, extents);
    CHECK(stats.keptComponents == 2);
    const auto prunedPath = ComputePath(nav, start, end);
    REQUIRE_FALSE(prunedPath.empty());
    CHECK(prunedPath.front().y == Catch::Approx(3.2f).margin(0.25f));
    dtFreeNavMesh(nav);
}

TEST_CASE("A climb limit is not rounded up", "[conversion][climb]")
{
    ObjMesh mesh;
    AddPlane(mesh, 0, 0, 5, 10, 0);
    AddPlane(mesh, 5, 0, 10, 10, 0.6f);
    const float start[3] = {2, 0.2f, 5};
    const float end[3] = {8, 0.8f, 5};
    BuildConfig cfg;
    dtNavMesh* nav = nullptr;
    REQUIRE(GenerateMonolithicNavMesh(mesh, cfg, cfg.cs, 0, &nav));
    CHECK(ComputePath(nav, start, end).empty());
    dtFreeNavMesh(nav);
    cfg.agentClimb = 0.6f;
    nav = nullptr;
    REQUIRE(GenerateMonolithicNavMesh(mesh, cfg, cfg.cs, 0, &nav));
    CHECK_FALSE(ComputePath(nav, start, end).empty());
    dtFreeNavMesh(nav);
}

TEST_CASE("Tiled pruning preserves components spanning tiles", "[conversion][tiled]")
{
    ObjMesh mesh;
    AddPlane(mesh, 0, 0, 40, 4, 0);
    AddPlane(mesh, 0, 6, 40, 10, 0);
    BuildConfig cfg;
    cfg.tileSizeCells = 32;
    dtNavMesh* nav = nullptr;
    REQUIRE(GenerateTiledNavMesh(mesh, cfg, cfg.cs, 2, &nav));
    const float start[3] = {2, 0.2f, 8};
    const float end[3] = {38, 0.2f, 8};
    const auto path = ComputePath(nav, start, end);
    REQUIRE_FALSE(path.empty());
    CHECK(path.front().z == Catch::Approx(8.0f).margin(0.5f));
    CHECK(path.back().z == Catch::Approx(8.0f).margin(0.5f));
    dtFreeNavMesh(nav);
}
