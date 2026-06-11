#include "city_homepoints_utils.h"

#include "mesh_io.h"
#include "navmesh_test_utils.h"

#include <catch2/catch_test_macros.hpp>

#include <DetourAlloc.h>
#include <DetourNavMesh.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <unordered_set>
#include <vector>

#ifdef VANAV_TESTS_HAS_SQLITE
extern "C" {
struct sqlite3;
struct sqlite3_stmt;
int sqlite3_open_v2(const char* filename, sqlite3** db, int flags, const char* zVfs);
int sqlite3_close(sqlite3* db);
const char* sqlite3_errmsg(sqlite3* db);
int sqlite3_prepare_v2(sqlite3* db, const char* zSql, int nByte, sqlite3_stmt** ppStmt, const char** pzTail);
int sqlite3_bind_text(sqlite3_stmt* pStmt, int col, const char* val, int n, void(*destructor)(void*));
int sqlite3_step(sqlite3_stmt* pStmt);
int sqlite3_finalize(sqlite3_stmt* pStmt);
double sqlite3_column_double(sqlite3_stmt* pStmt, int iCol);
}

static constexpr int SQLITE_OK = 0;
static constexpr int SQLITE_ROW = 100;
static constexpr int SQLITE_OPEN_READONLY = 0x00000001;
#endif

#ifndef NAVMESH_DIR
#define NAVMESH_DIR "MSETs"
#endif

#ifndef CONNECTIONS_DIR
#define CONNECTIONS_DIR "OBJs"
#endif

namespace {

struct Vec3 {
    float x;
    float y;
    float z;
};

bool ParseVec3ArrayAt(const std::string& src, std::size_t keyPos, Vec3* out)
{
    const std::size_t lb = src.find('[', keyPos);
    if (lb == std::string::npos) return false;

    const std::size_t rb = src.find(']', lb);
    if (rb == std::string::npos) return false;

    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    if (std::sscanf(src.c_str() + lb + 1, " %f , %f , %f", &x, &y, &z) != 3) {
        return false;
    }

    // Zone-line coordinates in *_connections.json are in FFXI-native orientation.
    out->x = x;
    out->y = -y;
    out->z = -z;
    return true;
}

std::vector<Vec3> LoadZoneLineAnchors(const std::string& zoneCanon)
{
    const std::filesystem::path jsonPath =
        std::filesystem::path(CONNECTIONS_DIR) / (zoneCanon + "_connections.json");
    std::ifstream in(jsonPath);
    if (!in) return {};

    const std::string content((std::istreambuf_iterator<char>(in)),
                              std::istreambuf_iterator<char>());

    std::vector<Vec3> anchors;
    std::unordered_set<std::string> seen;

    std::size_t pos = 0;
    while ((pos = content.find("\"from_pos\"", pos)) != std::string::npos) {
        Vec3 anchor{};
        if (!ParseVec3ArrayAt(content, pos, &anchor)) {
            pos += 10;
            continue;
        }

        char key[96] = {};
        std::snprintf(key, sizeof(key), "%.3f|%.3f|%.3f", anchor.x, anchor.y, anchor.z);
        if (seen.insert(key).second) {
            anchors.push_back(anchor);
        }
        pos += 10;
    }

    return anchors;
}

std::size_t PathLength(const dtNavMesh* nav, const Vec3& from, const Vec3& to)
{
    const float fromArr[3] = {from.x, from.y, from.z};
    const float toArr[3] = {to.x, to.y, to.z};
    return QueryPath(nav, fromArr, toArr).size();
}

} // namespace

void RunCityZoneLineToHomepointChecks(
    const char* zoneCanon,
    const std::vector<std::array<float, 3>>& homepoints)
{
    const std::filesystem::path navPath =
        std::filesystem::path(NAVMESH_DIR) / (std::string(zoneCanon) + ".bin");
    if (!std::filesystem::exists(navPath)) {
        SKIP("Missing navmesh: " + navPath.string());
    }

    const std::vector<Vec3> zoneLines = LoadZoneLineAnchors(zoneCanon);
    REQUIRE_FALSE(zoneLines.empty());
    REQUIRE_FALSE(homepoints.empty());

    dtNavMesh* nav = nullptr;
    REQUIRE(LoadMset(navPath, &nav));
    REQUIRE(nav != nullptr);

    std::size_t pairCount = 0;
    for (std::size_t zi = 0; zi < zoneLines.size(); ++zi) {
        for (std::size_t hi = 0; hi < homepoints.size(); ++hi) {
            const Vec3 hp = {homepoints[hi][0], homepoints[hi][1], homepoints[hi][2]};
            INFO("zone=" << zoneCanon
                 << " zoneline_index=" << zi
                 << " hp_index=" << hi
                 << " zoneline_pos=(" << zoneLines[zi].x << "," << zoneLines[zi].y << "," << zoneLines[zi].z << ")"
                 << " hp_pos=(" << hp.x << "," << hp.y << "," << hp.z << ")");
            CHECK(PathLength(nav, zoneLines[zi], hp) > 0);
            ++pairCount;
        }
    }

    REQUIRE(pairCount > 0);
    dtFreeNavMesh(nav);
}

void RunCityZoneLineToDbHomepointChecks(
    const char* zoneCanon,
    const std::filesystem::path& dbPath,
    int expectedHomepointCount)
{
#ifndef VANAV_TESTS_HAS_SQLITE
    (void)zoneCanon;
    (void)dbPath;
    (void)expectedHomepointCount;
    SKIP("vanav_tests built without SQLite support");
#else
    sqlite3* db = nullptr;
    REQUIRE(sqlite3_open_v2(dbPath.string().c_str(), &db, SQLITE_OPEN_READONLY, nullptr) == SQLITE_OK);
    REQUIRE(db != nullptr);

    sqlite3_stmt* stmt = nullptr;
    const char* sql =
        "SELECT n.pos_x, n.pos_y, n.pos_z "
        "FROM npcs n "
        "JOIN zones z ON z.zone_id = n.zone_id "
        "WHERE z.canon = ?1 "
        "  AND (n.name LIKE 'HomePoint#%' OR n.polutils_name LIKE 'Home Point #%') "
        "ORDER BY n.name;";
    REQUIRE(sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK);

    const int bindRc = sqlite3_bind_text(stmt, 1, zoneCanon, -1, nullptr);
    REQUIRE(bindRc == SQLITE_OK);

    std::vector<std::array<float, 3>> homepoints;
    while (sqlite3_step(stmt) == SQLITE_ROW) {
        homepoints.push_back({
            static_cast<float>(sqlite3_column_double(stmt, 0)),
            static_cast<float>(sqlite3_column_double(stmt, 1)),
            static_cast<float>(sqlite3_column_double(stmt, 2)),
        });
    }

    sqlite3_finalize(stmt);
    sqlite3_close(db);

    if (expectedHomepointCount >= 0) {
        REQUIRE(static_cast<int>(homepoints.size()) == expectedHomepointCount);
    }

    RunCityZoneLineToHomepointChecks(zoneCanon, homepoints);
#endif
}
