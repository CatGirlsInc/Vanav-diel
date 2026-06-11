#include "db_npc_sequence_utils.h"

#include "mesh_io.h"
#include "navmesh_test_utils.h"

#include <catch2/catch_test_macros.hpp>

#include <DetourAlloc.h>
#include <DetourNavMesh.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#ifdef VANAV_TESTS_HAS_SQLITE
extern "C" {
struct sqlite3;
struct sqlite3_stmt;
int sqlite3_open_v2(const char* filename, sqlite3** db, int flags, const char* zVfs);
int sqlite3_close(sqlite3* db);
int sqlite3_prepare_v2(sqlite3* db, const char* zSql, int nByte, sqlite3_stmt** ppStmt, const char** pzTail);
int sqlite3_bind_text(sqlite3_stmt* pStmt, int col, const char* val, int n, void(*destructor)(void*));
int sqlite3_step(sqlite3_stmt* pStmt);
int sqlite3_finalize(sqlite3_stmt* pStmt);
const unsigned char* sqlite3_column_text(sqlite3_stmt* pStmt, int iCol);
double sqlite3_column_double(sqlite3_stmt* pStmt, int iCol);
}

static constexpr int SQLITE_OK = 0;
static constexpr int SQLITE_ROW = 100;
static constexpr int SQLITE_OPEN_READONLY = 0x00000001;
#endif

#ifndef NAVMESH_DIR
#define NAVMESH_DIR "MSETs"
#endif

namespace {

struct NpcAnchor {
    std::string name;
    std::string polutilsName;
    int sequence = -1;
    float pos[3] = {0.0f, 0.0f, 0.0f};
};

std::optional<int> ParseSequenceNumber(const std::string& text)
{
    const std::size_t hashPos = text.find('#');
    if (hashPos == std::string::npos || hashPos + 1 >= text.size()) {
        return std::nullopt;
    }

    int value = 0;
    bool sawDigit = false;
    for (std::size_t i = hashPos + 1; i < text.size(); ++i) {
        const unsigned char ch = static_cast<unsigned char>(text[i]);
        if (!std::isdigit(ch)) {
            break;
        }
        sawDigit = true;
        value = value * 10 + static_cast<int>(ch - '0');
    }

    if (!sawDigit) {
        return std::nullopt;
    }

    return value;
}

std::string ReadText(sqlite3_stmt* stmt, int col)
{
    const unsigned char* text = sqlite3_column_text(stmt, col);
    return text ? reinterpret_cast<const char*>(text) : std::string{};
}

} // namespace

void RunDbNpcSequenceWalkChecks(
    const char* zoneCanon,
    const char* namePattern,
    const std::filesystem::path& dbPath)
{
    RunDbNpcCustomSequenceWalkChecks(zoneCanon, namePattern, {}, true, dbPath);
}

void RunDbNpcCustomSequenceWalkChecks(
    const char* zoneCanon,
    const char* namePattern,
    const std::vector<int>& sequence,
    bool requireBidirectional,
    const std::filesystem::path& dbPath)
{
#ifndef VANAV_TESTS_HAS_SQLITE
    (void)zoneCanon;
    (void)namePattern;
    (void)sequence;
    (void)requireBidirectional;
    (void)dbPath;
    SKIP("vanav_tests built without SQLite support");
#else
    const std::filesystem::path navPath =
        std::filesystem::path(NAVMESH_DIR) / (std::string(zoneCanon) + ".bin");
    if (!std::filesystem::exists(navPath)) {
        SKIP("Missing navmesh: " + navPath.string());
    }

    sqlite3* db = nullptr;
    REQUIRE(sqlite3_open_v2(dbPath.string().c_str(), &db, SQLITE_OPEN_READONLY, nullptr) == SQLITE_OK);
    REQUIRE(db != nullptr);

    sqlite3_stmt* stmt = nullptr;
    const char* sql =
        "SELECT n.name, n.polutils_name, n.pos_x, n.pos_y, n.pos_z "
        "FROM npcs n "
        "JOIN zones z ON z.zone_id = n.zone_id "
        "WHERE z.canon = ?1 AND (n.name LIKE ?2 OR n.polutils_name LIKE ?2) "
        "ORDER BY n.name, n.polutils_name;";
    REQUIRE(sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK);
    REQUIRE(sqlite3_bind_text(stmt, 1, zoneCanon, -1, nullptr) == SQLITE_OK);
    REQUIRE(sqlite3_bind_text(stmt, 2, namePattern, -1, nullptr) == SQLITE_OK);

    std::vector<NpcAnchor> anchors;
    while (sqlite3_step(stmt) == SQLITE_ROW) {
        NpcAnchor a;
        a.name = ReadText(stmt, 0);
        a.polutilsName = ReadText(stmt, 1);
        a.pos[0] = static_cast<float>(sqlite3_column_double(stmt, 2));
        a.pos[1] = static_cast<float>(sqlite3_column_double(stmt, 3));
        a.pos[2] = static_cast<float>(sqlite3_column_double(stmt, 4));

        const auto num = ParseSequenceNumber(a.name).has_value()
            ? ParseSequenceNumber(a.name)
            : ParseSequenceNumber(a.polutilsName);
        REQUIRE(num.has_value());
        a.sequence = *num;
        anchors.push_back(std::move(a));
    }

    sqlite3_finalize(stmt);
    sqlite3_close(db);

    REQUIRE(anchors.size() >= 2);

    std::sort(anchors.begin(), anchors.end(), [](const NpcAnchor& lhs, const NpcAnchor& rhs) {
        if (lhs.sequence != rhs.sequence) {
            return lhs.sequence < rhs.sequence;
        }
        return lhs.name < rhs.name;
    });

    std::map<int, NpcAnchor> bySequence;
    for (const auto& anchor : anchors) {
        bySequence.emplace(anchor.sequence, anchor);
    }

    std::vector<int> effectiveSequence;
    if (!sequence.empty()) {
        effectiveSequence = sequence;
    } else {
        effectiveSequence.reserve(bySequence.size());
        for (const auto& entry : bySequence) {
            effectiveSequence.push_back(entry.first);
        }
    }

    REQUIRE(effectiveSequence.size() >= 2);

    for (int seq : effectiveSequence) {
        INFO("zone=" << zoneCanon << " required_seq=" << seq);
        REQUIRE(bySequence.find(seq) != bySequence.end());
    }

    dtNavMesh* nav = nullptr;
    REQUIRE(LoadMset(navPath, &nav));
    REQUIRE(nav != nullptr);

    for (std::size_t i = 0; i + 1 < effectiveSequence.size(); ++i) {
        const int fromSeq = effectiveSequence[i];
        const int toSeq = effectiveSequence[i + 1];
        const NpcAnchor& from = bySequence.at(fromSeq);
        const NpcAnchor& to = bySequence.at(toSeq);

        INFO("zone=" << zoneCanon
             << " from_seq=" << from.sequence
             << " to_seq=" << to.sequence
             << " from_name=" << from.name
             << " to_name=" << to.name);

        const auto forward = QueryPath(nav, from.pos, to.pos);
        CHECK_FALSE(forward.empty());

        if (requireBidirectional) {
            const auto backward = QueryPath(nav, to.pos, from.pos);
            CHECK_FALSE(backward.empty());
        }
    }

    dtFreeNavMesh(nav);
#endif
}
