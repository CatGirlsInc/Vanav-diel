#include "zone_regression_common.h"

#include "mesh_io.h"
#include "navmesh_test_utils.h"

#include <catch2/catch_test_macros.hpp>

#include <DetourAlloc.h>
#include <DetourNavMesh.h>

#include <array>
#include <cctype>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <unordered_set>
#include <vector>

#ifndef NAVMESH_DIR
#define NAVMESH_DIR "MSETs"
#endif

#ifndef CONNECTIONS_DIR
#define CONNECTIONS_DIR "OBJs"
#endif

namespace {

struct ZoneConnection {
    std::array<float, 3> from;
    std::array<float, 3> to;
    std::string label;
    std::string toZoneName;
};

struct ZoneConnectionData {
    std::string zoneName;
    std::vector<ZoneConnection> connections;
};

std::string ReadAll(const std::filesystem::path& path)
{
    std::ifstream in(path);
    if (!in) return {};
    return std::string((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
}

bool ParseVec3ArrayAt(const std::string& src, std::size_t keyPos, std::array<float, 3>* out)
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

    // Match navmesh orientation used by converted MSETs (Rx 180deg): y -> -y, z -> -z.
    *out = {x, -y, -z};
    return true;
}

std::string ParseJsonStringFieldAfter(const std::string& src,
                                      const std::string& key,
                                      std::size_t startPos)
{
    const std::size_t keyPos = src.find(key, startPos);
    if (keyPos == std::string::npos) return {};

    const std::size_t q1 = src.find('"', keyPos + key.size());
    if (q1 == std::string::npos) return {};

    const std::size_t q2 = src.find('"', q1 + 1);
    if (q2 == std::string::npos) return {};

    return src.substr(q1 + 1, q2 - q1 - 1);
}

ZoneConnectionData LoadZoneConnections(const std::filesystem::path& jsonPath)
{
    ZoneConnectionData data;
    const std::string content = ReadAll(jsonPath);
    if (content.empty()) return data;

    data.zoneName = ParseJsonStringFieldAfter(content, "\"zone_name\"", 0);

    std::size_t pos = 0;
    while ((pos = content.find("\"from_pos\"", pos)) != std::string::npos) {
        std::array<float, 3> from{};
        if (!ParseVec3ArrayAt(content, pos, &from)) {
            pos += 10;
            continue;
        }

        const std::size_t toPosKey = content.find("\"to_pos\"", pos);
        if (toPosKey == std::string::npos) {
            pos += 10;
            continue;
        }

        std::array<float, 3> to{};
        if (!ParseVec3ArrayAt(content, toPosKey, &to)) {
            pos = toPosKey + 8;
            continue;
        }

        ZoneConnection conn;
        conn.from = from;
        conn.to = to;
        conn.label = ParseJsonStringFieldAfter(content, "\"label\"", pos);
        conn.toZoneName = ParseJsonStringFieldAfter(content, "\"to_zone_name\"", pos);
        data.connections.push_back(conn);
        pos = toPosKey + 8;
    }

    return data;
}

std::string NormalizeLabel(const std::string& text)
{
    std::string out;
    out.reserve(text.size());
    for (unsigned char ch : text) {
        if (std::isalnum(ch)) {
            out.push_back(static_cast<char>(std::tolower(ch)));
        }
    }
    return out;
}

} // namespace

void RunZonePathfindingRegression(const std::string& zoneCanonName)
{
    const std::filesystem::path navPath =
        std::filesystem::path(NAVMESH_DIR) / (zoneCanonName + ".bin");
    const std::filesystem::path connPath =
        std::filesystem::path(CONNECTIONS_DIR) / (zoneCanonName + "_connections.json");

    if (!std::filesystem::exists(navPath)) {
        SKIP("Navmesh missing for zone: " + navPath.string());
    }

    if (!std::filesystem::exists(connPath)) {
        SKIP("Connections metadata missing for zone: " + connPath.string());
    }

    const ZoneConnectionData data = LoadZoneConnections(connPath);
    REQUIRE_FALSE(data.connections.empty());

    dtNavMesh* nav = nullptr;
    REQUIRE(LoadMset(navPath, &nav));
    REQUIRE(nav != nullptr);

    for (std::size_t i = 0; i < data.connections.size(); ++i) {
        const ZoneConnection& conn = data.connections[i];
        const std::string sectionName = conn.label.empty()
            ? ("connection_" + std::to_string(i))
            : conn.label;

        DYNAMIC_SECTION(sectionName) {
            INFO("zone=" << zoneCanonName << " index=" << i);

            const auto fromSelf = QueryPath(nav, conn.from.data(), conn.from.data());
            REQUIRE_FALSE(fromSelf.empty());

            const bool isIntraZone =
                !data.zoneName.empty() && !conn.toZoneName.empty() && conn.toZoneName == data.zoneName;
            const bool isLikelyMogHouse = conn.label.find("Mog House") != std::string::npos;
            if (isIntraZone || isLikelyMogHouse) {
                const auto waypoints = QueryPath(nav, conn.from.data(), conn.to.data());
                REQUIRE_FALSE(waypoints.empty());
            }
        }
    }

    dtFreeNavMesh(nav);
}

void RunZoneLineMutualReachabilityRegression(
    const std::string& zoneCanonName,
    const std::vector<std::string>& toZoneNameFilter)
{
    const std::filesystem::path navPath =
        std::filesystem::path(NAVMESH_DIR) / (zoneCanonName + ".bin");
    const std::filesystem::path connPath =
        std::filesystem::path(CONNECTIONS_DIR) / (zoneCanonName + "_connections.json");

    if (!std::filesystem::exists(navPath)) {
        SKIP("Navmesh missing for zone: " + navPath.string());
    }

    if (!std::filesystem::exists(connPath)) {
        SKIP("Connections metadata missing for zone: " + connPath.string());
    }

    const ZoneConnectionData data = LoadZoneConnections(connPath);
    REQUIRE_FALSE(data.connections.empty());

    dtNavMesh* nav = nullptr;
    REQUIRE(LoadMset(navPath, &nav));
    REQUIRE(nav != nullptr);

    if (toZoneNameFilter.empty()) {
        std::vector<std::array<float, 3>> anchors;
        std::unordered_set<std::string> seen;
        for (const ZoneConnection& conn : data.connections) {
            char key[96] = {};
            std::snprintf(key, sizeof(key), "%.3f|%.3f|%.3f", conn.from[0], conn.from[1], conn.from[2]);
            if (seen.insert(key).second) {
                anchors.push_back(conn.from);
            }
        }

        if (anchors.size() < 2) {
            SKIP("Not enough zone-line anchors for mutual reachability: " + zoneCanonName);
        }

        std::size_t checkedPairs = 0;
        for (std::size_t i = 0; i < anchors.size(); ++i) {
            for (std::size_t j = 0; j < anchors.size(); ++j) {
                if (i == j) continue;
                INFO("zone=" << zoneCanonName
                     << " from_index=" << i
                     << " to_index=" << j
                     << " from=(" << anchors[i][0] << "," << anchors[i][1] << "," << anchors[i][2] << ")"
                     << " to=(" << anchors[j][0] << "," << anchors[j][1] << "," << anchors[j][2] << ")");
                const auto waypoints = QueryPath(nav, anchors[i].data(), anchors[j].data());
                CHECK_FALSE(waypoints.empty());
                ++checkedPairs;
            }
        }

        REQUIRE(checkedPairs > 0);
        dtFreeNavMesh(nav);
        return;
    }

    std::vector<std::string> orderedFilter;
    orderedFilter.reserve(toZoneNameFilter.size());
    std::unordered_set<std::string> seenDest;
    for (const std::string& entry : toZoneNameFilter) {
        const std::string norm = NormalizeLabel(entry);
        if (!norm.empty() && seenDest.insert(norm).second) {
            orderedFilter.push_back(norm);
        }
    }

    std::map<std::string, std::vector<std::array<float, 3>>> anchorsByDestination;
    std::unordered_set<std::string> seenAnchorKey;
    for (const ZoneConnection& conn : data.connections) {
        const std::string toZoneNorm = NormalizeLabel(conn.toZoneName);
        if (seenDest.find(toZoneNorm) == seenDest.end()) {
            continue;
        }

        char key[128] = {};
        std::snprintf(key, sizeof(key), "%s|%.3f|%.3f|%.3f",
            toZoneNorm.c_str(), conn.from[0], conn.from[1], conn.from[2]);
        if (!seenAnchorKey.insert(key).second) {
            continue;
        }
        anchorsByDestination[toZoneNorm].push_back(conn.from);
    }

    for (const std::string& dest : orderedFilter) {
        INFO("zone=" << zoneCanonName << " destination_group=" << dest);
        REQUIRE(anchorsByDestination.find(dest) != anchorsByDestination.end());
        REQUIRE_FALSE(anchorsByDestination[dest].empty());
    }

    std::size_t checkedPairs = 0;
    for (std::size_t i = 0; i < orderedFilter.size(); ++i) {
        for (std::size_t j = i + 1; j < orderedFilter.size(); ++j) {
            const auto& fromGroup = anchorsByDestination[orderedFilter[i]];
            const auto& toGroup = anchorsByDestination[orderedFilter[j]];

            bool groupReachable = false;
            for (const auto& from : fromGroup) {
                for (const auto& to : toGroup) {
                    const auto waypoints = QueryPath(nav, from.data(), to.data());
                    if (!waypoints.empty()) {
                        groupReachable = true;
                        break;
                    }
                }
                if (groupReachable) {
                    break;
                }
            }

            INFO("zone=" << zoneCanonName
                 << " from_group=" << orderedFilter[i]
                 << " to_group=" << orderedFilter[j]
                 << " from_group_size=" << fromGroup.size()
                 << " to_group_size=" << toGroup.size());
            CHECK(groupReachable);
            ++checkedPairs;
        }
    }

    REQUIRE(checkedPairs > 0);
    dtFreeNavMesh(nav);
}
