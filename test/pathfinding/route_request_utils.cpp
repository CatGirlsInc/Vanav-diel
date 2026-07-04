#include "route_request_utils.h"

#include <catch2/catch_test_macros.hpp>

#include <string>
#include <vector>

namespace {

WorldGraph BuildGraphForRouteUtilsTests()
{
    WorldGraph graph;

    WorldZone z1;
    z1.zoneId = 100;
    z1.name = "Bastok Markets";
    z1.canon = "bastok_markets";
    graph.zonesById[z1.zoneId] = z1;

    WorldZone z2;
    z2.zoneId = 200;
    z2.name = "Port Jeuno";
    z2.canon = "port_jeuno";
    graph.zonesById[z2.zoneId] = z2;

    WorldNpc a;
    a.npcid = 1001;
    a.name = "Moogle";
    a.polutilsName = "Moogle";
    a.zoneId = z1.zoneId;
    a.zoneName = z1.name;

    WorldNpc b;
    b.npcid = 2001;
    b.name = "Moogle";
    b.polutilsName = "Moogle";
    b.zoneId = z2.zoneId;
    b.zoneName = z2.name;

    WorldNpc c;
    c.npcid = 3001;
    c.name = "Horst";
    c.polutilsName = "Horst";
    c.zoneId = z2.zoneId;
    c.zoneName = z2.name;

    graph.npcs.push_back(a);
    graph.npcs.push_back(b);
    graph.npcs.push_back(c);
    return graph;
}

} // namespace

TEST_CASE("route request tab splitting preserves empty fields", "[route][protocol]")
{
    const std::vector<std::string> parts = SplitTabFields("WORLD_ROUTE\tstart\tend\t\t1");
    REQUIRE(parts.size() == 5);
    CHECK(parts[0] == "WORLD_ROUTE");
    CHECK(parts[1] == "start");
    CHECK(parts[2] == "end");
    CHECK(parts[3].empty());
    CHECK(parts[4] == "1");
}

TEST_CASE("route field sanitization removes control delimiters", "[route][protocol]")
{
    const std::string value = SanitizeTabField("A\tB\nC\rD");
    CHECK(value == "A B C D");
}

TEST_CASE("zone lookup resolves known ids and rejects unknown ids", "[route][protocol]")
{
    const WorldGraph graph = BuildGraphForRouteUtilsTests();

    const std::optional<std::string> found = LookupZoneNameById(graph, 200);
    REQUIRE(found.has_value());
    CHECK(*found == "Port Jeuno");

    CHECK_FALSE(LookupZoneNameById(graph, 999).has_value());
}

TEST_CASE("ambiguity detection follows score threshold rules", "[route][protocol]")
{
    WorldTargetMatch best;
    best.matchScore = 8800;
    WorldTargetMatch second;
    second.matchScore = 8400;

    REQUIRE(IsAmbiguousTopMatches({best, second}));

    best.matchScore = 9200;
    second.matchScore = 8705;
    CHECK_FALSE(IsAmbiguousTopMatches({best, second}));

    second.matchScore = 9200;
    REQUIRE(IsAmbiguousTopMatches({best, second}));
}

TEST_CASE("target resolution requires index when top matches are ambiguous", "[route][protocol]")
{
    const WorldGraph graph = BuildGraphForRouteUtilsTests();

    WorldTarget resolved;
    std::string error;
    const bool ok = ResolveTargetForRouteRequest(graph, "Moogle", -1, "end", &resolved, &error);

    REQUIRE_FALSE(ok);
    CHECK(error.find("Ambiguous match") != std::string::npos);
    CHECK(error.find("[0]") != std::string::npos);
}

TEST_CASE("target resolution honors explicit index", "[route][protocol]")
{
    const WorldGraph graph = BuildGraphForRouteUtilsTests();

    WorldTarget resolved;
    std::string error;
    const bool ok = ResolveTargetForRouteRequest(graph, "Moogle", 1, "end", &resolved, &error);

    REQUIRE(ok);
    CHECK(error.empty());
    CHECK(resolved.npc.zoneName == "Port Jeuno");
    CHECK(resolved.npc.name == "Moogle");
}

TEST_CASE("target resolution rejects out of range index", "[route][protocol]")
{
    const WorldGraph graph = BuildGraphForRouteUtilsTests();

    WorldTarget resolved;
    std::string error;
    const bool ok = ResolveTargetForRouteRequest(graph, "Horst", 5, "end", &resolved, &error);

    REQUIRE_FALSE(ok);
    CHECK(error.find("index out of range") != std::string::npos);
}
