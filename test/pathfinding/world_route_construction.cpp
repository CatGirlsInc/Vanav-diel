#include "routing/world_route.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>
#include <optional>
#include <string>

namespace {

WorldZone MakeZone(int id, const std::string& name, const std::string& canon)
{
    WorldZone zone;
    zone.zoneId = id;
    zone.name = name;
    zone.canon = canon;
    return zone;
}

WorldNpc MakeNpc(
    int npcid,
    const std::string& name,
    int zoneId,
    const std::string& zoneName,
    float x,
    float y,
    float z)
{
    WorldNpc npc;
    npc.npcid = npcid;
    npc.name = name;
    npc.polutilsName = name;
    npc.zoneId = zoneId;
    npc.zoneName = zoneName;
    npc.posX = x;
    npc.posY = y;
    npc.posZ = z;
    return npc;
}

WorldTarget MakeTarget(const WorldNpc& npc)
{
    WorldTarget target;
    target.npc = npc;
    target.matchedLabel = npc.name;
    target.matchKind = "exact";
    target.matchScore = 10000;
    return target;
}

void AddConnection(
    WorldGraph* graph,
    int id,
    const std::string& type,
    int fromZone,
    float fromX,
    float fromY,
    float fromZ,
    int toZone,
    float toX,
    float toY,
    float toZ,
    float cost)
{
    WorldConnection c;
    c.id = id;
    c.type = type;
    c.fromZoneId = fromZone;
    c.fromX = fromX;
    c.fromY = fromY;
    c.fromZ = fromZ;
    c.toZoneId = toZone;
    c.toX = toX;
    c.toY = toY;
    c.toZ = toZ;
    c.cost = cost;
    graph->outgoingByZoneId[fromZone].push_back(graph->connections.size());
    graph->connections.push_back(c);
}

} // namespace

TEST_CASE("world routing uses global homepoint connectivity and nearest endpoint anchors", "[route][world]")
{
    WorldGraph graph;
    graph.zonesById.emplace(1, MakeZone(1, "Start Zone", "start_zone"));
    graph.zonesById.emplace(2, MakeZone(2, "Middle Zone", "middle_zone"));
    graph.zonesById.emplace(3, MakeZone(3, "End Zone", "end_zone"));

    // Homepoint anchors are sourced from NPC names with #N in each zone.
    const WorldNpc hpStartNear = MakeNpc(101, "Home Point #1", 1, "Start Zone", 1.0f, 0.0f, 0.0f);
    const WorldNpc hpStartFar = MakeNpc(102, "Home Point #2", 1, "Start Zone", 100.0f, 0.0f, 0.0f);
    const WorldNpc hpEnd = MakeNpc(301, "Home Point #1", 3, "End Zone", 5.0f, 0.0f, 0.0f);
    graph.npcs.push_back(hpStartNear);
    graph.npcs.push_back(hpStartFar);
    graph.npcs.push_back(hpEnd);

    const WorldNpc startNpc = MakeNpc(1, "Start NPC", 1, "Start Zone", 0.0f, 0.0f, 0.0f);
    const WorldNpc endNpc = MakeNpc(2, "End NPC", 3, "End Zone", 7.0f, 0.0f, 0.0f);

    std::vector<std::string> warnings;
    const std::optional<WorldRoute> route = FindWorldRoute(
        graph,
        MakeTarget(startNpc),
        MakeTarget(endNpc),
        &warnings,
        std::filesystem::path{},
        WorldPathOptions{});

    REQUIRE(route.has_value());
    REQUIRE(route->steps.size() == 1);
    CHECK(route->steps[0].connection.type == "homepoint");
    CHECK(route->steps[0].connection.fromZoneId == 1);
    CHECK(route->steps[0].connection.toZoneId == 3);
    CHECK(std::fabs(route->steps[0].connection.fromX - 1.0f) < 0.001f);
    CHECK(std::fabs(route->steps[0].connection.toX - 5.0f) < 0.001f);
}

TEST_CASE("world routing builds global survival guide connectivity from per-zone anchors", "[route][world]")
{
    WorldGraph graph;
    graph.zonesById.emplace(1, MakeZone(1, "Start Zone", "start_zone"));
    graph.zonesById.emplace(3, MakeZone(3, "End Zone", "end_zone"));

    // Seed survival-guide anchors for each zone using local entries.
    AddConnection(&graph, 1, "survival_guide", 1, 2.0f, 0.0f, 0.0f, 1, 2.0f, 0.0f, 0.0f, 1.0f);
    AddConnection(&graph, 2, "survival_guide", 3, 9.0f, 0.0f, 0.0f, 3, 9.0f, 0.0f, 0.0f, 1.0f);

    const WorldNpc startNpc = MakeNpc(1, "Start NPC", 1, "Start Zone", 0.0f, 0.0f, 0.0f);
    const WorldNpc endNpc = MakeNpc(2, "End NPC", 3, "End Zone", 10.0f, 0.0f, 0.0f);

    std::vector<std::string> warnings;
    const std::optional<WorldRoute> route = FindWorldRoute(
        graph,
        MakeTarget(startNpc),
        MakeTarget(endNpc),
        &warnings,
        std::filesystem::path{},
        WorldPathOptions{});

    REQUIRE(route.has_value());
    REQUIRE(route->steps.size() == 1);
    CHECK(route->steps[0].connection.type == "survival_guide");
    CHECK(route->steps[0].connection.fromZoneId == 1);
    CHECK(route->steps[0].connection.toZoneId == 3);
    CHECK(route->steps[0].connection.meta == "global_survival_guide_network");
}

TEST_CASE("world routing enforces endpoint walk validation when navmesh directory is provided", "[route][world]")
{
    WorldGraph graph;
    graph.zonesById.emplace(1, MakeZone(1, "Start Zone", "start_zone"));
    graph.zonesById.emplace(2, MakeZone(2, "End Zone", "end_zone"));

    AddConnection(&graph, 1, "zone_line", 1, 1.0f, 0.0f, 0.0f, 2, 3.0f, 0.0f, 0.0f, 1.0f);

    const WorldNpc startNpc = MakeNpc(1, "Start NPC", 1, "Start Zone", 0.0f, 0.0f, 0.0f);
    const WorldNpc endNpc = MakeNpc(2, "End NPC", 2, "End Zone", 5.0f, 0.0f, 0.0f);

    std::vector<std::string> warnings;
    const std::optional<WorldRoute> route = FindWorldRoute(
        graph,
        MakeTarget(startNpc),
        MakeTarget(endNpc),
        &warnings,
        std::filesystem::path("/definitely_missing_navmeshes"),
        WorldPathOptions{});

    CHECK(!route.has_value());
    CHECK_FALSE(warnings.empty());
}
