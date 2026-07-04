#include "routing/world_route.h"

#include <catch2/catch_test_macros.hpp>

#include <string>
#include <vector>

namespace {

WorldGraph BuildGraphForWorldTargetTests()
{
    WorldGraph graph;

    WorldZone lowerJeuno;
    lowerJeuno.zoneId = 1;
    lowerJeuno.name = "Lower Jeuno";
    lowerJeuno.canon = "lower_jeuno";
    graph.zonesById[lowerJeuno.zoneId] = lowerJeuno;

    WorldZone upperJeuno;
    upperJeuno.zoneId = 2;
    upperJeuno.name = "Upper Jeuno";
    upperJeuno.canon = "upper_jeuno";
    graph.zonesById[upperJeuno.zoneId] = upperJeuno;

    WorldNpc entunsul;
    entunsul.npcid = 1;
    entunsul.name = "Entunsul";
    entunsul.polutilsName = "Entunsul";
    entunsul.zoneId = lowerJeuno.zoneId;
    entunsul.zoneName = lowerJeuno.name;

    WorldNpc erutsebunal;
    erutsebunal.npcid = 2;
    erutsebunal.name = "Erutsebunal";
    erutsebunal.polutilsName = "Erutsebunal";
    erutsebunal.zoneId = upperJeuno.zoneId;
    erutsebunal.zoneName = upperJeuno.name;

    WorldNpc guard;
    guard.npcid = 3;
    guard.name = "Guard";
    guard.polutilsName = "Guard";
    guard.zoneId = lowerJeuno.zoneId;
    guard.zoneName = lowerJeuno.name;

    graph.npcs.push_back(entunsul);
    graph.npcs.push_back(erutsebunal);
    graph.npcs.push_back(guard);
    return graph;
}

WorldGraph BuildSingleNpcGraph(const std::string& zoneName, const std::string& npcName)
{
    WorldGraph graph;

    WorldZone zone;
    zone.zoneId = 1;
    zone.name = zoneName;
    zone.canon = "test_zone";
    graph.zonesById[zone.zoneId] = zone;

    WorldNpc npc;
    npc.npcid = 1;
    npc.name = npcName;
    npc.polutilsName = npcName;
    npc.zoneId = zone.zoneId;
    npc.zoneName = zone.name;
    graph.npcs.push_back(npc);

    return graph;
}

} // namespace

TEST_CASE("target matching is case-insensitive and punctuation-insensitive", "[route][match]")
{
    const WorldGraph graph = BuildGraphForWorldTargetTests();

    const std::vector<WorldTargetMatch> lowercase = FindWorldTargetMatches(graph, "entunsul", 1);
    REQUIRE(lowercase.size() == 1);
    CHECK(lowercase[0].npc.name == "Entunsul");
    CHECK(lowercase[0].matchKind == "exact");
    CHECK(lowercase[0].matchScore == 10000);

    const std::vector<WorldTargetMatch> mixedCase = FindWorldTargetMatches(graph, "Entunsul", 1);
    REQUIRE(mixedCase.size() == 1);
    CHECK(mixedCase[0].npc.name == "Entunsul");
    CHECK(mixedCase[0].matchKind == "exact");
    CHECK(mixedCase[0].matchScore == 10000);

    const WorldGraph apostropheGraph = BuildSingleNpcGraph("Zone", "San d'Oria");
    const std::vector<WorldTargetMatch> apostrophe = FindWorldTargetMatches(apostropheGraph, "sandoria", 1);
    REQUIRE(apostrophe.size() == 1);
    CHECK(apostrophe[0].npc.name == "San d'Oria");
    CHECK(apostrophe[0].matchKind == "exact");
    CHECK(apostrophe[0].matchScore == 10000);
}

TEST_CASE("target matching chooses expected candidates for addon-style queries", "[route][match]")
{
    const WorldGraph graph = BuildGraphForWorldTargetTests();

    SECTION("short prefix uses substring scoring") {
        const std::vector<WorldTargetMatch> matches = FindWorldTargetMatches(graph, "entun", 1);
        REQUIRE(matches.size() == 1);
        CHECK(matches[0].npc.npcid == 1);
        CHECK(matches[0].matchKind == "substring");
        CHECK(matches[0].matchScore == 9000);
    }

    SECTION("exact short name picks the intended NPC") {
        const std::vector<WorldTargetMatch> matches = FindWorldTargetMatches(graph, "guard", 1);
        REQUIRE(matches.size() == 1);
        CHECK(matches[0].npc.npcid == 3);
        CHECK(matches[0].matchKind == "exact");
        CHECK(matches[0].matchScore == 10000);
    }

    SECTION("zone plus npc label selects the matching zone target") {
        const std::vector<WorldTargetMatch> matches = FindWorldTargetMatches(graph, "Lower Jeuno Guard", 1);
        REQUIRE(matches.size() == 1);
        CHECK(matches[0].npc.npcid == 3);
        CHECK(matches[0].matchKind == "exact");
        CHECK(matches[0].matchScore == 10000);
    }
}

TEST_CASE("fuzzy scores follow Levenshtein distance formula", "[route][match]")
{
    SECTION("saturday vs sunday has distance 3 and longest length 8") {
        const WorldGraph graph = BuildSingleNpcGraph("Zone", "Sunday");
        const std::vector<WorldTargetMatch> matches = FindWorldTargetMatches(graph, "saturday", 1);
        REQUIRE(matches.size() == 1);
        CHECK(matches[0].matchKind == "fuzzy");
        CHECK(matches[0].matchScore == 4692);
    }

    SECTION("cat vs dog has distance 3 and longest length 3") {
        const WorldGraph graph = BuildSingleNpcGraph("Zone", "dog");
        const std::vector<WorldTargetMatch> matches = FindWorldTargetMatches(graph, "cat", 1);
        REQUIRE(matches.size() == 1);
        CHECK(matches[0].matchKind == "fuzzy");
        CHECK(matches[0].matchScore == 4697);
    }
}