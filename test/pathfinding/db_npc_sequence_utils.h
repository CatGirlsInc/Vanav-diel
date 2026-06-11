#pragma once

#include <filesystem>
#include <vector>

// Loads NPC anchors in `zoneCanon` matching `namePattern` from zone_graph.db,
// sorts by trailing numeric suffix after '#', and checks consecutive pairs are
// mutually reachable by walking.
void RunDbNpcSequenceWalkChecks(
    const char* zoneCanon,
    const char* namePattern,
    const std::filesystem::path& dbPath = "zone_graph.db");

// Loads NPC anchors in `zoneCanon` matching `namePattern` from zone_graph.db,
// then validates walkability along the exact sequence of numeric suffixes
// (after '#') provided in `sequence`.
// If `requireBidirectional` is true, each step must be reachable both ways.
void RunDbNpcCustomSequenceWalkChecks(
    const char* zoneCanon,
    const char* namePattern,
    const std::vector<int>& sequence,
    bool requireBidirectional = false,
    const std::filesystem::path& dbPath = "zone_graph.db");
