#pragma once

#include <array>
#include <filesystem>
#include <vector>

// Verifies every zone-line anchor in `zoneCanon` can reach each provided
// in-zone homepoint coordinate.
void RunCityZoneLineToHomepointChecks(
    const char* zoneCanon,
    const std::vector<std::array<float, 3>>& homepoints);

// Loads homepoint coordinates for `zoneCanon` from zone_graph.db and runs the
// same zone-line reachability checks. Useful to keep tests in sync with DB data.
void RunCityZoneLineToDbHomepointChecks(
    const char* zoneCanon,
    const std::filesystem::path& dbPath = "zone_graph.db",
    int expectedHomepointCount = -1);
