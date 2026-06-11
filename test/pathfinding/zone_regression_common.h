#pragma once

#include <string>
#include <vector>

// Runs the standard zone-line pathfinding regression suite for one zone.
// Zone names must match OBJ/MSET canonical stems, e.g. "bastok_mines".
void RunZonePathfindingRegression(const std::string& zoneCanonName);

// Verifies all unique zone-line anchors in a zone are mutually reachable.
// Intended for corridor-route zones where zone exits should connect by walking.
void RunZoneLineMutualReachabilityRegression(
	const std::string& zoneCanonName,
	const std::vector<std::string>& toZoneNameFilter = {});
