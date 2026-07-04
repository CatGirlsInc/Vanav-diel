#pragma once

#include "routing/world_route.h"

#include <optional>
#include <string>
#include <vector>

std::vector<std::string> SplitTabFields(const std::string& line);
std::string SanitizeTabField(std::string value);
bool IsAmbiguousTopMatches(const std::vector<WorldTargetMatch>& matches);
std::string FormatMatchListText(const std::string& query, const std::vector<WorldTargetMatch>& matches);
std::optional<std::string> LookupZoneNameById(const WorldGraph& graph, int zoneId);

bool ResolveTargetForRouteRequest(
    const WorldGraph& graph,
    const std::string& query,
    int forcedIndex,
    const char* role,
    WorldTarget* outTarget,
    std::string* outError);