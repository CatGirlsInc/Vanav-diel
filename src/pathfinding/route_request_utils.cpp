#include "route_request_utils.h"

#include <algorithm>
#include <sstream>

std::vector<std::string> SplitTabFields(const std::string& line) {
    std::vector<std::string> parts;
    std::size_t start = 0;
    while (start <= line.size()) {
        const std::size_t tab = line.find('\t', start);
        if (tab == std::string::npos) {
            parts.push_back(line.substr(start));
            break;
        }
        parts.push_back(line.substr(start, tab - start));
        start = tab + 1;
    }
    return parts;
}

std::string SanitizeTabField(std::string value) {
    std::replace(value.begin(), value.end(), '\t', ' ');
    std::replace(value.begin(), value.end(), '\r', ' ');
    std::replace(value.begin(), value.end(), '\n', ' ');
    return value;
}

bool IsAmbiguousTopMatches(const std::vector<WorldTargetMatch>& matches) {
    if (matches.size() < 2) {
        return false;
    }
    const int best = matches[0].matchScore;
    const int second = matches[1].matchScore;
    if (second == best) {
        return true;
    }
    return second >= best - 500 && best < 9000;
}

std::string FormatMatchListText(const std::string& query, const std::vector<WorldTargetMatch>& matches) {
    std::ostringstream out;
    out << "Ambiguous match for \"" << query << "\". Top candidates:\n";
    for (std::size_t i = 0; i < matches.size(); ++i) {
        const WorldTargetMatch& m = matches[i];
        out << "  [" << i << "] " << m.npc.zoneName << " - " << m.npc.name
            << " at (" << m.npc.posX << ", " << m.npc.posY << ", " << m.npc.posZ << ")"
            << " (label=\"" << m.matchedLabel << "\", kind=" << m.matchKind
            << ", score=" << m.matchScore << ")\n";
    }
    out << "Use --start-index/--end-index to resolve ambiguity.\n";
    return out.str();
}

std::optional<std::string> LookupZoneNameById(const WorldGraph& graph, int zoneId)
{
    const auto it = graph.zonesById.find(zoneId);
    if (it == graph.zonesById.end()) {
        return std::nullopt;
    }
    return it->second.name;
}

bool ResolveTargetForRouteRequest(
    const WorldGraph& graph,
    const std::string& query,
    int forcedIndex,
    const char* role,
    WorldTarget* outTarget,
    std::string* outError)
{
    const std::size_t maxMatches = forcedIndex >= 0
        ? static_cast<std::size_t>(forcedIndex) + 1
        : 20;
    const std::vector<WorldTargetMatch> matches = FindWorldTargetMatches(graph, query, maxMatches);
    if (matches.empty()) {
        if (outError) {
            std::ostringstream msg;
            msg << "No " << role << " target matched query: " << query;
            *outError = msg.str();
        }
        return false;
    }

    if (forcedIndex >= 0) {
        const std::size_t idx = static_cast<std::size_t>(forcedIndex);
        if (idx >= matches.size()) {
            if (outError) {
                std::ostringstream msg;
                msg << role << " index out of range: " << forcedIndex << " (max " << (matches.size() - 1) << ")";
                *outError = msg.str();
            }
            return false;
        }
        if (outTarget) {
            *outTarget = matches[idx];
        }
        return true;
    }

    if (IsAmbiguousTopMatches(matches)) {
        if (outError) {
            *outError = FormatMatchListText(query, matches);
        }
        return false;
    }

    if (outTarget) {
        *outTarget = matches.front();
    }
    return true;
}