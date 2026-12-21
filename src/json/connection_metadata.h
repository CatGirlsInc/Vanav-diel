#pragma once

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace vanav::json {

struct ZoneConnection {
    std::array<float, 3> from{};
    std::array<float, 3> to{};
    std::string label;
    std::string toZoneName;
};

struct ZoneConnectionData {
    int zoneId = 0;
    std::string zoneName;
    std::vector<ZoneConnection> connections;
};

bool LoadZoneConnectionMetadata(
    const std::filesystem::path& path,
    ZoneConnectionData* out,
    std::string* error = nullptr);

} // namespace vanav::json