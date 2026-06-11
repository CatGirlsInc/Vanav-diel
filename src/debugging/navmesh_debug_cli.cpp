#include "navmesh_debug_tool.h"
#include "routing/zone_route.h"

#include <DetourNavMesh.h>

#include <filesystem>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    const auto parseVec3 = [](const std::string& s, float out[3]) {
        return ParseVec3(s, out);
    };
    const auto loadMesh = [](const std::filesystem::path& meshPath, dtNavMesh** outNavMesh) {
        return BuildNavMeshFromFfxiBin(meshPath, outNavMesh);
    };

    debugtool::DebugArgs args;
    if (!debugtool::ParseDebugArgs(argc, argv, "zone.bin", parseVec3, &args, std::cerr)) {
        debugtool::PrintDebugUsage(argv[0], "zone.bin", std::cout);
        return 1;
    }

    return debugtool::RunDebugTool(args, loadMesh, std::cout, std::cerr);
}
