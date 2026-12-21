#include "navmesh_debug_tool.h"

#include <DetourAlloc.h>
#include <json/json.h>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace debugtool {

void PrintDebugUsage(const char* exeName, const char* meshLabel, std::ostream& out) {
    out
        << "Usage:\n"
        << "  " << exeName << " <" << meshLabel << "> --components [--json] [--json-out path]\n"
        << "  " << exeName << " <" << meshLabel << "> --point x,y,z [--point x,y,z ...] [--json]\n"
        << "  " << exeName << " <" << meshLabel << "> --from x,y,z --to x,y,z --diagnose-gap [--json]\n\n"
        << "Options:\n"
        << "  --components         Enumerate connected polygon components\n"
        << "  --point x,y,z        Label coordinate by snapped polygon + component id (repeatable)\n"
        << "  --from x,y,z         Diagnose start coordinate\n"
        << "  --to x,y,z           Diagnose end coordinate\n"
        << "  --diagnose-gap       Run local blocker diagnosis for from/to pair\n"
        << "  --json               Emit JSON to stdout\n"
        << "  --json-out <path>    Also write JSON to file\n";
}

bool ParseDebugArgs(
    int argc,
    char** argv,
    const char* meshLabel,
    const ParseVec3Fn& parseVec3,
    DebugArgs* out,
    std::ostream& err)
{
    if (argc < 2) {
        err << "Missing required <" << meshLabel << "> mesh path.\n";
        return false;
    }

    if (argv[1][0] == '-') {
        err << "First argument must be <" << meshLabel << "> mesh path; options come after it.\n";
        return false;
    }

    out->meshPath = argv[1];
    bool diagnoseGap = false;

    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--components") {
            out->components = true;
        } else if (arg == "--json") {
            out->json = true;
        } else if (arg == "--json-out" && i + 1 < argc) {
            out->jsonOutPath = argv[++i];
        } else if (arg == "--point" && i + 1 < argc) {
            std::array<float, 3> p{};
            if (!parseVec3(argv[++i], p.data())) {
                err << "Failed to parse --point value: " << argv[i] << '\n';
                return false;
            }
            out->points.push_back(p);
        } else if (arg == "--from" && i + 1 < argc) {
            if (!parseVec3(argv[++i], out->from)) {
                err << "Failed to parse --from value: " << argv[i] << '\n';
                return false;
            }
            out->hasFrom = true;
        } else if (arg == "--to" && i + 1 < argc) {
            if (!parseVec3(argv[++i], out->to)) {
                err << "Failed to parse --to value: " << argv[i] << '\n';
                return false;
            }
            out->hasTo = true;
        } else if (arg == "--diagnose-gap") {
            diagnoseGap = true;
        } else {
            err << "Unknown argument: " << arg << '\n';
            return false;
        }
    }

    if (out->points.empty() && !out->components && !diagnoseGap) {
        out->components = true;
    }

    if (diagnoseGap && (!out->hasFrom || !out->hasTo)) {
        err << "--diagnose-gap requires --from and --to.\n";
        return false;
    }

    return true;
}

std::string Vec3Text(const float v[3]) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "(" << v[0] << ", " << v[1] << ", " << v[2] << ")";
    return oss.str();
}

std::string BuildJsonReport(
    const std::filesystem::path& meshPath,
    const debugnav::ConnectivityIndex& index,
    bool includeComponents,
    const std::vector<debugnav::PointComponentLabel>& pointLabels,
    const std::optional<debugnav::GapDiagnosis>& diagnosis)
{
    Json::Value report(Json::objectValue);
    report["mesh"] = meshPath.string();
    report["walkable_poly_count"] = Json::UInt64(index.walkablePolyCount);
    report["component_count"] = Json::UInt64(index.components.size());

    if (!includeComponents) {
        report["components"] = Json::nullValue;
    } else {
        Json::Value components(Json::arrayValue);
        for (const auto& c : index.components) {
            Json::Value component(Json::objectValue);
            component["id"] = c.componentId;
            component["poly_count"] = c.polyCount;
            component["bounds_min"] = Json::arrayValue;
            component["bounds_min"].append(c.minBounds[0]);
            component["bounds_min"].append(c.minBounds[1]);
            component["bounds_min"].append(c.minBounds[2]);
            component["bounds_max"] = Json::arrayValue;
            component["bounds_max"].append(c.maxBounds[0]);
            component["bounds_max"].append(c.maxBounds[1]);
            component["bounds_max"].append(c.maxBounds[2]);
            component["centroid"] = Json::arrayValue;
            component["centroid"].append(c.centroid[0]);
            component["centroid"].append(c.centroid[1]);
            component["centroid"].append(c.centroid[2]);
            components.append(component);
        }
        report["components"] = components;
    }

    Json::Value labels(Json::arrayValue);
    for (const auto& p : pointLabels) {
        Json::Value label(Json::objectValue);
        label["input"] = Json::arrayValue;
        label["input"].append(p.input[0]);
        label["input"].append(p.input[1]);
        label["input"].append(p.input[2]);
        label["on_mesh"] = p.onMesh;
        label["snapped"] = Json::arrayValue;
        label["snapped"].append(p.snapped[0]);
        label["snapped"].append(p.snapped[1]);
        label["snapped"].append(p.snapped[2]);
        label["component_id"] = p.componentId;
        label["snap_distance"] = p.snapDistance;
        labels.append(label);
    }
    report["point_labels"] = labels;

    if (diagnosis.has_value()) {
        const auto& d = *diagnosis;
        Json::Value gap(Json::objectValue);
        gap["same_component"] = d.sameComponent;
        gap["sampled_points"] = d.sampledPoints;
        gap["max_slope_deg"] = d.maxSlopeDeg;
        gap["max_step_height"] = d.maxStepHeight;
        gap["min_wall_distance"] = d.minWallDistance;
        gap["sampled_component_path"] = Json::arrayValue;
        for (const auto componentId : d.sampledComponentPath) {
            gap["sampled_component_path"].append(componentId);
        }
        gap["reasons"] = Json::arrayValue;
        for (const auto& r : d.reasons) {
            Json::Value reason(Json::objectValue);
            reason["kind"] = r.kind;
            reason["measured"] = r.measured;
            reason["suggested_threshold"] = r.suggestedThreshold;
            reason["detail"] = r.detail;
            gap["reasons"].append(reason);
        }
        report["diagnose_gap"] = gap;
    }

    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    return Json::writeString(builder, report) + "\n";
}

int RunDebugTool(
    const DebugArgs& args,
    const LoadNavMeshFn& loadNavMesh,
    std::ostream& out,
    std::ostream& err)
{
    if (!std::filesystem::exists(args.meshPath)) {
        err << "Input does not exist: " << args.meshPath << '\n';
        return 1;
    }

    dtNavMesh* navMesh = nullptr;
    if (!loadNavMesh(args.meshPath, &navMesh)) {
        return 1;
    }

    const debugnav::ConnectivityIndex index = debugnav::BuildConnectivityIndex(navMesh);

    std::vector<debugnav::PointComponentLabel> labels;
    labels.reserve(args.points.size());
    for (const auto& p : args.points) {
        labels.push_back(debugnav::LabelPointOnNavMesh(navMesh, index, p.data()));
    }

    std::optional<debugnav::GapDiagnosis> diagnosis;
    if (args.hasFrom && args.hasTo) {
        diagnosis = debugnav::DiagnosePointGap(navMesh, index, args.from, args.to);
    }

    if (!args.json) {
        out << "Mesh: " << args.meshPath << '\n';
        out << "Walkable polys: " << index.walkablePolyCount << '\n';
        out << "Components: " << index.components.size() << "\n\n";

        if (args.components) {
            out << "== Connected Components ==\n";
            for (const auto& c : index.components) {
                out << "  [component " << c.componentId << "]"
                    << " polys=" << c.polyCount
                    << " bounds_min=" << Vec3Text(c.minBounds)
                    << " bounds_max=" << Vec3Text(c.maxBounds)
                    << " centroid=" << Vec3Text(c.centroid)
                    << '\n';
            }
            out << '\n';
        }

        if (!labels.empty()) {
            out << "== Point Component Labels ==\n";
            for (const auto& p : labels) {
                out << "  point " << Vec3Text(p.input) << " -> ";
                if (!p.onMesh) {
                    out << "OFF_MESH\n";
                    continue;
                }
                out << "component=" << p.componentId
                    << " snapped=" << Vec3Text(p.snapped)
                    << " snap_dist=" << std::fixed << std::setprecision(3) << p.snapDistance
                    << " poly_ref=" << p.polyRef
                    << '\n';
            }
            out << '\n';
        }

        if (diagnosis.has_value()) {
            const auto& d = *diagnosis;
            out << "== Diagnose Gap ==\n";
            out << "  start_component=" << d.start.componentId
                << " end_component=" << d.end.componentId
                << " same_component=" << (d.sameComponent ? "yes" : "no") << '\n';
            out << "  sampled_points=" << d.sampledPoints
                << " max_slope_deg=" << std::fixed << std::setprecision(2) << d.maxSlopeDeg
                << " max_step_height=" << d.maxStepHeight
                << " min_wall_distance=" << d.minWallDistance
                << '\n';
            out << "  sampled_component_path=";
            for (std::size_t i = 0; i < d.sampledComponentPath.size(); ++i) {
                out << d.sampledComponentPath[i];
                if (i + 1 < d.sampledComponentPath.size()) out << " -> ";
            }
            out << '\n';
            out << "  reasons:\n";
            for (const auto& r : d.reasons) {
                out << "    - " << r.kind
                    << " measured=" << r.measured
                    << " suggested_threshold=" << r.suggestedThreshold
                    << " detail=\"" << r.detail << "\"\n";
            }
        }
    }

    if (args.json || !args.jsonOutPath.empty()) {
        const std::string json = BuildJsonReport(args.meshPath, index, args.components, labels, diagnosis);
        if (args.json) {
            out << json;
        }
        if (!args.jsonOutPath.empty()) {
            std::ofstream jsonOut(args.jsonOutPath);
            if (!jsonOut) {
                err << "Failed to write JSON output: " << args.jsonOutPath << '\n';
                dtFreeNavMesh(navMesh);
                return 1;
            }
            jsonOut << json;
        }
    }

    dtFreeNavMesh(navMesh);
    return 0;
}

} // namespace debugtool
