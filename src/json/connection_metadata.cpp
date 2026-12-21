#include "json/connection_metadata.h"

#include <json/json.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <utility>

namespace vanav::json {
namespace {

void SetError(std::string* error, const std::string& message)
{
    if (error) *error = message;
}

bool ReadVec3(
    const Json::Value& value,
    const char* field,
    std::array<float, 3>* out,
    std::string* error)
{
    if (!value.isArray() || value.size() != 3) {
        SetError(error, std::string(field) + " must be an array of three numbers");
        return false;
    }

    for (Json::ArrayIndex i = 0; i < 3; ++i) {
        if (!value[i].isNumeric()) {
            SetError(error, std::string(field) + " must contain only numbers");
            return false;
        }
        const double coordinate = value[i].asDouble();
        if (!std::isfinite(coordinate) ||
            coordinate < -std::numeric_limits<float>::max() ||
            coordinate > std::numeric_limits<float>::max()) {
            SetError(error, std::string(field) + " contains a value outside float range");
            return false;
        }
        (*out)[i] = static_cast<float>(coordinate);
    }
    return true;
}

} // namespace

bool LoadZoneConnectionMetadata(
    const std::filesystem::path& path,
    ZoneConnectionData* out,
    std::string* error)
{
    if (!out) {
        SetError(error, "output metadata pointer is null");
        return false;
    }

    std::ifstream input(path);
    if (!input) {
        SetError(error, "unable to open " + path.string());
        return false;
    }

    Json::CharReaderBuilder builder;
    builder["collectComments"] = false;
    Json::Value document;
    JSONCPP_STRING parseErrors;
    if (!Json::parseFromStream(builder, input, &document, &parseErrors)) {
        SetError(error, "invalid JSON in " + path.string() + ": " + parseErrors);
        return false;
    }
    if (!document.isObject()) {
        SetError(error, "connection metadata root must be an object");
        return false;
    }
    if (!document["zone_id"].isInt() || !document["zone_name"].isString()) {
        SetError(error, "connection metadata requires integer zone_id and string zone_name");
        return false;
    }
    if (!document["off_mesh_connections"].isArray()) {
        SetError(error, "connection metadata requires off_mesh_connections array");
        return false;
    }

    ZoneConnectionData parsed;
    parsed.zoneId = document["zone_id"].asInt();
    parsed.zoneName = document["zone_name"].asString();
    for (Json::ArrayIndex i = 0; i < document["off_mesh_connections"].size(); ++i) {
        const Json::Value& value = document["off_mesh_connections"][i];
        if (!value.isObject()) {
            SetError(error, "off_mesh_connections entries must be objects");
            return false;
        }

        ZoneConnection connection;
        if (!ReadVec3(value["from_pos"], "from_pos", &connection.from, error) ||
            !ReadVec3(value["to_pos"], "to_pos", &connection.to, error)) {
            return false;
        }
        if (value.isMember("label") && !value["label"].isString()) {
            SetError(error, "label must be a string");
            return false;
        }
        if (value.isMember("to_zone_name") && !value["to_zone_name"].isString()) {
            SetError(error, "to_zone_name must be a string");
            return false;
        }
        connection.label = value.get("label", "").asString();
        connection.toZoneName = value.get("to_zone_name", "").asString();
        parsed.connections.push_back(std::move(connection));
    }

    *out = std::move(parsed);
    return true;
}

} // namespace vanav::json