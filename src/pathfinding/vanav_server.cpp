#include "routing/world_route.h"
#include "route_request_utils.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

namespace {

struct ServerArgs {
    std::filesystem::path dbPath = "zone_graph.db";
    std::filesystem::path navMeshDir = "MSETs";
    std::string host = "127.0.0.1";
    int port = 8765;
};

struct ParsedHttpRequest {
    std::string method;
    std::string path;
    std::string body;
};

void PrintUsage(const char* exe) {
    std::cout
        << "Usage:\n"
        << "  " << exe << " [--db zone_graph.db] [--dir MSETs] [--host 127.0.0.1] [--port 8765]\n\n"
        << "API:\n"
        << "  POST /api\n"
        << "  JSON body with command field:\n"
        << "    {\"command\":\"PING\"}\n"
        << "    {\"command\":\"ZONE_NAME\",\"zone_id\":230}\n"
        << "    {\"command\":\"MATCH\",\"query\":\"Horst\",\"limit\":10}\n"
        << "    {\"command\":\"WORLD_ROUTE\",\"start_name\":\"Port Jeuno\",\"end_name\":\"Horst\",\"start_index\":-1,\"end_index\":0,\"start_x\":0.0,\"start_y\":0.0,\"start_z\":0.0,\"file_output\":true,\"smooth_follow\":true,\"follow_step\":5.0,\"follow_max\":2048}\n"
        << "    {\"command\":\"WORLD_ROUTE\",\"start_zone_id\":246,\"start_x\":10.0,\"start_y\":0.0,\"start_z\":-20.0,\"end_name\":\"Horst\"}\n";
}

ServerArgs ParseArgs(int argc, char** argv) {
    ServerArgs args;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if ((arg == "-h") || (arg == "--help")) {
            PrintUsage(argv[0]);
            std::exit(0);
        }
        if (arg == "--db" && i + 1 < argc) {
            args.dbPath = argv[++i];
        } else if (arg == "--dir" && i + 1 < argc) {
            args.navMeshDir = argv[++i];
        } else if (arg == "--host" && i + 1 < argc) {
            args.host = argv[++i];
        } else if (arg == "--port" && i + 1 < argc) {
            args.port = std::stoi(argv[++i]);
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            PrintUsage(argv[0]);
            std::exit(1);
        }
    }
    return args;
}

std::string JsonEscape(const std::string& in) {
    std::string out;
    out.reserve(in.size() + 16);
    for (char c : in) {
        switch (c) {
        case '\\': out += "\\\\"; break;
        case '"': out += "\\\""; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default: out += c; break;
        }
    }
    return out;
}

std::optional<std::string> ExtractJsonString(const std::string& body, const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    std::size_t pos = body.find(needle);
    if (pos == std::string::npos) {
        return std::nullopt;
    }
    pos = body.find(':', pos + needle.size());
    if (pos == std::string::npos) {
        return std::nullopt;
    }
    ++pos;
    while (pos < body.size() && std::isspace(static_cast<unsigned char>(body[pos]))) {
        ++pos;
    }
    if (pos >= body.size() || body[pos] != '"') {
        return std::nullopt;
    }
    ++pos;

    std::string value;
    bool escape = false;
    for (; pos < body.size(); ++pos) {
        const char c = body[pos];
        if (escape) {
            switch (c) {
            case 'n': value.push_back('\n'); break;
            case 'r': value.push_back('\r'); break;
            case 't': value.push_back('\t'); break;
            case '"': value.push_back('"'); break;
            case '\\': value.push_back('\\'); break;
            default: value.push_back(c); break;
            }
            escape = false;
            continue;
        }
        if (c == '\\') {
            escape = true;
            continue;
        }
        if (c == '"') {
            return value;
        }
        value.push_back(c);
    }

    return std::nullopt;
}

std::optional<int> ExtractJsonInt(const std::string& body, const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    std::size_t pos = body.find(needle);
    if (pos == std::string::npos) {
        return std::nullopt;
    }
    pos = body.find(':', pos + needle.size());
    if (pos == std::string::npos) {
        return std::nullopt;
    }
    ++pos;
    while (pos < body.size() && std::isspace(static_cast<unsigned char>(body[pos]))) {
        ++pos;
    }

    std::size_t end = pos;
    if (end < body.size() && (body[end] == '-' || body[end] == '+')) {
        ++end;
    }
    while (end < body.size() && std::isdigit(static_cast<unsigned char>(body[end]))) {
        ++end;
    }
    if (end == pos) {
        return std::nullopt;
    }

    try {
        return std::stoi(body.substr(pos, end - pos));
    } catch (...) {
        return std::nullopt;
    }
}

std::optional<float> ExtractJsonFloat(const std::string& body, const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    std::size_t pos = body.find(needle);
    if (pos == std::string::npos) {
        return std::nullopt;
    }
    pos = body.find(':', pos + needle.size());
    if (pos == std::string::npos) {
        return std::nullopt;
    }
    ++pos;
    while (pos < body.size() && std::isspace(static_cast<unsigned char>(body[pos]))) {
        ++pos;
    }

    std::size_t end = pos;
    if (end < body.size() && (body[end] == '-' || body[end] == '+')) {
        ++end;
    }
    bool hasDigit = false;
    while (end < body.size() && std::isdigit(static_cast<unsigned char>(body[end]))) {
        ++end;
        hasDigit = true;
    }
    if (end < body.size() && body[end] == '.') {
        ++end;
        while (end < body.size() && std::isdigit(static_cast<unsigned char>(body[end]))) {
            ++end;
            hasDigit = true;
        }
    }
    if (!hasDigit) {
        return std::nullopt;
    }

    try {
        return std::stof(body.substr(pos, end - pos));
    } catch (...) {
        return std::nullopt;
    }
}

bool ExtractJsonBool(const std::string& body, const std::string& key, bool defaultValue) {
    const std::string needle = "\"" + key + "\"";
    std::size_t pos = body.find(needle);
    if (pos == std::string::npos) {
        return defaultValue;
    }
    pos = body.find(':', pos + needle.size());
    if (pos == std::string::npos) {
        return defaultValue;
    }
    ++pos;
    while (pos < body.size() && std::isspace(static_cast<unsigned char>(body[pos]))) {
        ++pos;
    }
    if (body.compare(pos, 4, "true") == 0) {
        return true;
    }
    if (body.compare(pos, 5, "false") == 0) {
        return false;
    }
    return defaultValue;
}

bool BuildWorldRouteOutput(
    const WorldGraph& graph,
    const std::filesystem::path& navMeshDir,
    const std::optional<std::string>& startQuery,
    const std::string& endQuery,
    int startIndex,
    int endIndex,
    const std::optional<std::array<float, 3>>& startCoords,
    const std::optional<int>& startZoneId,
    bool fileOutput,
    const WorldPathOptions& pathOptions,
    std::string* outText,
    std::string* outError)
{
    WorldTarget start;
    WorldTarget end;

    if (startQuery && !startQuery->empty()) {
        if (!ResolveTargetForRouteRequest(graph, *startQuery, startIndex, "start", &start, outError)) {
            return false;
        }
    } else {
        if (!startCoords || !startZoneId) {
            if (outError) {
                *outError = "WORLD_ROUTE requires start_name, or start_zone_id with start_x/start_y/start_z";
            }
            return false;
        }
        const std::optional<std::string> zoneName = LookupZoneNameById(graph, *startZoneId);
        if (!zoneName) {
            if (outError) {
                *outError = "unknown start zone id";
            }
            return false;
        }

        start.npc.zoneId = *startZoneId;
        start.npc.zoneName = *zoneName;
        start.npc.name = "Start Position";
        start.npc.posX = (*startCoords)[0];
        start.npc.posY = (*startCoords)[1];
        start.npc.posZ = (*startCoords)[2];
        start.matchedLabel = "start coordinates";
        start.matchKind = "coords";
        start.matchScore = 10000;
    }

    if (startCoords) {
        start.npc.posX = (*startCoords)[0];
        start.npc.posY = (*startCoords)[1];
        start.npc.posZ = (*startCoords)[2];
    }

    if (!ResolveTargetForRouteRequest(graph, endQuery, endIndex, "end", &end, outError)) {
        return false;
    }

    std::vector<std::string> warnings;
    const std::optional<WorldRoute> route = FindWorldRoute(
        graph,
        start,
        end,
        &warnings,
        navMeshDir,
        pathOptions);
    if (!route) {
        if (outError) {
            std::ostringstream msg;
            msg << "No world route found.";
            for (const std::string& warning : warnings) {
                msg << "\\nwarning: " << warning;
            }
            *outError = msg.str();
        }
        return false;
    }

    std::ostringstream capture;
    std::streambuf* oldBuf = std::cout.rdbuf(capture.rdbuf());
    PrintWorldRoute(*route, graph, navMeshDir, fileOutput, false, pathOptions, &warnings);
    std::cout.rdbuf(oldBuf);

    for (const std::string& warning : warnings) {
        capture << "warning: " << warning << '\n';
    }

    if (outText) {
        *outText = capture.str();
    }
    return true;
}

std::string MakeJsonOk(const std::string& payloadFieldJson) {
    return std::string("{\"ok\":true,") + payloadFieldJson + "}";
}

std::string MakeJsonError(const std::string& message) {
    return std::string("{\"ok\":false,\"error\":\"") + JsonEscape(message) + "\"}";
}

std::string ProcessApiRequest(
    const WorldGraph& graph,
    const std::filesystem::path& navMeshDir,
    const std::string& body)
{
    const std::optional<std::string> command = ExtractJsonString(body, "command");
    if (!command || command->empty()) {
        return MakeJsonError("missing command");
    }

    if (*command == "PING") {
        return MakeJsonOk("\"result\":\"PONG\"");
    }

    if (*command == "ZONE_NAME") {
        const std::optional<int> zoneId = ExtractJsonInt(body, "zone_id");
        if (!zoneId) {
            return MakeJsonError("ZONE_NAME requires zone_id");
        }
        const std::optional<std::string> zoneName = LookupZoneNameById(graph, *zoneId);
        if (!zoneName) {
            return MakeJsonError("unknown zone id");
        }
        return MakeJsonOk(std::string("\"zone_name\":\"") + JsonEscape(*zoneName) + "\"");
    }

    if (*command == "MATCH") {
        const std::optional<std::string> query = ExtractJsonString(body, "query");
        if (!query) {
            return MakeJsonError("MATCH requires query");
        }
        int limit = 10;
        if (const std::optional<int> parsedLimit = ExtractJsonInt(body, "limit")) {
            limit = std::max(1, *parsedLimit);
        }
        const std::vector<WorldTargetMatch> matches = FindWorldTargetMatches(graph, *query, static_cast<std::size_t>(limit));

        std::ostringstream out;
        out << "{\"ok\":true,\"matches\":[";
        for (std::size_t i = 0; i < matches.size(); ++i) {
            const WorldTargetMatch& m = matches[i];
            if (i > 0) {
                out << ',';
            }
            out << "{"
                << "\"index\":" << i << ','
                << "\"score\":" << m.matchScore << ','
                << "\"kind\":\"" << JsonEscape(m.matchKind) << "\"," 
                << "\"zone_name\":\"" << JsonEscape(m.npc.zoneName) << "\"," 
                << "\"name\":\"" << JsonEscape(m.npc.name) << "\"," 
                << "\"matched_label\":\"" << JsonEscape(m.matchedLabel) << "\"," 
                << "\"zone_id\":" << m.npc.zoneId << ','
                << "\"pos_x\":" << m.npc.posX << ','
                << "\"pos_y\":" << m.npc.posY << ','
                << "\"pos_z\":" << m.npc.posZ << ','
                << "\"npcid\":" << m.npc.npcid
                << "}";
        }
        out << "]}";
        return out.str();
    }

    if (*command == "WORLD_ROUTE") {
        const std::optional<std::string> start = ExtractJsonString(body, "start_name");
        const std::optional<std::string> end = ExtractJsonString(body, "end_name");
        if (!end) {
            return MakeJsonError("WORLD_ROUTE requires end_name");
        }

        const std::optional<float> startX = ExtractJsonFloat(body, "start_x");
        const std::optional<float> startY = ExtractJsonFloat(body, "start_y");
        const std::optional<float> startZ = ExtractJsonFloat(body, "start_z");
        const bool hasAnyStartCoord = startX.has_value() || startY.has_value() || startZ.has_value();
        const bool hasAllStartCoords = startX.has_value() && startY.has_value() && startZ.has_value();
        if (hasAnyStartCoord && !hasAllStartCoords) {
            return MakeJsonError("WORLD_ROUTE requires all of start_x/start_y/start_z when any are provided");
        }

        const std::optional<int> startZoneId = ExtractJsonInt(body, "start_zone_id");
        if (!start && !hasAllStartCoords) {
            return MakeJsonError("WORLD_ROUTE requires start_name, or start_zone_id with start_x/start_y/start_z");
        }
        if (!start && !startZoneId) {
            return MakeJsonError("WORLD_ROUTE with coordinate start requires start_zone_id");
        }

        std::optional<std::array<float, 3>> startCoords;
        if (hasAllStartCoords) {
            startCoords = std::array<float, 3>{*startX, *startY, *startZ};
        }

        const int startIndex = ExtractJsonInt(body, "start_index").value_or(-1);
        const int endIndex = ExtractJsonInt(body, "end_index").value_or(-1);
        const bool fileOutput = ExtractJsonBool(body, "file_output", true);
        const bool smoothFollow = ExtractJsonBool(body, "smooth_follow", false);

        WorldPathOptions pathOptions;
        pathOptions.smoothFollow = smoothFollow;
        if (const std::optional<float> followStep = ExtractJsonFloat(body, "follow_step")) {
            pathOptions.followStepSize = std::max(0.05f, *followStep);
        }
        if (const std::optional<int> followMax = ExtractJsonInt(body, "follow_max")) {
            pathOptions.followMaxPoints = std::max(8, *followMax);
        }

        std::string routeText;
        std::string routeError;
        if (!BuildWorldRouteOutput(graph,
                                   navMeshDir,
                                   start,
                                   *end,
                                   startIndex,
                                   endIndex,
                                   startCoords,
                                   startZoneId,
                                   fileOutput,
                                   pathOptions,
                                   &routeText,
                                   &routeError)) {
            return MakeJsonError(routeError.empty() ? "world route failed" : routeError);
        }

        return MakeJsonOk(std::string("\"route_text\":\"") + JsonEscape(routeText) + "\"");
    }

    return MakeJsonError("unknown command");
}

bool ReadHttpRequest(int clientFd, ParsedHttpRequest* outReq, std::string* outErr) {
    std::string request;
    std::array<char, 4096> buf{};

    std::size_t headerEnd = std::string::npos;
    while (true) {
        const ssize_t n = recv(clientFd, buf.data(), buf.size(), 0);
        if (n <= 0) {
            if (outErr) {
                *outErr = "failed to read request";
            }
            return false;
        }
        request.append(buf.data(), static_cast<std::size_t>(n));
        headerEnd = request.find("\r\n\r\n");
        if (headerEnd != std::string::npos) {
            break;
        }
        if (request.size() > 1 << 20) {
            if (outErr) {
                *outErr = "request too large";
            }
            return false;
        }
    }

    const std::string header = request.substr(0, headerEnd);
    std::istringstream hs(header);

    std::string requestLine;
    if (!std::getline(hs, requestLine)) {
        if (outErr) {
            *outErr = "missing request line";
        }
        return false;
    }
    if (!requestLine.empty() && requestLine.back() == '\r') {
        requestLine.pop_back();
    }

    std::istringstream rl(requestLine);
    std::string method;
    std::string path;
    std::string version;
    rl >> method >> path >> version;
    if (method.empty() || path.empty()) {
        if (outErr) {
            *outErr = "invalid request line";
        }
        return false;
    }

    std::size_t contentLength = 0;
    std::string line;
    while (std::getline(hs, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        const std::string key = "Content-Length:";
        if (line.rfind(key, 0) == 0) {
            try {
                contentLength = static_cast<std::size_t>(std::stoul(line.substr(key.size())));
            } catch (...) {
                if (outErr) {
                    *outErr = "invalid Content-Length";
                }
                return false;
            }
        }
    }

    const std::size_t bodyStart = headerEnd + 4;
    while (request.size() - bodyStart < contentLength) {
        const ssize_t n = recv(clientFd, buf.data(), buf.size(), 0);
        if (n <= 0) {
            if (outErr) {
                *outErr = "truncated request body";
            }
            return false;
        }
        request.append(buf.data(), static_cast<std::size_t>(n));
    }

    if (outReq) {
        outReq->method = method;
        outReq->path = path;
        outReq->body = request.substr(bodyStart, contentLength);
    }
    return true;
}

void SendHttpResponse(int clientFd, int status, const std::string& reason, const std::string& bodyJson) {
    std::ostringstream out;
    out << "HTTP/1.1 " << status << " " << reason << "\r\n"
        << "Content-Type: application/json\r\n"
        << "Content-Length: " << bodyJson.size() << "\r\n"
        << "Connection: close\r\n\r\n"
        << bodyJson;
    const std::string payload = out.str();
    send(clientFd, payload.data(), payload.size(), 0);
}

int RunServer(const ServerArgs& args, const WorldGraph& graph) {
    if (args.host != "127.0.0.1" && args.host != "localhost") {
        std::cerr << "Only --host 127.0.0.1 is supported for safety.\n";
        return 1;
    }

    int serverFd = socket(AF_INET, SOCK_STREAM, 0);
    if (serverFd < 0) {
        std::cerr << "socket() failed: " << std::strerror(errno) << "\n";
        return 1;
    }

    int opt = 1;
    setsockopt(serverFd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(args.port));
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    if (bind(serverFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "bind() failed: " << std::strerror(errno) << "\n";
        close(serverFd);
        return 1;
    }

    if (listen(serverFd, 16) != 0) {
        std::cerr << "listen() failed: " << std::strerror(errno) << "\n";
        close(serverFd);
        return 1;
    }

    std::cout << "vanav_server listening on 127.0.0.1:" << args.port << "\n";

    while (true) {
        int clientFd = accept(serverFd, nullptr, nullptr);
        if (clientFd < 0) {
            continue;
        }

        ParsedHttpRequest req;
        std::string readErr;
        if (!ReadHttpRequest(clientFd, &req, &readErr)) {
            SendHttpResponse(clientFd, 400, "Bad Request", MakeJsonError(readErr));
            close(clientFd);
            continue;
        }

        if (req.method != "POST") {
            SendHttpResponse(clientFd, 405, "Method Not Allowed", MakeJsonError("only POST is supported"));
            close(clientFd);
            continue;
        }
        if (req.path != "/api") {
            SendHttpResponse(clientFd, 404, "Not Found", MakeJsonError("unknown endpoint"));
            close(clientFd);
            continue;
        }

        const std::string response = ProcessApiRequest(graph, args.navMeshDir, req.body);
        SendHttpResponse(clientFd, 200, "OK", response);
        close(clientFd);
    }

    close(serverFd);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const ServerArgs args = ParseArgs(argc, argv);

    WorldGraph graph;
    std::string loadError;
    if (!LoadWorldGraph(args.dbPath, &graph, &loadError)) {
        std::cerr << "Failed to load world graph from " << args.dbPath << ": " << loadError << "\n";
        return 1;
    }

    // World graph is loaded once and treated as immutable while serving requests.
    return RunServer(args, graph);
}
