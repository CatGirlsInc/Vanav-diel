#include "mesh_io.h"

#include <DetourNavMesh.h>

#include <cstdlib>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

// ── OBJ loader ───────────────────────────────────────────────────────────────

namespace {

bool TriangulateFace(const std::vector<int>& face, const std::vector<float>& verts,
                     std::vector<int>& tris)
{
    if (face.size() == 3) {
        tris.insert(tris.end(), face.begin(), face.end());
        return true;
    }

    double normal[3] = {};
    for (std::size_t i = 0; i < face.size(); ++i) {
        const float* a = &verts[face[i] * 3];
        const float* b = &verts[face[(i + 1) % face.size()] * 3];
        normal[0] += (a[1] - b[1]) * (a[2] + b[2]);
        normal[1] += (a[2] - b[2]) * (a[0] + b[0]);
        normal[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    int drop = 0;
    if (std::fabs(normal[1]) > std::fabs(normal[drop])) drop = 1;
    if (std::fabs(normal[2]) > std::fabs(normal[drop])) drop = 2;
    if (std::fabs(normal[drop]) < 1e-12) return false;
    const int u = (drop + 1) % 3;
    const int v = (drop + 2) % 3;
    auto cross = [&](int a, int b, int c) {
        const float* p = &verts[a * 3];
        const float* q = &verts[b * 3];
        const float* r = &verts[c * 3];
        return (static_cast<double>(q[u]) - p[u]) * (r[v] - p[v]) -
               (static_cast<double>(q[v]) - p[v]) * (r[u] - p[u]);
    };
    const double sign = normal[drop] > 0.0 ? 1.0 : -1.0;
    std::vector<int> remaining = face;
    while (remaining.size() > 3) {
        bool clipped = false;
        for (std::size_t i = 0; i < remaining.size(); ++i) {
            const int a = remaining[(i + remaining.size() - 1) % remaining.size()];
            const int b = remaining[i];
            const int c = remaining[(i + 1) % remaining.size()];
            if (sign * cross(a, b, c) <= 1e-12) continue;
            bool contains = false;
            for (const int p : remaining) {
                if (p == a || p == b || p == c) continue;
                if (sign * cross(a, b, p) >= -1e-12 &&
                    sign * cross(b, c, p) >= -1e-12 &&
                    sign * cross(c, a, p) >= -1e-12) {
                    contains = true;
                    break;
                }
            }
            if (contains) continue;
            tris.insert(tris.end(), {a, b, c});
            remaining.erase(remaining.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) return false;
    }
    tris.insert(tris.end(), remaining.begin(), remaining.end());
    return true;
}

} // namespace

bool LoadObj(const std::filesystem::path& path, ObjMesh& mesh)
{
    std::ifstream f(path);
    if (!f) {
        std::cerr << "Cannot open: " << path << '\n';
        return false;
    }

    ObjMesh loaded;
    std::string line;
    std::size_t lineNumber = 0;
    while (std::getline(f, line)) {
        ++lineNumber;
        if (line.empty() || line[0] == '#') continue;

        std::istringstream ss(line);
        std::string token;
        ss >> token;

        if (token == "v") {
            float x, y, z;
            if (!(ss >> x >> y >> z) || !std::isfinite(x) ||
                !std::isfinite(y) || !std::isfinite(z)) {
                std::cerr << "Invalid vertex at " << path << ":" << lineNumber << '\n';
                return false;
            }
            loaded.verts.insert(loaded.verts.end(), {x, y, z});
        } else if (token == "f") {
            // Face indices are 1-based in OBJ; support "v", "v/vt", "v/vt/vn".
            std::vector<int> idxs;
            std::string faceToken;
            while (ss >> faceToken) {
                if (faceToken[0] == '#') break;
                const std::string indexText = faceToken.substr(0, faceToken.find('/'));
                int idx = 0;
                const char* begin = indexText.data();
                if (!indexText.empty() && indexText[0] == '+') ++begin;
                const auto parsed = std::from_chars(begin,
                                                     indexText.data() + indexText.size(), idx);
                const auto vertexCount = static_cast<int>(loaded.verts.size() / 3);
                if (parsed.ec != std::errc{} || parsed.ptr != indexText.data() + indexText.size() ||
                    idx == 0 || idx > vertexCount || idx < -vertexCount) {
                    std::cerr << "Invalid face index at " << path << ":" << lineNumber << '\n';
                    return false;
                }
                idxs.push_back(idx > 0 ? idx - 1 : vertexCount + idx);
            }
            if (idxs.size() < 3 || !TriangulateFace(idxs, loaded.verts, loaded.tris)) {
                std::cerr << "Invalid or non-triangulable face at " << path
                          << ":" << lineNumber << '\n';
                return false;
            }
        }
        // Ignore: mtllib, vt, vn, s, o, g, ...
    }

    if (f.bad() || loaded.verts.empty() || loaded.tris.empty()) {
        std::cerr << "No geometry in " << path << '\n';
        return false;
    }

    mesh = std::move(loaded);
    return true;
}

// ── MSET serialiser ──────────────────────────────────────────────────────────

bool WriteMset(const std::filesystem::path& outPath, const dtNavMesh* navMesh)
{
    std::ofstream f(outPath, std::ios::binary);
    if (!f) {
        std::cerr << "Cannot create: " << outPath << '\n';
        return false;
    }

    const dtNavMeshParams* p = navMesh->getParams();

    int numTiles = 0;
    for (int i = 0; i < navMesh->getMaxTiles(); ++i) {
        const dtMeshTile* t = navMesh->getTile(i);
        if (t && t->header && t->dataSize > 0) ++numTiles;
    }

    MsetHeader hdr{};
    hdr.magic      = kMsetMagic;
    hdr.version    = kMsetVersion;
    hdr.numTiles   = static_cast<std::uint32_t>(numTiles);
    hdr.orig[0]    = p->orig[0];
    hdr.orig[1]    = p->orig[1];
    hdr.orig[2]    = p->orig[2];
    hdr.tileWidth  = p->tileWidth;
    hdr.tileHeight = p->tileHeight;
    hdr.maxTiles   = static_cast<std::uint32_t>(p->maxTiles);
    hdr.maxPolys   = static_cast<std::uint32_t>(p->maxPolys);
    f.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));

    for (int i = 0; i < navMesh->getMaxTiles(); ++i) {
        const dtMeshTile* tile = navMesh->getTile(i);
        if (!tile || !tile->header || tile->dataSize <= 0) continue;

        MsetTileHeader th{};
        th.tileRef  = static_cast<std::uint32_t>(navMesh->getTileRef(tile));
        th.dataSize = static_cast<std::uint32_t>(tile->dataSize);
        f.write(reinterpret_cast<const char*>(&th),        sizeof(th));
        f.write(reinterpret_cast<const char*>(tile->data), tile->dataSize);
    }

    if (!f) {
        std::cerr << "Write error: " << outPath << '\n';
        return false;
    }
    return true;
}

// ── MSET deserialiser ────────────────────────────────────────────────────────

bool LoadMset(const std::filesystem::path& path, dtNavMesh** outNavMesh)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        std::cerr << "Cannot open: " << path << '\n';
        return false;
    }
    const std::streamsize fileSize = f.tellg();
    if (fileSize < static_cast<std::streamsize>(sizeof(MsetHeader))) {
        std::cerr << "File too small: " << path << '\n';
        return false;
    }
    f.seekg(0, std::ios::beg);

    MsetHeader hdr{};
    f.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
    if (!f) {
        std::cerr << "Read error: " << path << '\n';
        return false;
    }
    if (hdr.magic != kMsetMagic || hdr.version != kMsetVersion) {
        std::cerr << "Bad MSET header in " << path << '\n';
        return false;
    }

    dtNavMeshParams params{};
    params.orig[0]    = hdr.orig[0];
    params.orig[1]    = hdr.orig[1];
    params.orig[2]    = hdr.orig[2];
    params.tileWidth  = hdr.tileWidth;
    params.tileHeight = hdr.tileHeight;
    params.maxTiles   = static_cast<int>(hdr.maxTiles);
    params.maxPolys   = static_cast<int>(hdr.maxPolys);

    dtNavMesh* nav = dtAllocNavMesh();
    if (!nav) {
        std::cerr << "dtAllocNavMesh failed\n";
        return false;
    }
    if (dtStatusFailed(nav->init(&params))) {
        std::cerr << "dtNavMesh::init failed\n";
        dtFreeNavMesh(nav);
        return false;
    }

    for (std::uint32_t i = 0; i < hdr.numTiles; ++i) {
        MsetTileHeader th{};
        f.read(reinterpret_cast<char*>(&th), sizeof(th));
        if (!f || th.dataSize == 0) continue;

        unsigned char* data = static_cast<unsigned char*>(
            std::malloc(static_cast<std::size_t>(th.dataSize)));
        if (!data) {
            std::cerr << "OOM reading tile " << i << '\n';
            dtFreeNavMesh(nav);
            return false;
        }
        f.read(reinterpret_cast<char*>(data), th.dataSize);
        if (!f) {
            std::free(data);
            std::cerr << "Truncated tile data in " << path << '\n';
            dtFreeNavMesh(nav);
            return false;
        }
        // DT_TILE_FREE_DATA hands ownership to Detour; it calls dtFree/free.
        nav->addTile(data, static_cast<int>(th.dataSize), DT_TILE_FREE_DATA,
                     static_cast<dtTileRef>(th.tileRef), nullptr);
    }

    *outNavMesh = nav;
    return true;
}
