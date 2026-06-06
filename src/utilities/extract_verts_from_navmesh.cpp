#include "conversion/mesh_io.h"
#include "pathfinding/routing/zone_route.h"

#include <DetourNavMesh.h>
#include <DetourAlloc.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace extract_verts {

struct Vertex {
    float x, y, z;
    
    bool operator==(const Vertex& other) const {
        constexpr float eps = 1e-6f;
        return std::abs(x - other.x) < eps &&
               std::abs(y - other.y) < eps &&
               std::abs(z - other.z) < eps;
    }
};

struct VertexHash {
    std::size_t operator()(const Vertex& v) const {
        auto quantize = [](float f) -> int32_t {
            return static_cast<int32_t>(f * 1000.0f);
        };
        const std::size_t h1 = std::hash<int32_t>()(quantize(v.x));
        const std::size_t h2 = std::hash<int32_t>()(quantize(v.y));
        const std::size_t h3 = std::hash<int32_t>()(quantize(v.z));
        return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
};

bool ExtractVerticesFromNavMesh(const dtNavMesh* navMesh, std::vector<Vertex>& outVertices) {
    if (!navMesh) return false;
    
    std::unordered_set<Vertex, VertexHash> uniqueVertices;
    
    const int maxTiles = navMesh->getMaxTiles();
    for (int tileIndex = 0; tileIndex < maxTiles; ++tileIndex) {
        const dtMeshTile* tile = navMesh->getTile(tileIndex);
        if (!tile || !tile->header) {
            continue;
        }
        
        for (int i = 0; i < tile->header->vertCount; ++i) {
            const float* v = &tile->verts[i * 3];
            uniqueVertices.insert(Vertex{v[0], v[1], v[2]});
        }
    }
    
    outVertices.assign(uniqueVertices.begin(), uniqueVertices.end());
    return !outVertices.empty();
}

bool ExtractTrianglesFromNavMesh(const dtNavMesh* navMesh, std::vector<std::array<int, 3>>& outTriangles) {
    if (!navMesh) return false;
    
    std::vector<Vertex> vertices;
    if (!ExtractVerticesFromNavMesh(navMesh, vertices)) {
        return false;
    }
    
    std::unordered_map<Vertex, int, VertexHash> vertexToIndex;
    for (int i = 0; i < static_cast<int>(vertices.size()); ++i) {
        vertexToIndex[vertices[i]] = i;
    }
    
    const int maxTiles = navMesh->getMaxTiles();
    for (int tileIndex = 0; tileIndex < maxTiles; ++tileIndex) {
        const dtMeshTile* tile = navMesh->getTile(tileIndex);
        if (!tile || !tile->header) {
            continue;
        }
        
        for (int polyIndex = 0; polyIndex < tile->header->polyCount; ++polyIndex) {
            const dtPoly* poly = &tile->polys[polyIndex];
            if (poly->flags == 0 ||
                poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION ||
                poly->vertCount < 3) {
                continue;
            }
            
            const unsigned int first = poly->verts[0];
            const float* firstVert = &tile->verts[first * 3];
            const Vertex v0{firstVert[0], firstVert[1], firstVert[2]};
            
            for (unsigned int i = 2; i < poly->vertCount; ++i) {
                const unsigned int bIndex = poly->verts[i - 1];
                const unsigned int cIndex = poly->verts[i];
                
                const float* bVert = &tile->verts[bIndex * 3];
                const float* cVert = &tile->verts[cIndex * 3];
                
                const Vertex v1{bVert[0], bVert[1], bVert[2]};
                const Vertex v2{cVert[0], cVert[1], cVert[2]};
                
                const int idx0 = vertexToIndex[v0];
                const int idx1 = vertexToIndex[v1];
                const int idx2 = vertexToIndex[v2];
                
                outTriangles.push_back({idx0, idx1, idx2});
            }
        }
    }
    
    return true;
}

bool WriteObjFile(const std::filesystem::path& outPath, 
                  const std::vector<Vertex>& vertices,
                  const std::vector<std::array<int, 3>>& triangles) {
    std::ofstream f(outPath);
    if (!f) {
        std::cerr << "Cannot create: " << outPath << '\n';
        return false;
    }
    
    f << "# Extracted from navmesh\n";
    f << "# Vertices: " << vertices.size() << "\n";
    f << "# Triangles: " << triangles.size() << "\n\n";
    
    for (const auto& v : vertices) {
        f << "v " << v.x << " " << v.y << " " << v.z << "\n";
    }
    
    f << "\n";
    
    for (const auto& tri : triangles) {
        f << "f " << (tri[0] + 1) << " " << (tri[1] + 1) << " " << (tri[2] + 1) << "\n";
    }
    
    return static_cast<bool>(f);
}

void PrintUsage(const char* exeName) {
    std::cout << "Usage: " << exeName << " <input.bin> <output.obj>\n";
    std::cout << "Extracts vertices and triangles from a navmesh binary file and writes to OBJ format.\n";
}

} // namespace extract_verts

int main(int argc, char** argv) {
    if (argc < 3) {
        extract_verts::PrintUsage(argv[0]);
        return 1;
    }
    
    const std::filesystem::path inPath = argv[1];
    const std::filesystem::path outPath = argv[2];
    
    if (!std::filesystem::exists(inPath)) {
        std::cerr << "Input file does not exist: " << inPath << '\n';
        return 1;
    }
    
    dtNavMesh* navMesh = nullptr;
    if (!BuildNavMeshFromFfxiBin(inPath, &navMesh)) {
        std::cerr << "Failed to load navmesh: " << inPath << '\n';
        return 1;
    }
    
    std::vector<extract_verts::Vertex> vertices;
    std::vector<std::array<int, 3>> triangles;
    
    if (!extract_verts::ExtractVerticesFromNavMesh(navMesh, vertices)) {
        std::cerr << "No vertices found in navmesh\n";
        dtFreeNavMesh(navMesh);
        return 1;
    }
    
    if (!extract_verts::ExtractTrianglesFromNavMesh(navMesh, triangles)) {
        std::cerr << "Failed to extract triangles\n";
        dtFreeNavMesh(navMesh);
        return 1;
    }
    
    if (!extract_verts::WriteObjFile(outPath, vertices, triangles)) {
        std::cerr << "Failed to write OBJ file: " << outPath << '\n';
        dtFreeNavMesh(navMesh);
        return 1;
    }
    
    std::cout << "Extracted " << vertices.size() << " vertices and " 
              << triangles.size() << " triangles\n";
    std::cout << "Wrote: " << outPath << '\n';
    
    dtFreeNavMesh(navMesh);
    return 0;
}
