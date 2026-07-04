#include "zone_route.h"
#include "mesh_io.h"

#include <DetourNavMesh.h>
#include <DetourNavMeshQuery.h>
#include <DetourAlloc.h>
#include <DetourCommon.h>

#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

void PrintVec3Debug(const char* label, const float* pos) {
    std::cerr << label << ": (" << pos[0] << ", " << pos[1] << ", " << pos[2] << ")\n";
}

void PrintPathDebug(
    const float* startPos,
    const float* endPos,
    const float* snappedStart,
    const float* snappedEnd,
    dtPolyRef startRef,
    dtPolyRef endRef,
    const dtPolyRef* polys,
    int polyCount,
    const float* straightPath,
    const unsigned char* straightPathFlags,
    const dtPolyRef* straightPathRefs,
    int straightPathCount)
{
    std::cerr << "Path debug:\n";
    PrintVec3Debug("  requested start", startPos);
    PrintVec3Debug("  requested end", endPos);
    PrintVec3Debug("  snapped start", snappedStart);
    PrintVec3Debug("  snapped end", snappedEnd);
    std::cerr << std::hex;
    std::cerr << "  startRef: 0x" << startRef << "\n";
    std::cerr << "  endRef:   0x" << endRef << "\n";
    std::cerr << "  corridor polys (" << std::dec << polyCount << "):";
    for (int i = 0; i < polyCount; ++i) {
        std::cerr << " 0x" << std::hex << polys[i];
    }
    std::cerr << std::dec << "\n";
    if (polyCount > 0 && polys[polyCount - 1] != endRef) {
        std::cerr << "  partial corridor: last poly 0x" << std::hex << polys[polyCount - 1]
                  << " does not match endRef 0x" << endRef << std::dec << "\n";
    }
    std::cerr << "  straight path segments (" << straightPathCount << " points):\n";
    for (int i = 0; i < straightPathCount; ++i) {
        const float* point = &straightPath[i * 3];
        std::cerr << "    [" << i << "] (" << point[0] << ", " << point[1] << ", " << point[2] << ")";
        std::cerr << " ref=0x" << std::hex << straightPathRefs[i] << std::dec;
        std::cerr << " flags=0x" << std::hex << static_cast<unsigned int>(straightPathFlags[i]) << std::dec;
        if (i > 0) {
            const float stepYDelta = std::fabs(point[1] - straightPath[(i - 1) * 3 + 1]);
            std::cerr << "  stepY=" << stepYDelta;
        }
        std::cerr << "\n";
    }
}

constexpr int           kMaxSearchNodes      = 16384;
constexpr int           kMaxPathPolys        = 512;
constexpr int           kMaxStraightPath     = 512;
constexpr int           kMaxVisitedPolys     = 64;

bool InRange2D(const float* v1, const float* v2, float r, float h)
{
    const float dx = v2[0] - v1[0];
    const float dy = v2[1] - v1[1];
    const float dz = v2[2] - v1[2];
    return (dx * dx + dz * dz) < r * r && std::fabs(dy) < h;
}

int FixupCorridor(dtPolyRef* path,
                  int pathCount,
                  int maxPath,
                  const dtPolyRef* visited,
                  int visitedCount)
{
    int furthestPath = -1;
    int furthestVisited = -1;

    for (int i = pathCount - 1; i >= 0; --i) {
        bool found = false;
        for (int j = visitedCount - 1; j >= 0; --j) {
            if (path[i] == visited[j]) {
                furthestPath = i;
                furthestVisited = j;
                found = true;
            }
        }
        if (found) break;
    }

    if (furthestPath == -1 || furthestVisited == -1) {
        return pathCount;
    }

    const int req = visitedCount - furthestVisited;
    const int orig = std::min(furthestPath + 1, pathCount);
    int size = std::max(0, pathCount - orig);
    if (req + size > maxPath) {
        size = maxPath - req;
    }
    if (size > 0) {
        std::memmove(path + req, path + orig, static_cast<std::size_t>(size) * sizeof(dtPolyRef));
    }

    for (int i = 0; i < req; ++i) {
        path[i] = visited[(visitedCount - 1) - i];
    }

    return req + size;
}

int FixupShortcuts(dtPolyRef* path, int pathCount, const dtNavMeshQuery* navQuery)
{
    if (!path || pathCount < 3 || !navQuery) {
        return pathCount;
    }

    static const int maxNeis = 16;
    static const int maxLookAhead = 6;

    const dtMeshTile* tile = nullptr;
    const dtPoly* poly = nullptr;
    if (dtStatusFailed(navQuery->getAttachedNavMesh()->getTileAndPolyByRef(path[0], &tile, &poly))) {
        return pathCount;
    }

    dtPolyRef neis[maxNeis];
    int nneis = 0;
    for (unsigned int k = poly->firstLink; k != DT_NULL_LINK; k = tile->links[k].next) {
        const dtLink* link = &tile->links[k];
        if (link->ref != 0) {
            neis[nneis++] = link->ref;
            if (nneis >= maxNeis) break;
        }
    }

    int cut = 0;
    for (int i = std::min(maxLookAhead, pathCount) - 1; i > 1 && cut == 0; --i) {
        for (int j = 0; j < nneis; ++j) {
            if (path[i] == neis[j]) {
                cut = i;
                break;
            }
        }
    }

    if (cut > 1) {
        const int offset = cut - 1;
        pathCount -= offset;
        for (int i = 1; i < pathCount; ++i) {
            path[i] = path[i + offset];
        }
    }

    return pathCount;
}

bool GetSteerTarget(dtNavMeshQuery* navQuery,
                    const float* startPos,
                    const float* endPos,
                    float minTargetDist,
                    const dtPolyRef* path,
                    int pathSize,
                    float* steerPos,
                    unsigned char* steerPosFlag,
                    dtPolyRef* steerPosRef)
{
    static const int maxSteerPoints = 3;
    float steerPath[maxSteerPoints * 3];
    unsigned char steerPathFlags[maxSteerPoints];
    dtPolyRef steerPathPolys[maxSteerPoints];
    int nSteerPath = 0;

    navQuery->findStraightPath(startPos,
                               endPos,
                               path,
                               pathSize,
                               steerPath,
                               steerPathFlags,
                               steerPathPolys,
                               &nSteerPath,
                               maxSteerPoints);
    if (!nSteerPath) {
        return false;
    }

    int ns = 0;
    while (ns < nSteerPath) {
        if ((steerPathFlags[ns] & DT_STRAIGHTPATH_OFFMESH_CONNECTION) ||
            !InRange2D(&steerPath[ns * 3], startPos, minTargetDist, 1000.0f)) {
            break;
        }
        ++ns;
    }
    if (ns >= nSteerPath) {
        return false;
    }

    dtVcopy(steerPos, &steerPath[ns * 3]);
    steerPos[1] = startPos[1];
    *steerPosFlag = steerPathFlags[ns];
    *steerPosRef = steerPathPolys[ns];
    return true;
}

std::vector<PathWaypoint> BuildSmoothFollowPath(const dtNavMesh* navMesh,
                                                dtNavMeshQuery* query,
                                                const dtQueryFilter& filter,
                                                const dtPolyRef* corridor,
                                                int corridorCount,
                                                dtPolyRef startRef,
                                                const float* startPos,
                                                const float* endPos,
                                                float stepSize,
                                                int maxPoints)
{
    std::vector<PathWaypoint> out;
    if (!navMesh || !query || !corridor || corridorCount <= 0 || stepSize <= 0.0f || maxPoints < 2) {
        return out;
    }

    dtPolyRef polys[kMaxPathPolys];
    int npolys = std::min(corridorCount, kMaxPathPolys);
    std::memcpy(polys, corridor, static_cast<std::size_t>(npolys) * sizeof(dtPolyRef));

    float iterPos[3] = {0.0f, 0.0f, 0.0f};
    float targetPos[3] = {0.0f, 0.0f, 0.0f};
    query->closestPointOnPoly(startRef, startPos, iterPos, nullptr);
    query->closestPointOnPoly(polys[npolys - 1], endPos, targetPos, nullptr);

    out.reserve(static_cast<std::size_t>(maxPoints));
    out.push_back({iterPos[0], iterPos[1], iterPos[2], DT_STRAIGHTPATH_START});

    static constexpr float slop = 0.01f;
    while (npolys > 0 && static_cast<int>(out.size()) < maxPoints) {
        float steerPos[3] = {0.0f, 0.0f, 0.0f};
        unsigned char steerPosFlag = 0;
        dtPolyRef steerPosRef = 0;
        if (!GetSteerTarget(query,
                            iterPos,
                            targetPos,
                            slop,
                            polys,
                            npolys,
                            steerPos,
                            &steerPosFlag,
                            &steerPosRef)) {
            break;
        }

        const bool endOfPath = (steerPosFlag & DT_STRAIGHTPATH_END) != 0;
        const bool offMeshConnection = (steerPosFlag & DT_STRAIGHTPATH_OFFMESH_CONNECTION) != 0;

        float delta[3];
        dtVsub(delta, steerPos, iterPos);
        float len = dtMathSqrtf(dtVdot(delta, delta));
        if ((endOfPath || offMeshConnection) && len < stepSize) {
            len = 1.0f;
        } else {
            len = stepSize / std::max(len, 1e-5f);
        }

        float moveTgt[3];
        dtVmad(moveTgt, iterPos, delta, len);

        float result[3];
        dtPolyRef visited[16];
        int nvisited = 0;
        query->moveAlongSurface(polys[0], iterPos, moveTgt, &filter, result, visited, &nvisited, 16);

        npolys = FixupCorridor(polys, npolys, kMaxPathPolys, visited, nvisited);
        npolys = FixupShortcuts(polys, npolys, query);

        float h = 0.0f;
        query->getPolyHeight(polys[0], result, &h);
        result[1] = h;
        dtVcopy(iterPos, result);

        if (endOfPath && InRange2D(iterPos, steerPos, slop, 1.0f)) {
            dtVcopy(iterPos, targetPos);
            out.push_back({iterPos[0], iterPos[1], iterPos[2], DT_STRAIGHTPATH_END});
            return out;
        }

        if (offMeshConnection && InRange2D(iterPos, steerPos, slop, 1.0f)) {
            float startOff[3], endOff[3];
            dtPolyRef prevRef = 0;
            dtPolyRef polyRef = polys[0];
            int npos = 0;
            while (npos < npolys && polyRef != steerPosRef) {
                prevRef = polyRef;
                polyRef = polys[npos];
                ++npos;
            }
            for (int i = npos; i < npolys; ++i) {
                polys[i - npos] = polys[i];
            }
            npolys -= npos;

            const dtStatus offSt = navMesh->getOffMeshConnectionPolyEndPoints(prevRef, polyRef, startOff, endOff);
            if (dtStatusSucceed(offSt)) {
                out.push_back({startOff[0], startOff[1], startOff[2], DT_STRAIGHTPATH_OFFMESH_CONNECTION});
                dtVcopy(iterPos, endOff);
                if (npolys > 0) {
                    float eh = 0.0f;
                    query->getPolyHeight(polys[0], iterPos, &eh);
                    iterPos[1] = eh;
                }
            }
        }

        const unsigned char flags = (static_cast<int>(out.size()) + 1 >= maxPoints) ? DT_STRAIGHTPATH_END : 0;
        out.push_back({iterPos[0], iterPos[1], iterPos[2], flags});
    }

    if (!out.empty()) {
        out.back().flags |= DT_STRAIGHTPATH_END;
    }
    return out;
}

struct ClearanceStats {
    int sampleCount = 0;
    float minWallDistance = -1.0f;
    float meanWallDistance = 0.0f;
};

struct SteeringStats {
    int movedPoints = 0;
    float totalHorizontalShift = 0.0f;
};

ClearanceStats ComputeClearanceStatsForSampledPath(dtNavMeshQuery*      query,
                                                   const dtQueryFilter& filter,
                                                   const float*         points,
                                                   int                  pointCount,
                                                   float                probeRadius,
                                                   float                sampleStep)
{
    ClearanceStats out;
    if (!query || !points || pointCount < 2 || probeRadius <= 0.0f || sampleStep <= 0.0f) {
        return out;
    }

    static constexpr float kNearestExtents[3] = {2.0f, 8.0f, 2.0f};

    for (int i = 0; i < pointCount - 1; ++i) {
        const float* a = &points[i * 3];
        const float* b = &points[(i + 1) * 3];
        const float dx = b[0] - a[0];
        const float dy = b[1] - a[1];
        const float dz = b[2] - a[2];
        const float segLen = std::sqrt(dx * dx + dy * dy + dz * dz);
        const int steps = std::max(1, static_cast<int>(std::ceil(segLen / sampleStep)));

        for (int s = 0; s <= steps; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(steps);
            const float sample[3] = {
                a[0] + dx * t,
                a[1] + dy * t,
                a[2] + dz * t,
            };

            dtPolyRef ref = 0;
            float snapped[3] = {0.0f, 0.0f, 0.0f};
            const dtStatus nearestStatus = query->findNearestPoly(sample,
                                                                  kNearestExtents,
                                                                  &filter,
                                                                  &ref,
                                                                  snapped);
            if (dtStatusFailed(nearestStatus) || ref == 0) continue;

            float wallDist = 0.0f;
            float hitPos[3] = {0.0f, 0.0f, 0.0f};
            float hitNorm[3] = {0.0f, 0.0f, 0.0f};
            const dtStatus wallStatus = query->findDistanceToWall(ref,
                                                                   snapped,
                                                                   probeRadius,
                                                                   &filter,
                                                                   &wallDist,
                                                                   hitPos,
                                                                   hitNorm);
            if (dtStatusFailed(wallStatus)) continue;

            if (out.sampleCount == 0) {
                out.minWallDistance = wallDist;
            } else {
                out.minWallDistance = std::min(out.minWallDistance, wallDist);
            }
            out.meanWallDistance += wallDist;
            out.sampleCount += 1;
        }
    }

    if (out.sampleCount > 0) {
        out.meanWallDistance /= static_cast<float>(out.sampleCount);
    }
    return out;
}

SteeringStats ApplyWallMarginSteering(dtNavMeshQuery*       query,
                                      const dtQueryFilter&  filter,
                                      float*                straightPath,
                                      const unsigned char*  straightPathFlags,
                                      dtPolyRef*            straightPathRefs,
                                      int                   straightPathCount,
                                      float                 targetWallMargin,
                                      float                 probeRadius,
                                      float                 steerStrength,
                                      int                   iterations)
{
    SteeringStats stats;
    if (!query || !straightPath || !straightPathFlags || !straightPathRefs || straightPathCount < 3) return stats;
    if (targetWallMargin <= 0.0f || probeRadius <= 0.0f || steerStrength <= 0.0f || iterations <= 0) return stats;

    for (int i = 1; i < straightPathCount - 1; ++i) {
        if (straightPathFlags[i] & DT_STRAIGHTPATH_OFFMESH_CONNECTION) continue;

        dtPolyRef ref = straightPathRefs[i];
        if (ref == 0) ref = straightPathRefs[i - 1];
        if (ref == 0) continue;

        float* p = &straightPath[i * 3];
        const float origX = p[0];
        const float origZ = p[2];
        for (int iter = 0; iter < iterations; ++iter) {
            float wallDist = 0.0f;
            float hitPos[3] = {0.0f, 0.0f, 0.0f};
            float hitNorm[3] = {0.0f, 0.0f, 0.0f};
            const dtStatus wallStatus = query->findDistanceToWall(
                ref,
                p,
                probeRadius,
                &filter,
                &wallDist,
                hitPos,
                hitNorm);
            if (dtStatusFailed(wallStatus) || wallDist >= targetWallMargin) break;

            const float horizNormLen = std::sqrt(hitNorm[0] * hitNorm[0] + hitNorm[2] * hitNorm[2]);
            if (horizNormLen < 1e-4f) break;

            const float push = (targetWallMargin - wallDist) * steerStrength;
            if (push <= 1e-4f) break;

            const float target[3] = {
                p[0] + (hitNorm[0] / horizNormLen) * push,
                p[1],
                p[2] + (hitNorm[2] / horizNormLen) * push,
            };

            float moved[3] = {p[0], p[1], p[2]};
            dtPolyRef visited[kMaxVisitedPolys];
            int visitedCount = 0;
            const dtStatus moveStatus = query->moveAlongSurface(
                ref,
                p,
                target,
                &filter,
                moved,
                visited,
                &visitedCount,
                kMaxVisitedPolys);
            if (dtStatusFailed(moveStatus)) break;

            float polyY = moved[1];
            (void)query->getPolyHeight(ref, moved, &polyY);

            p[0] = moved[0];
            p[1] = polyY;
            p[2] = moved[2];

            if (visitedCount > 0) {
                ref = visited[visitedCount - 1];
                straightPathRefs[i] = ref;
            }
        }

        const float shiftX = p[0] - origX;
        const float shiftZ = p[2] - origZ;
        const float horizShift = std::sqrt(shiftX * shiftX + shiftZ * shiftZ);
        if (horizShift > 1e-4f) {
            stats.movedPoints += 1;
            stats.totalHorizontalShift += horizShift;
        }
    }

    return stats;
}

bool FindNearestPolyPreferFloor(dtNavMeshQuery*       query,
                                const dtQueryFilter&  filter,
                                const float*          point,
                                const float           halfExtents[3],
                                dtPolyRef*            outRef,
                                float                 outSnapped[3])
{
    static constexpr float kProbeYOffset[] = {0.0f, -1.0f, -2.0f, -3.5f, 1.0f};
    const float maxHorizDistSq =
        halfExtents[0] * halfExtents[0] + halfExtents[2] * halfExtents[2];

    bool found = false;
    float best[3] = {0.0f, 0.0f, 0.0f};
    dtPolyRef bestRef = 0;
    for (const float yOff : kProbeYOffset) {
        const float probe[3] = {point[0], point[1] + yOff, point[2]};
        dtPolyRef ref = 0;
        float snapped[3] = {0.0f, 0.0f, 0.0f};
        const dtStatus st =
            query->findNearestPoly(probe, halfExtents, &filter, &ref, snapped);
        if (dtStatusFailed(st) || ref == 0) continue;

        const float dx = snapped[0] - point[0];
        const float dz = snapped[2] - point[2];
        const float horizDistSq = dx * dx + dz * dz;
        if (horizDistSq > maxHorizDistSq) continue;

        if (!found || snapped[1] < best[1]) {
            found = true;
            bestRef = ref;
            best[0] = snapped[0];
            best[1] = snapped[1];
            best[2] = snapped[2];
        }
    }

    if (!found) return false;
    *outRef = bestRef;
    outSnapped[0] = best[0];
    outSnapped[1] = best[1];
    outSnapped[2] = best[2];
    return true;
}

} // namespace

// ─── String utilities ──────────────────────────────────────────────────────────

static std::string EscapeLuaString(const std::string& text) {
    std::string out;
    out.reserve(text.size());
    for (char ch : text) {
        if (ch == '\\' || ch == '"') {
            out.push_back('\\');
        }
        out.push_back(ch);
    }
    return out;
}

// ─── Path printing ─────────────────────────────────────────────────────────────

void PrintPathAsLuaTable(
    const std::vector<PathWaypoint>& path,
    int zoneId,
    const std::string& zoneName,
    const float* startPos,
    const float* endPos)
{
    if (path.empty()) {
        std::cout << "No path found.\n";
        return;
    }

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "return {\n";
    std::cout << "\tmeta = {\n";
    std::cout << "\t\tzone_id = " << zoneId << ",\n";
    std::cout << "\t\tzone_name = \"" << EscapeLuaString(zoneName) << "\",\n";
    std::cout << "\t\tstart_coords = {x = " << startPos[0] << ", y = " << startPos[1] << ", z = " << startPos[2] << "},\n";
    std::cout << "\t\tend_coords = {x = " << endPos[0] << ", y = " << endPos[1] << ", z = " << endPos[2] << "},\n";
    std::cout << "\t},\n";
    std::cout << "\twaypoints = {\n";
    for (const PathWaypoint& wp : path) {
        std::cout << "\t\t{x = " << wp.x << ", y = " << wp.y << ", z = " << wp.z << "},\n";
    }
    std::cout << "\t},\n";
    std::cout << "}\n";
}

// ─── NavMesh loading ───────────────────────────────────────────────────────────

bool BuildNavMeshFromFfxiBin(const std::filesystem::path& path, dtNavMesh** outNavMesh) {
    return LoadMset(path, outNavMesh);
}

// ─── Path computation ──────────────────────────────────────────────────────────

std::vector<PathWaypoint> ComputePath(
    const dtNavMesh* navMesh,
    const float* startPos,
    const float* endPos,
    bool debugPath,
    bool steerWalls,
    float steerWallMargin,
    float steerProbeRadius,
    float steerStrength,
    int steerIterations,
    bool reportClearance,
    bool smoothFollow,
    float followStepSize,
    int followMaxPoints)
{
    dtNavMeshQuery* query = dtAllocNavMeshQuery();
    if (!query) {
        std::cerr << "Failed to allocate dtNavMeshQuery\n";
        return {};
    }

    dtStatus status = query->init(navMesh, kMaxSearchNodes);
    if (dtStatusFailed(status)) {
        std::cerr << "dtNavMeshQuery::init failed\n";
        dtFreeNavMeshQuery(query);
        return {};
    }

    dtQueryFilter filter;

    dtPolyRef startRef = 0;
    dtPolyRef endRef = 0;
    float snappedStart[3];
    float snappedEnd[3];
    
    // Use a slightly larger search extent than the original to handle edge cases.
    // Horizontal: 10 units (was 5), Vertical: 25 units (was 20).
    constexpr float halfExtents[3] = {10.0f, 25.0f, 10.0f};
    
    if (!FindNearestPolyPreferFloor(query, filter, startPos, halfExtents,
                                    &startRef, snappedStart)) {
        std::cerr << "Could not find a polygon near the start position ("
                  << startPos[0] << ", " << startPos[1] << ", " << startPos[2] << ")\n";
        dtFreeNavMeshQuery(query);
        return {};
    }

    if (!FindNearestPolyPreferFloor(query, filter, endPos, halfExtents,
                                    &endRef, snappedEnd)) {
        std::cerr << "Could not find a polygon near the end position ("
                  << endPos[0] << ", " << endPos[1] << ", " << endPos[2] << ")\n";
        dtFreeNavMeshQuery(query);
        return {};
    }
    
    dtPolyRef polys[kMaxPathPolys];
    int polyCount = 0;
    status = query->findPath(startRef, endRef, snappedStart, snappedEnd, &filter,
                             polys, &polyCount, kMaxPathPolys);
    if (dtStatusFailed(status) || polyCount == 0) {
        std::cerr << "findPath failed (status=" << std::hex << status << std::dec << ")\n";
        dtFreeNavMeshQuery(query);
        return {};
    }

    if (polys[polyCount - 1] != endRef) {
        if (debugPath) {
            std::cerr << "findPath returned a partial corridor; destination polygon is unreachable from the start polygon.\n";
            PrintVec3Debug("  requested start", startPos);
            PrintVec3Debug("  requested end", endPos);
            PrintVec3Debug("  snapped start", snappedStart);
            PrintVec3Debug("  snapped end", snappedEnd);
            std::cerr << std::hex;
            std::cerr << "  startRef: 0x" << startRef << "\n";
            std::cerr << "  endRef:   0x" << endRef << "\n";
            std::cerr << std::dec;
            std::cerr << "  corridor poly count: " << polyCount << " / " << kMaxPathPolys;
            if (polyCount == kMaxPathPolys) {
                std::cerr << " (buffer saturated)";
            }
            std::cerr << "\n";
            std::cerr << std::hex;
            std::cerr << "  last corridor poly: 0x" << polys[polyCount - 1] << "\n";
            std::cerr << std::dec;
        }
        dtFreeNavMeshQuery(query);
        return {};
    }

    std::vector<PathWaypoint> result;
    const float clearanceProbe = std::max(steerProbeRadius, 2.0f);

    if (smoothFollow) {
        result = BuildSmoothFollowPath(navMesh,
                                       query,
                                       filter,
                                       polys,
                                       polyCount,
                                       startRef,
                                       startPos,
                                       endPos,
                                       followStepSize,
                                       followMaxPoints);
        if (result.empty()) {
            dtFreeNavMeshQuery(query);
            return {};
        }

        if (reportClearance) {
            std::vector<float> points;
            points.reserve(result.size() * 3);
            for (const PathWaypoint& wp : result) {
                points.push_back(wp.x);
                points.push_back(wp.y);
                points.push_back(wp.z);
            }
            const ClearanceStats stats = ComputeClearanceStatsForSampledPath(query,
                                                                              filter,
                                                                              points.data(),
                                                                              static_cast<int>(result.size()),
                                                                              clearanceProbe,
                                                                              2.0f);
            if (stats.sampleCount > 0) {
                std::cerr << "[path clearance] samples=" << stats.sampleCount
                          << " min=" << stats.minWallDistance
                          << " mean=" << stats.meanWallDistance
                          << " mode=smooth-follow"
                          << " step=" << followStepSize
                          << "\n";
            }
        }
    } else {
        float straightPath[kMaxStraightPath * 3];
        unsigned char straightPathFlags[kMaxStraightPath];
        dtPolyRef straightPathRefs[kMaxStraightPath];
        int straightPathCount = 0;

        status = query->findStraightPath(
            snappedStart, snappedEnd,
            polys, polyCount,
            straightPath, straightPathFlags, straightPathRefs,
            &straightPathCount, kMaxStraightPath);

        if (dtStatusFailed(status) || straightPathCount == 0) {
            std::cerr << "findStraightPath failed (status=" << std::hex << status << std::dec << ")\n";
            dtFreeNavMeshQuery(query);
            return {};
        }

        ClearanceStats beforeStats;
        if (reportClearance || steerWalls) {
            beforeStats = ComputeClearanceStatsForSampledPath(query,
                                                              filter,
                                                              straightPath,
                                                              straightPathCount,
                                                              clearanceProbe,
                                                              2.0f);
        }

        SteeringStats steeringStats;
        if (steerWalls) {
            steeringStats = ApplyWallMarginSteering(query,
                                                    filter,
                                                    straightPath,
                                                    straightPathFlags,
                                                    straightPathRefs,
                                                    straightPathCount,
                                                    steerWallMargin,
                                                    steerProbeRadius,
                                                    steerStrength,
                                                    steerIterations);
        }

        if (reportClearance || steerWalls) {
            const ClearanceStats afterStats = ComputeClearanceStatsForSampledPath(query,
                                                                                   filter,
                                                                                   straightPath,
                                                                                   straightPathCount,
                                                                                   clearanceProbe,
                                                                                   2.0f);
            if (afterStats.sampleCount > 0) {
                std::cerr << "[path clearance] samples=" << afterStats.sampleCount
                          << " min_before=" << beforeStats.minWallDistance
                          << " mean_before=" << beforeStats.meanWallDistance
                          << " min_after=" << afterStats.minWallDistance
                          << " mean_after=" << afterStats.meanWallDistance;
                if (steerWalls) {
                    std::cerr << " target=" << steerWallMargin
                              << " moved_points=" << steeringStats.movedPoints
                              << " total_shift=" << steeringStats.totalHorizontalShift;
                }
                std::cerr << "\n";
            }
        }

        if (debugPath) {
            PrintPathDebug(
                startPos,
                endPos,
                snappedStart,
                snappedEnd,
                startRef,
                endRef,
                polys,
                polyCount,
                straightPath,
                    straightPathFlags,
                    straightPathRefs,
                straightPathCount);
        }

        result.reserve(static_cast<std::size_t>(straightPathCount));
        for (int i = 0; i < straightPathCount; ++i) {
            result.push_back({
                straightPath[i * 3 + 0],
                straightPath[i * 3 + 1],
                straightPath[i * 3 + 2],
                straightPathFlags[i],
            });
        }
    }

    dtFreeNavMeshQuery(query);
    return result;
}

void PrintPathStdout(
    const std::vector<PathWaypoint>& path,
    const std::string& zoneName,
    const float* startPos,
    const float* endPos)
{
    if (path.empty()) { std::cout << "No path found.\n"; return; }
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Zone:      " << zoneName << '\n';

    std::cout << "From:      " << startPos[0] << ", " << startPos[1] << ", " << startPos[2] << '\n';
    std::cout << "To:        " << endPos[0]   << ", " << endPos[1]   << ", " << endPos[2]   << '\n';
    std::cout << "Waypoints: " << path.size() << '\n';
    std::cout << "---\n";
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& wp = path[i];
        std::string lbl;
        if (wp.flags & DT_STRAIGHTPATH_START)                   lbl = " (start)";
        else if (wp.flags & DT_STRAIGHTPATH_END)                lbl = " (end)";
        else if (wp.flags & DT_STRAIGHTPATH_OFFMESH_CONNECTION) lbl = " (offmesh)";

        std::cout << i << "  " << wp.x << ", " << wp.y << ", " << wp.z << lbl << '\n';
    }
    std::cout << "---\n";
}

// ─── Argument parsing ──────────────────────────────────────────────────────────

bool ParseVec3(const std::string& s, float* out) {
    std::string tmp = s;
    for (char& c : tmp) { if (c == ',') c = ' '; }
    std::istringstream iss(tmp);
    return static_cast<bool>(iss >> out[0] >> out[1] >> out[2]);
}

void PrintUsage(const char* exeName) {
    std::cout
        << "Usage:\n"
        << "  " << exeName << " <zone.bin> [options]\n\n"
        << "Modalities:\n"
        << "  (default)   3D viewer - visualize the nav mesh, optionally with a path\n"
        << "  --query     CLI mode  - compute path and print waypoints to stdout, no window\n\n"
        << "Options:\n"
        << "  --dir <dir>          Navmesh directory (default: MSETs)\n"
        << "  --db <path>          zone_graph.db path (default: zone_graph.db)\n"
        << "  --zone <name>        Zone name without extension\n"
        << "  --from x,y,z         Path start position (world coords)\n"
        << "  --to   x,y,z         Path end position   (world coords)\n"
        << "  --info               Print nav mesh info to stdout and exit\n"
        << "  --query              CLI path query: print waypoints, no 3D window\n\n"
        << "  --debug-path         Print snapped points, corridor poly refs, and straight-path segment deltas\n"
        << "  --steer-walls        Apply runtime waypoint steering away from nearby walls\n"
        << "  --steer-margin <f>   Target wall margin for steering (default 0.80)\n"
        << "  --steer-probe <f>    Wall probe radius for steering (default 4.00)\n"
        << "  --steer-strength <f> Steering push multiplier (default 0.80)\n"
        << "  --steer-iters <n>    Steering iterations per interior waypoint (default 2)\n"
        << "  --smooth-follow      Use iterative follow-mode smoothing (RecastDemo-style)\n"
        << "  --follow-step <f>    Follow-mode step size in world units (default 0.50)\n"
        << "  --follow-max <n>     Maximum smooth-follow output points (default 2048)\n"
        << "  --report-clearance   Print min wall distance along output waypoints\n"
        << "  --file               Lua-table output for waypoint payloads (with return wrapper)\n\n"
        << "  --no-flip-yz         Zone-transition positions are already in Y-up space;\n"
        << "                       skip the default Rx(180\u00b0) coord flip\n"
        << "  --world-route        World route query using zone_graph.db\n"
        << "  --start-name <name>  Start NPC / anchor name\n"
        << "  --end-name <name>    End NPC / anchor name\n\n"
        << "Examples:\n"
        << "  " << exeName << " MSETs/valkurm_dunes.bin\n"
        << "  " << exeName << " MSETs/valkurm_dunes.bin --from -20,0,10 --to 50,0,-30\n"
        << "  " << exeName << " MSETs/valkurm_dunes.bin --from -20,0,10 --to 50,0,-30 --query\n"
        << "  " << exeName << " --dir MSETs --zone valkurm_dunes --info\n"
        << "  " << exeName << " --world-route --start-name \"Tahrongi Canyon Shattered Telepoint\" --end-name Horst\n";
}

AppArgs ParseArgs(int argc, char** argv) {
    AppArgs args;

    std::filesystem::path dir = "MSETs";
    std::string zone;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];

        if (arg == "--info") {
            args.infoOnly = true;
        } else if (arg == "--query") {
            args.queryMode = true;
        } else if (arg == "--debug-path") {
            args.debugPath = true;
        } else if (arg == "--steer-walls") {
            args.steerWalls = true;
        } else if (arg == "--report-clearance") {
            args.reportClearance = true;
        } else if (arg == "--smooth-follow") {
            args.smoothFollow = true;
        } else if (arg == "--steer-margin" && i + 1 < argc) {
            args.steerWallMargin = std::stof(argv[++i]);
        } else if (arg == "--steer-probe" && i + 1 < argc) {
            args.steerProbeRadius = std::stof(argv[++i]);
        } else if (arg == "--steer-strength" && i + 1 < argc) {
            args.steerStrength = std::stof(argv[++i]);
        } else if (arg == "--steer-iters" && i + 1 < argc) {
            args.steerIterations = std::stoi(argv[++i]);
        } else if (arg == "--follow-step" && i + 1 < argc) {
            args.followStepSize = std::stof(argv[++i]);
        } else if (arg == "--follow-max" && i + 1 < argc) {
            args.followMaxPoints = std::stoi(argv[++i]);
        } else if (arg == "--file") {
            args.fileOutput = true;
        } else if (arg == "--world-route") {
            args.worldQuery = true;
        } else if (arg == "--dir" && i + 1 < argc) {
            dir = argv[++i];
        } else if (arg == "--db" && i + 1 < argc) {
            args.dbPath = argv[++i];
        } else if (arg == "--zone" && i + 1 < argc) {
            zone = argv[++i];
        } else if (arg == "--start-name" && i + 1 < argc) {
            args.startName = argv[++i];
        } else if (arg == "--end-name" && i + 1 < argc) {
            args.endName = argv[++i];
        } else if (arg == "--from" && i + 1 < argc) {
            if (ParseVec3(argv[++i], args.fromPos)) {
                args.hasFrom = true;
            } else {
                std::cerr << "Failed to parse --from value: " << argv[i] << '\n';
            }
        } else if (arg == "--to" && i + 1 < argc) {
            if (ParseVec3(argv[++i], args.toPos)) {
                args.hasTo = true;
            } else {
                std::cerr << "Failed to parse --to value: " << argv[i] << '\n';
            }
        } else if (arg == "--no-flip-yz") {
            args.flipYZ = false;
        } else if (arg[0] != '-') {
            args.zonePath = arg;
        }
    }

    args.navMeshDir = dir;

    if (args.zonePath.empty() && !zone.empty()) {
        args.zonePath = dir / (zone + ".bin");
    }

    return args;
}

// ─── CLI query modality ────────────────────────────────────────────────────────

int RunQueryMode(
    const AppArgs& args,
    dtNavMesh* navMesh,
    const std::filesystem::path& zonePath)
{
    if (!args.hasFrom || !args.hasTo) {
        std::cerr << "Query mode requires both --from and --to.\n";
        return 1;
    }

    float fromPos[3] = {args.fromPos[0], args.fromPos[1], args.fromPos[2]};
    float toPos[3]   = {args.toPos[0],   args.toPos[1],   args.toPos[2]};

    const std::vector<PathWaypoint> path = ComputePath(navMesh,
                                                       fromPos,
                                                       toPos,
                                                       args.debugPath,
                                                       args.steerWalls,
                                                       args.steerWallMargin,
                                                       args.steerProbeRadius,
                                                       args.steerStrength,
                                                       args.steerIterations,
                                                         args.reportClearance,
                                                         args.smoothFollow,
                                                         args.followStepSize,
                                                         args.followMaxPoints);

    if (path.empty()) {
        std::cerr << "No path found.\n";
        return 1;
    }

    if (args.fileOutput) {
        PrintPathAsLuaTable(path, 0, zonePath.stem().string(), fromPos, toPos);
        return 0;
    }
    
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Zone:  " << zonePath.filename().string() << '\n';
    std::cout << "From:  " << fromPos[0] << ", " << fromPos[1] << ", " << fromPos[2] << '\n';
    std::cout << "To:    " << toPos[0]   << ", " << toPos[1]   << ", " << toPos[2]   << '\n';

    std::cout << "Waypoints: " << path.size() << '\n';
    std::cout << "---\n";
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& wp = path[i];
        std::string label;
        if (wp.flags & DT_STRAIGHTPATH_START)                   label = " (start)";
        else if (wp.flags & DT_STRAIGHTPATH_END)                label = " (end)";
        else if (wp.flags & DT_STRAIGHTPATH_OFFMESH_CONNECTION) label = " (offmesh)";
        std::cout << i << "  " << wp.x << ", " << wp.y << ", " << wp.z << label << '\n';
    }

    return 0;
}
