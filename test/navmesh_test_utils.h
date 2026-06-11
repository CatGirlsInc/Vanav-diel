#pragma once
// Lightweight navmesh path-query helper for unit tests.
// Depends only on Detour; does not pull in zone_route or any FFXIPathfinding code.

#include <DetourNavMesh.h>
#include <DetourNavMeshQuery.h>
#include <DetourAlloc.h>

#include <vector>

struct TestWaypoint { float x, y, z; };

inline bool FindNearestPolyPreferFloor(dtNavMeshQuery*      q,
                                       const dtQueryFilter& filter,
                                       const float*         point,
                                       const float          halfExtents[3],
                                       dtPolyRef*           outRef,
                                       float                outSnapped[3])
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
        if (dtStatusFailed(q->findNearestPoly(probe, halfExtents, &filter,
                                              &ref, snapped))
                || ref == 0) {
            continue;
        }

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

// Returns the straight-path waypoints between `from` and `to` using `nav`.
// Returns an empty vector when either endpoint has no nearby polygon or the
// positions are not mutually reachable.
inline std::vector<TestWaypoint> QueryPath(const dtNavMesh* nav,
                                           const float*     from,
                                           const float*     to)
{
    static constexpr int   kMaxSearchNodes = 16384;
    static constexpr int   kMaxPolys      = 512;
    static constexpr int   kMaxStraight   = 512;
    static constexpr float kHalfExtentsCandidates[][3] = {
        {10.0f, 25.0f, 10.0f},
        {20.0f, 80.0f, 20.0f},
        {40.0f, 200.0f, 40.0f},
    };

    dtNavMeshQuery* q = dtAllocNavMeshQuery();
    if (!q) return {};
    if (dtStatusFailed(q->init(nav, kMaxSearchNodes))) { dtFreeNavMeshQuery(q); return {}; }

    dtQueryFilter filter;
    for (const float (&halfExtents)[3] : kHalfExtentsCandidates) {
        dtPolyRef startRef = 0, endRef = 0;
        float snappedStart[3], snappedEnd[3];

        if (!FindNearestPolyPreferFloor(q, filter, from, halfExtents,
                                        &startRef, snappedStart)) {
            continue;
        }
        if (!FindNearestPolyPreferFloor(q, filter, to, halfExtents,
                                        &endRef, snappedEnd)) {
            continue;
        }

        dtPolyRef polys[kMaxPolys];
        int polyCount = 0;
        if (dtStatusFailed(q->findPath(startRef, endRef, snappedStart, snappedEnd,
                                       &filter, polys, &polyCount, kMaxPolys))
                || polyCount == 0
                || polys[polyCount - 1] != endRef) {
            continue;
        }

        float            straightPath[kMaxStraight * 3];
        unsigned char    straightFlags[kMaxStraight];
        dtPolyRef        straightRefs[kMaxStraight];
        int              straightCount = 0;
        q->findStraightPath(snappedStart, snappedEnd, polys, polyCount,
                            straightPath, straightFlags, straightRefs,
                            &straightCount, kMaxStraight);

        if (straightCount <= 0) {
            continue;
        }

        dtFreeNavMeshQuery(q);
        std::vector<TestWaypoint> result;
        result.reserve(static_cast<std::size_t>(straightCount));
        for (int i = 0; i < straightCount; ++i)
            result.push_back({straightPath[i*3], straightPath[i*3+1], straightPath[i*3+2]});
        return result;
    }

    dtFreeNavMeshQuery(q);
    return {};
}
