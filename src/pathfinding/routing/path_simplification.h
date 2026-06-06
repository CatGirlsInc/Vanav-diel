#pragma once

#include <DetourNavMesh.h>
#include <DetourNavMeshQuery.h>

#include <vector>

namespace {

constexpr int kMaxRaycastPathPolys = 2048;

// Simplify a straight path by raycasting between non-adjacent waypoints
// to skip intermediate points that are visible (direct line-of-sight).
// Returns indices of waypoints to keep (always includes first and last).
std::vector<int> SimplifyStraightPath(
    dtNavMeshQuery* query,
    const dtQueryFilter& filter,
    const float* straightPath,
    const unsigned char* straightPathFlags,
    const dtPolyRef* straightPathRefs,
    int straightPathCount)
{
    std::vector<int> keep;
    if (!query || !straightPath || !straightPathFlags || !straightPathRefs || straightPathCount <= 0) {
        return keep;
    }

    keep.reserve(static_cast<std::size_t>(straightPathCount));
    keep.push_back(0);

    int anchor = 0;
    while (anchor < straightPathCount - 1) {
        int best = anchor + 1;
        const dtPolyRef startRef = (straightPathRefs[anchor] != 0)
            ? straightPathRefs[anchor]
            : (anchor > 0 ? straightPathRefs[anchor - 1] : 0);

        if (startRef != 0) {
            for (int candidate = anchor + 2; candidate < straightPathCount; ++candidate) {
                bool crossesOffMesh = false;
                for (int k = anchor + 1; k < candidate; ++k) {
                    if (straightPathFlags[k] & DT_STRAIGHTPATH_OFFMESH_CONNECTION) {
                        crossesOffMesh = true;
                        break;
                    }
                }
                if (crossesOffMesh) break;

                float t = 0.0f;
                float hitNormal[3] = {0.0f, 0.0f, 0.0f};
                dtPolyRef rayPolys[kMaxRaycastPathPolys];
                int rayPolyCount = 0;
                const dtStatus rc = query->raycast(
                    startRef,
                    &straightPath[anchor * 3],
                    &straightPath[candidate * 3],
                    &filter,
                    &t,
                    hitNormal,
                    rayPolys,
                    &rayPolyCount,
                    kMaxRaycastPathPolys);

                if (dtStatusFailed(rc)) break;
                if (t >= 0.999f) {
                    best = candidate;
                    continue;
                }
                break;
            }
        }

        keep.push_back(best);
        anchor = best;
    }

    return keep;
}

} // namespace
