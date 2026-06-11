#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: valkurm_dunes",
          "[pathfinding][base_game][zone:valkurm_dunes]")
{
    RunZonePathfindingRegression("valkurm_dunes");
}

TEST_CASE("Walk route zone-line traversability: valkurm_dunes",
          "[pathfinding][base_game][routes][jeuno_walk][zone:valkurm_dunes]")
{
    RunZoneLineMutualReachabilityRegression(
        "valkurm_dunes",
        {"La Theine Plateau", "Konschtat Highlands"});
}
