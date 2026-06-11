#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: konschtat_highlands",
          "[pathfinding][base_game][zone:konschtat_highlands]")
{
    RunZonePathfindingRegression("konschtat_highlands");
}

TEST_CASE("Walk route zone-line traversability: konschtat_highlands",
          "[pathfinding][base_game][routes][jeuno_walk][zone:konschtat_highlands]")
{
    RunZoneLineMutualReachabilityRegression(
        "konschtat_highlands",
        {"North Gustaberg", "Valkurm Dunes", "Pashhow Marshlands"});
}
