#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: la_theine_plateau",
          "[pathfinding][base_game][zone:la_theine_plateau]")
{
    RunZonePathfindingRegression("la_theine_plateau");
}

TEST_CASE("Walk route zone-line traversability: la_theine_plateau",
          "[pathfinding][base_game][routes][jeuno_walk][zone:la_theine_plateau]")
{
    RunZoneLineMutualReachabilityRegression(
        "la_theine_plateau",
        {"West Ronfaure", "Valkurm Dunes"});
}
