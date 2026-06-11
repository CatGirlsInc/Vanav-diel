#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: east_ronfaure",
          "[pathfinding][base_game][zone:east_ronfaure]")
{
    RunZonePathfindingRegression("east_ronfaure");
}

TEST_CASE("Walk route zone-line traversability: east_ronfaure",
          "[pathfinding][base_game][routes][jeuno_walk][zone:east_ronfaure]")
{
    RunZoneLineMutualReachabilityRegression(
        "east_ronfaure",
        {"Southern San d'Oria", "West Ronfaure"});
}
