#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: west_ronfaure",
          "[pathfinding][base_game][zone:west_ronfaure]")
{
    RunZonePathfindingRegression("west_ronfaure");
}

TEST_CASE("Walk route zone-line traversability: west_ronfaure",
          "[pathfinding][base_game][routes][jeuno_walk][zone:west_ronfaure]")
{
    RunZoneLineMutualReachabilityRegression(
        "west_ronfaure",
        {"Southern San d'Oria", "Northern San d'Oria", "East Ronfaure", "La Theine Plateau"});
}
