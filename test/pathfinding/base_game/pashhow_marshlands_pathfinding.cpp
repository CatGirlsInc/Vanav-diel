#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: pashhow_marshlands",
          "[pathfinding][base_game][zone:pashhow_marshlands]")
{
    RunZonePathfindingRegression("pashhow_marshlands");
}

TEST_CASE("Walk route zone-line traversability: pashhow_marshlands",
          "[pathfinding][base_game][routes][jeuno_walk][zone:pashhow_marshlands]")
{
    RunZoneLineMutualReachabilityRegression(
        "pashhow_marshlands",
        {"Konschtat Highlands", "Rolanberry Fields"});
}
