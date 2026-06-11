#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: batallia_downs",
          "[pathfinding][base_game][zone:batallia_downs]")
{
    RunZonePathfindingRegression("batallia_downs");
}

TEST_CASE("Walk route zone-line traversability: batallia_downs",
          "[pathfinding][base_game][routes][jeuno_walk][zone:batallia_downs]")
{
    RunZoneLineMutualReachabilityRegression(
        "batallia_downs",
        {"Rolanberry Fields", "Upper Jeuno"});
}
