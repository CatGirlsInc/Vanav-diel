#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: buburimu_peninsula",
          "[pathfinding][base_game][zone:buburimu_peninsula]")
{
    RunZonePathfindingRegression("buburimu_peninsula");
}

TEST_CASE("Walk route zone-line traversability: buburimu_peninsula",
          "[pathfinding][base_game][routes][jeuno_walk][zone:buburimu_peninsula]")
{
    RunZoneLineMutualReachabilityRegression(
        "buburimu_peninsula",
        {"Tahrongi Canyon", "Mhaura"});
}
