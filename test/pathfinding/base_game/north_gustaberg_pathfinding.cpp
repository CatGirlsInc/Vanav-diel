#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: north_gustaberg",
          "[pathfinding][base_game][zone:north_gustaberg]")
{
    RunZonePathfindingRegression("north_gustaberg");
}

TEST_CASE("Walk route zone-line traversability: north_gustaberg",
          "[pathfinding][base_game][routes][jeuno_walk][zone:north_gustaberg]")
{
    RunZoneLineMutualReachabilityRegression(
        "north_gustaberg",
        {"South Gustaberg", "Konschtat Highlands"});
}
