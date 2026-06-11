#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: tahrongi_canyon",
          "[pathfinding][base_game][zone:tahrongi_canyon]")
{
    RunZonePathfindingRegression("tahrongi_canyon");
}

TEST_CASE("Walk route zone-line traversability: tahrongi_canyon",
          "[pathfinding][base_game][routes][jeuno_walk][zone:tahrongi_canyon]")
{
    RunZoneLineMutualReachabilityRegression(
        "tahrongi_canyon",
        {"East Sarutabaruta", "Buburimu Peninsula"});
}
