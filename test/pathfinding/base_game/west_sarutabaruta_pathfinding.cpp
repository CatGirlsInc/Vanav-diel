#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: west_sarutabaruta",
          "[pathfinding][base_game][zone:west_sarutabaruta]")
{
    RunZonePathfindingRegression("west_sarutabaruta");
}

TEST_CASE("Walk route zone-line traversability: west_sarutabaruta",
          "[pathfinding][base_game][routes][jeuno_walk][zone:west_sarutabaruta]")
{
    RunZoneLineMutualReachabilityRegression(
        "west_sarutabaruta",
        {"Windurst Waters", "Port Windurst", "East Sarutabaruta"});
}
