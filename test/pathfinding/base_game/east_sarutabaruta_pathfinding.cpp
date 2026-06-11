#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: east_sarutabaruta",
          "[pathfinding][base_game][zone:east_sarutabaruta]")
{
    RunZonePathfindingRegression("east_sarutabaruta");
}

TEST_CASE("Walk route zone-line traversability: east_sarutabaruta",
          "[pathfinding][base_game][routes][jeuno_walk][zone:east_sarutabaruta]")
{
    RunZoneLineMutualReachabilityRegression(
        "east_sarutabaruta",
        {"Windurst Woods", "West Sarutabaruta", "Tahrongi Canyon"});
}
