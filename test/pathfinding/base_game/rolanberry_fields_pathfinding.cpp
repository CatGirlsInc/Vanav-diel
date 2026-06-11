#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: rolanberry_fields",
          "[pathfinding][base_game][zone:rolanberry_fields]")
{
    RunZonePathfindingRegression("rolanberry_fields");
}

TEST_CASE("Walk route zone-line traversability: rolanberry_fields",
          "[pathfinding][base_game][routes][jeuno_walk][zone:rolanberry_fields]")
{
    RunZoneLineMutualReachabilityRegression(
        "rolanberry_fields",
        {"Pashhow Marshlands", "Batallia Downs", "Lower Jeuno"});
}
