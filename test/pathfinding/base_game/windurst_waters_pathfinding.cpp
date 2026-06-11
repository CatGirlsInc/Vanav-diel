#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: windurst_waters",
          "[pathfinding][base_game][zone:windurst_waters]")
{
    RunZonePathfindingRegression("windurst_waters");
}

TEST_CASE("City homepoints reachable from zone lines: windurst_waters",
          "[pathfinding][cities][homepoints][zone:windurst_waters]")
{
    RunCityZoneLineToDbHomepointChecks("windurst_waters", "zone_graph.db", 4);
}
