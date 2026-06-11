#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: windurst_walls",
          "[pathfinding][base_game][zone:windurst_walls]")
{
    RunZonePathfindingRegression("windurst_walls");
}

TEST_CASE("City homepoints reachable from zone lines: windurst_walls",
          "[pathfinding][cities][homepoints][zone:windurst_walls]")
{
    RunCityZoneLineToHomepointChecks(
        "windurst_walls",
        {
            {-72.069f, 5.013f, -124.784f},
            {-212.0f, -0.001f, 99.0f},
            {31.0f, 6.5f, 40.0f},
        });
}
