#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: windurst_woods",
          "[pathfinding][base_game][zone:windurst_woods]")
{
    RunZonePathfindingRegression("windurst_woods");
}

TEST_CASE("City homepoints reachable from zone lines: windurst_woods",
          "[pathfinding][cities][homepoints][zone:windurst_woods]")
{
    RunCityZoneLineToHomepointChecks(
        "windurst_woods",
        {
            {9.088f, 2.5f, 0.383f},
            {107.0f, 5.0f, 56.0f},
            {-92.0f, 5.0f, -62.0f},
            {74.0f, 7.5f, 139.0f},
            {-43.5f, 0.0f, 145.0f},
        });
}
