#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: western_adoulin",
          "[pathfinding][seekers_of_adoulin][zone:western_adoulin]")
{
    RunZonePathfindingRegression("western_adoulin");
}

TEST_CASE("City homepoints reachable from zone lines: western_adoulin",
          "[pathfinding][cities][homepoints][zone:western_adoulin]")
{
    RunCityZoneLineToHomepointChecks(
        "western_adoulin",
        {
            {-84.435f, -4.0f, 32.303f},
            {31.95f, 0.0f, 164.0f},
        });
}
