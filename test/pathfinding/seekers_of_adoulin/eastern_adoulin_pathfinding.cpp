#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: eastern_adoulin",
          "[pathfinding][seekers_of_adoulin][zone:eastern_adoulin]")
{
    RunZonePathfindingRegression("eastern_adoulin");
}

TEST_CASE("City homepoints reachable from zone lines: eastern_adoulin",
          "[pathfinding][cities][homepoints][zone:eastern_adoulin]")
{
    RunCityZoneLineToHomepointChecks(
        "eastern_adoulin",
        {
            {-51.857f, 0.15f, -59.877f},
            {-51.5f, 0.15f, 96.5f},
        });
}
