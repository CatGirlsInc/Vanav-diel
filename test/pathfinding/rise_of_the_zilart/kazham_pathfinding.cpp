#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: kazham",
          "[pathfinding][rise_of_the_zilart][zone:kazham]")
{
    RunZonePathfindingRegression("kazham");
}

TEST_CASE("City homepoints reachable from zone lines: kazham",
          "[pathfinding][cities][homepoints][zone:kazham]")
{
    RunCityZoneLineToHomepointChecks(
        "kazham",
        {
            {77.654f, 13.0f, 94.457f},
        });
}
