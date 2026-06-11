#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: norg",
          "[pathfinding][rise_of_the_zilart][zone:norg]")
{
    RunZonePathfindingRegression("norg");
}

TEST_CASE("City homepoints reachable from zone lines: norg",
          "[pathfinding][cities][homepoints][zone:norg]")
{
    RunCityZoneLineToHomepointChecks(
        "norg",
        {
            {-26.91f, -0.296f, 47.164f},
            {-65.0f, 5.0f, -54.0f},
        });
}
