#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: northern_san_d_oria",
          "[pathfinding][base_game][zone:northern_san_d_oria]")
{
    RunZonePathfindingRegression("northern_san_d_oria");
}

TEST_CASE("City homepoints reachable from zone lines: northern_san_d_oria",
          "[pathfinding][cities][homepoints][zone:northern_san_d_oria]")
{
    RunCityZoneLineToHomepointChecks(
        "northern_san_d_oria",
        {
            {-178.101f, -4.0f, -71.279f},
            {10.0f, 0.2f, -95.0f},
            {70.0f, 0.2f, -10.0f},
            {-133.0f, -12.0f, -195.0f},
        });
}
