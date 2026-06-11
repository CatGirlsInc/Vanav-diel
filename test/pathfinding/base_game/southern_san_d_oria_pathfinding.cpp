#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: southern_san_d_oria",
          "[pathfinding][base_game][zone:southern_san_d_oria]")
{
    RunZonePathfindingRegression("southern_san_d_oria");
}

TEST_CASE("City homepoints reachable from zone lines: southern_san_d_oria",
          "[pathfinding][cities][homepoints][zone:southern_san_d_oria]")
{
    RunCityZoneLineToHomepointChecks(
        "southern_san_d_oria",
        {
            {-85.468f, -1.0f, 66.454f},
            {45.0f, -2.0f, 35.0f},
            {140.0f, 2.0f, -123.0f},
            {-165.0f, 1.0f, -11.0f},
        });
}
