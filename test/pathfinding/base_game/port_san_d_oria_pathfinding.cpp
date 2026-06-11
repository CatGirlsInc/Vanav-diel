#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: port_san_d_oria",
          "[pathfinding][base_game][zone:port_san_d_oria]")
{
    RunZonePathfindingRegression("port_san_d_oria");
}

TEST_CASE("City homepoints reachable from zone lines: port_san_d_oria",
          "[pathfinding][cities][homepoints][zone:port_san_d_oria]")
{
    RunCityZoneLineToHomepointChecks(
        "port_san_d_oria",
        {
            {-38.0f, 4.0f, 63.0f},
            {48.0f, 12.0f, 105.0f},
            {-6.0f, 13.0f, 150.0f},
        });
}
