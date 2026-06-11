#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: port_bastok",
          "[pathfinding][base_game][zone:port_bastok]")
{
    RunZonePathfindingRegression("port_bastok");
}

TEST_CASE("City homepoints reachable from zone lines: port_bastok",
          "[pathfinding][cities][homepoints][zone:port_bastok]")
{
    RunCityZoneLineToHomepointChecks(
        "port_bastok",
        {
            {126.0f, -8.5f, -8.0f},
            {40.0f, -8.5f, 238.0f},
            {-127.0f, 6.0f, -10.0f},
        });
}
