#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: port_windurst",
          "[pathfinding][base_game][zone:port_windurst]")
{
    RunZonePathfindingRegression("port_windurst");
}

TEST_CASE("City homepoints reachable from zone lines: port_windurst",
          "[pathfinding][cities][homepoints][zone:port_windurst]")
{
    RunCityZoneLineToHomepointChecks(
        "port_windurst",
        {
            {-188.0f, 4.0f, -101.0f},
            {-207.0f, 8.159f, -210.0f},
            {180.0f, 12.0f, -226.0f},
        });
}
