#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: bastok_mines",
          "[pathfinding][base_game][zone:bastok_mines]")
{
    RunZonePathfindingRegression("bastok_mines");
}

TEST_CASE("City homepoints reachable from zone lines: bastok_mines",
          "[pathfinding][cities][homepoints][zone:bastok_mines]")
{
    RunCityZoneLineToHomepointChecks(
        "bastok_mines",
        {
            {39.189f, 0.0f, 42.618f},
            {118.0f, -1.0f, 58.0f},
            {87.0f, -7.0f, -1.0f},
        });
}
