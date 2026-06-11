#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: bastok_markets",
          "[pathfinding][base_game][zone:bastok_markets]")
{
    RunZonePathfindingRegression("bastok_markets");
}

TEST_CASE("City homepoints reachable from zone lines: bastok_markets",
          "[pathfinding][cities][homepoints][zone:bastok_markets]")
{
    RunCityZoneLineToHomepointChecks(
        "bastok_markets",
        {
            {-344.0f, 10.0f, 155.0f},
            {-328.0f, 12.0f, 33.0f},
            {-189.0f, 8.0f, -26.0f},
            {-191.0f, 6.0f, -69.0f},
        });
}
