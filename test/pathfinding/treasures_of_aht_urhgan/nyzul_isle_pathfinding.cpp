#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: nyzul_isle",
          "[pathfinding][treasures_of_aht_urhgan][zone:nyzul_isle]")
{
    RunZonePathfindingRegression("nyzul_isle");
}
