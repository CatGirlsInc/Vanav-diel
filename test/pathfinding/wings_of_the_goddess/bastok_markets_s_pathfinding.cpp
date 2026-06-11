#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: bastok_markets_s",
          "[pathfinding][wings_of_the_goddess][zone:bastok_markets_s]")
{
    RunZonePathfindingRegression("bastok_markets_s");
}
