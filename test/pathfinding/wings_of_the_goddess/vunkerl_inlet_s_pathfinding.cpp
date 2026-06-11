#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: vunkerl_inlet_s",
          "[pathfinding][wings_of_the_goddess][zone:vunkerl_inlet_s]")
{
    RunZonePathfindingRegression("vunkerl_inlet_s");
}
