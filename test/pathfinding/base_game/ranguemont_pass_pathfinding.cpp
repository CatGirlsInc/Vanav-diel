#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ranguemont_pass",
          "[pathfinding][base_game][zone:ranguemont_pass]")
{
    RunZonePathfindingRegression("ranguemont_pass");
}
