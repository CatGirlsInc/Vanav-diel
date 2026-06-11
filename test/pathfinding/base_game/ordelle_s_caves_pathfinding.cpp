#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ordelle_s_caves",
          "[pathfinding][base_game][zone:ordelle_s_caves]")
{
    RunZonePathfindingRegression("ordelle_s_caves");
}
