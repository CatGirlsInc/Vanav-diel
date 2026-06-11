#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: bearclaw_pinnacle",
          "[pathfinding][base_game][zone:bearclaw_pinnacle]")
{
    RunZonePathfindingRegression("bearclaw_pinnacle");
}
