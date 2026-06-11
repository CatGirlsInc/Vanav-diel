#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: altar_room",
          "[pathfinding][base_game][zone:altar_room]")
{
    RunZonePathfindingRegression("altar_room");
}
