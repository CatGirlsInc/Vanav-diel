#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: throne_room",
          "[pathfinding][base_game][zone:throne_room]")
{
    RunZonePathfindingRegression("throne_room");
}
