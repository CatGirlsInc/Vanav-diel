#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: throne_room_s",
          "[pathfinding][wings_of_the_goddess][zone:throne_room_s]")
{
    RunZonePathfindingRegression("throne_room_s");
}
