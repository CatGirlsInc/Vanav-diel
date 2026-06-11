#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: arrapago_remnants",
          "[pathfinding][treasures_of_aht_urhgan][zone:arrapago_remnants]")
{
    RunZonePathfindingRegression("arrapago_remnants");
}
