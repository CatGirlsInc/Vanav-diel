#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: wajaom_woodlands",
          "[pathfinding][treasures_of_aht_urhgan][zone:wajaom_woodlands]")
{
    RunZonePathfindingRegression("wajaom_woodlands");
}
