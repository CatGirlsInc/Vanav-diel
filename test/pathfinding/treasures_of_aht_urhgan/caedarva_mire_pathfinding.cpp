#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: caedarva_mire",
          "[pathfinding][treasures_of_aht_urhgan][zone:caedarva_mire]")
{
    RunZonePathfindingRegression("caedarva_mire");
}
