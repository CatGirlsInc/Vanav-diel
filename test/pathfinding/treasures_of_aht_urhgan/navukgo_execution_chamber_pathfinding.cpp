#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: navukgo_execution_chamber",
          "[pathfinding][treasures_of_aht_urhgan][zone:navukgo_execution_chamber]")
{
    RunZonePathfindingRegression("navukgo_execution_chamber");
}
