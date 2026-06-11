#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: bhaflau_remnants",
          "[pathfinding][treasures_of_aht_urhgan][zone:bhaflau_remnants]")
{
    RunZonePathfindingRegression("bhaflau_remnants");
}
