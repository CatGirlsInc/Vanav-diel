#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: bhaflau_thickets",
          "[pathfinding][treasures_of_aht_urhgan][zone:bhaflau_thickets]")
{
    RunZonePathfindingRegression("bhaflau_thickets");
}
