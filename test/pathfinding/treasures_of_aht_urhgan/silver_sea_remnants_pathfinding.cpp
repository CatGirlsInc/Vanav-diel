#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: silver_sea_remnants",
          "[pathfinding][treasures_of_aht_urhgan][zone:silver_sea_remnants]")
{
    RunZonePathfindingRegression("silver_sea_remnants");
}
