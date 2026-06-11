#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ashu_talif",
          "[pathfinding][treasures_of_aht_urhgan][zone:ashu_talif]")
{
    RunZonePathfindingRegression("ashu_talif");
}
