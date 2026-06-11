#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: al_zahbi",
          "[pathfinding][treasures_of_aht_urhgan][zone:al_zahbi]")
{
    RunZonePathfindingRegression("al_zahbi");
}
