#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ferry_nashmau_al_zahbi",
          "[pathfinding][treasures_of_aht_urhgan][zone:ferry_nashmau_al_zahbi]")
{
    RunZonePathfindingRegression("ferry_nashmau_al_zahbi");
}
