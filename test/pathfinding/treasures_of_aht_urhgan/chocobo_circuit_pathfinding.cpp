#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: chocobo_circuit",
          "[pathfinding][treasures_of_aht_urhgan][zone:chocobo_circuit]")
{
    RunZonePathfindingRegression("chocobo_circuit");
}
