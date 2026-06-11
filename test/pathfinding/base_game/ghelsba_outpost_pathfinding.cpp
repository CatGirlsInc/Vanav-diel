#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ghelsba_outpost",
          "[pathfinding][base_game][zone:ghelsba_outpost]")
{
    RunZonePathfindingRegression("ghelsba_outpost");
}
