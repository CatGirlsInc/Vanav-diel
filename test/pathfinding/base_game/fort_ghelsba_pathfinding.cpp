#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: fort_ghelsba",
          "[pathfinding][base_game][zone:fort_ghelsba]")
{
    RunZonePathfindingRegression("fort_ghelsba");
}
