#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: gusgen_mines",
          "[pathfinding][base_game][zone:gusgen_mines]")
{
    RunZonePathfindingRegression("gusgen_mines");
}
