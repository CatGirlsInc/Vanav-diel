#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: qu_bia_arena",
          "[pathfinding][base_game][zone:qu_bia_arena]")
{
    RunZonePathfindingRegression("qu_bia_arena");
}
