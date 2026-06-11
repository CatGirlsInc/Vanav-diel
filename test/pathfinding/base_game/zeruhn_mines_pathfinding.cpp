#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: zeruhn_mines",
          "[pathfinding][base_game][zone:zeruhn_mines]")
{
    RunZonePathfindingRegression("zeruhn_mines");
}
