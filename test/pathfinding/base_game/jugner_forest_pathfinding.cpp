#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: jugner_forest",
          "[pathfinding][base_game][zone:jugner_forest]")
{
    RunZonePathfindingRegression("jugner_forest");
}
