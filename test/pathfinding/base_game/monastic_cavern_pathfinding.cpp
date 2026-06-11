#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: monastic_cavern",
          "[pathfinding][base_game][zone:monastic_cavern]")
{
    RunZonePathfindingRegression("monastic_cavern");
}
