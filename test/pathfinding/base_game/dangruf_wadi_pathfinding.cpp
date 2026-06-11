#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: dangruf_wadi",
          "[pathfinding][base_game][zone:dangruf_wadi]")
{
    RunZonePathfindingRegression("dangruf_wadi");
}
