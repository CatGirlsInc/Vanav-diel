#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: waughroon_shrine",
          "[pathfinding][base_game][zone:waughroon_shrine]")
{
    RunZonePathfindingRegression("waughroon_shrine");
}
