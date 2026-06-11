#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: horlais_peak",
          "[pathfinding][base_game][zone:horlais_peak]")
{
    RunZonePathfindingRegression("horlais_peak");
}
