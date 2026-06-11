#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: eastern_altepa_desert",
          "[pathfinding][rise_of_the_zilart][zone:eastern_altepa_desert]")
{
    RunZonePathfindingRegression("eastern_altepa_desert");
}
