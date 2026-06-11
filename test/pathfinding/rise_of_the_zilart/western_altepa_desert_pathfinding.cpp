#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: western_altepa_desert",
          "[pathfinding][rise_of_the_zilart][zone:western_altepa_desert]")
{
    RunZonePathfindingRegression("western_altepa_desert");
}
