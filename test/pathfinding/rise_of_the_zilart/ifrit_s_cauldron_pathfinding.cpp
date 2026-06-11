#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ifrit_s_cauldron",
          "[pathfinding][rise_of_the_zilart][zone:ifrit_s_cauldron]")
{
    RunZonePathfindingRegression("ifrit_s_cauldron");
}
