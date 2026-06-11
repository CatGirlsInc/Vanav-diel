#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: dragon_s_aery",
          "[pathfinding][rise_of_the_zilart][zone:dragon_s_aery]")
{
    RunZonePathfindingRegression("dragon_s_aery");
}
