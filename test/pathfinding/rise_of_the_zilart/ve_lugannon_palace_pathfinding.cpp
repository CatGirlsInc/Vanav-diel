#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ve_lugannon_palace",
          "[pathfinding][rise_of_the_zilart][zone:ve_lugannon_palace]")
{
    RunZonePathfindingRegression("ve_lugannon_palace");
}
