#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: quicksand_caves",
          "[pathfinding][rise_of_the_zilart][zone:quicksand_caves]")
{
    RunZonePathfindingRegression("quicksand_caves");
}
