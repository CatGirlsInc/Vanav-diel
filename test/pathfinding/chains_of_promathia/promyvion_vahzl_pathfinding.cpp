#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: promyvion_vahzl",
          "[pathfinding][chains_of_promathia][zone:promyvion_vahzl]")
{
    RunZonePathfindingRegression("promyvion_vahzl");
}
