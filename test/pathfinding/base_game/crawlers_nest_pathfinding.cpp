#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: crawlers_nest",
          "[pathfinding][base_game][zone:crawlers_nest]")
{
    RunZonePathfindingRegression("crawlers_nest");
}
