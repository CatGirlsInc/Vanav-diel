#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: crawlers_nest_s",
          "[pathfinding][wings_of_the_goddess][zone:crawlers_nest_s]")
{
    RunZonePathfindingRegression("crawlers_nest_s");
}
