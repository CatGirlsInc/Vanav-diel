#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: the_boyahda_tree",
          "[pathfinding][rise_of_the_zilart][zone:the_boyahda_tree]")
{
    RunZonePathfindingRegression("the_boyahda_tree");
}
