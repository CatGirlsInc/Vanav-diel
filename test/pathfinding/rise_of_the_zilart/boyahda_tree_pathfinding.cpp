#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: boyahda_tree",
          "[pathfinding][rise_of_the_zilart][zone:boyahda_tree]")
{
    RunZonePathfindingRegression("boyahda_tree");
}
