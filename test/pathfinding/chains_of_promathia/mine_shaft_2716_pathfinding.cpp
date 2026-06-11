#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: mine_shaft_2716",
          "[pathfinding][chains_of_promathia][zone:mine_shaft_2716]")
{
    RunZonePathfindingRegression("mine_shaft_2716");
}
