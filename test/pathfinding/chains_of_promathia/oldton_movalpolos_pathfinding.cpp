#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: oldton_movalpolos",
          "[pathfinding][chains_of_promathia][zone:oldton_movalpolos]")
{
    RunZonePathfindingRegression("oldton_movalpolos");
}
