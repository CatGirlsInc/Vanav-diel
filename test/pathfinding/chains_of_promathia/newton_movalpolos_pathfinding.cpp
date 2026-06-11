#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: newton_movalpolos",
          "[pathfinding][chains_of_promathia][zone:newton_movalpolos]")
{
    RunZonePathfindingRegression("newton_movalpolos");
}
