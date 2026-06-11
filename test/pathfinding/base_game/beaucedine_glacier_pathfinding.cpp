#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: beaucedine_glacier",
          "[pathfinding][base_game][zone:beaucedine_glacier]")
{
    RunZonePathfindingRegression("beaucedine_glacier");
}
