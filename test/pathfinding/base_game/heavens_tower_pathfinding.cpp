#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: heavens_tower",
          "[pathfinding][base_game][zone:heavens_tower]")
{
    RunZonePathfindingRegression("heavens_tower");
}
