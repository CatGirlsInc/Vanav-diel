#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: castle_oztroja",
          "[pathfinding][base_game][zone:castle_oztroja]")
{
    RunZonePathfindingRegression("castle_oztroja");
}
