#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: boneyard_gully",
          "[pathfinding][base_game][zone:boneyard_gully]")
{
    RunZonePathfindingRegression("boneyard_gully");
}
