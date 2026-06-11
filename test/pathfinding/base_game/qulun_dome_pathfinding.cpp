#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: qulun_dome",
          "[pathfinding][base_game][zone:qulun_dome]")
{
    RunZonePathfindingRegression("qulun_dome");
}
