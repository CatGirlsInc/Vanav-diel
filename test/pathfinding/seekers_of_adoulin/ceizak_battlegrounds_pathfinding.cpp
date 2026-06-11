#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ceizak_battlegrounds",
          "[pathfinding][seekers_of_adoulin][zone:ceizak_battlegrounds]")
{
    RunZonePathfindingRegression("ceizak_battlegrounds");
}
