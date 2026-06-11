#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: dho_gates",
          "[pathfinding][seekers_of_adoulin][zone:dho_gates]")
{
    RunZonePathfindingRegression("dho_gates");
}
