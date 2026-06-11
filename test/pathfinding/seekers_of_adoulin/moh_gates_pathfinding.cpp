#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: moh_gates",
          "[pathfinding][seekers_of_adoulin][zone:moh_gates]")
{
    RunZonePathfindingRegression("moh_gates");
}
