#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: sih_gates",
          "[pathfinding][seekers_of_adoulin][zone:sih_gates]")
{
    RunZonePathfindingRegression("sih_gates");
}
