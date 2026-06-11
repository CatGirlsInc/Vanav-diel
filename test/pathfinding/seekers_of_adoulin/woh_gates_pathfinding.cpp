#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: woh_gates",
          "[pathfinding][seekers_of_adoulin][zone:woh_gates]")
{
    RunZonePathfindingRegression("woh_gates");
}
