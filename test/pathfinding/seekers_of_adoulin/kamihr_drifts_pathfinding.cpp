#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: kamihr_drifts",
          "[pathfinding][seekers_of_adoulin][zone:kamihr_drifts]")
{
    RunZonePathfindingRegression("kamihr_drifts");
}
