#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: cirdas_caverns",
          "[pathfinding][seekers_of_adoulin][zone:cirdas_caverns]")
{
    RunZonePathfindingRegression("cirdas_caverns");
}
