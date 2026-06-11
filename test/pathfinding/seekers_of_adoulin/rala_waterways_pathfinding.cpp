#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: rala_waterways",
          "[pathfinding][seekers_of_adoulin][zone:rala_waterways]")
{
    RunZonePathfindingRegression("rala_waterways");
}
