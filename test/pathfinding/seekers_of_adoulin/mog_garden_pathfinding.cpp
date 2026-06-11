#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: mog_garden",
          "[pathfinding][seekers_of_adoulin][zone:mog_garden]")
{
    RunZonePathfindingRegression("mog_garden");
}
