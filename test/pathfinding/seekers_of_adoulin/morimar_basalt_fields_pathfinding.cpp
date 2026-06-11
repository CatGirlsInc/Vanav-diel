#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: morimar_basalt_fields",
          "[pathfinding][seekers_of_adoulin][zone:morimar_basalt_fields]")
{
    RunZonePathfindingRegression("morimar_basalt_fields");
}
