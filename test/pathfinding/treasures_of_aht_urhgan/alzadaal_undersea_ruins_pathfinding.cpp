#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: alzadaal_undersea_ruins",
          "[pathfinding][treasures_of_aht_urhgan][zone:alzadaal_undersea_ruins]")
{
    RunZonePathfindingRegression("alzadaal_undersea_ruins");
}
