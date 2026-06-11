#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: jade_sepulcher",
          "[pathfinding][treasures_of_aht_urhgan][zone:jade_sepulcher]")
{
    RunZonePathfindingRegression("jade_sepulcher");
}
