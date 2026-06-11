#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: mount_kamihr",
          "[pathfinding][seekers_of_adoulin][zone:mount_kamihr]")
{
    RunZonePathfindingRegression("mount_kamihr");
}
