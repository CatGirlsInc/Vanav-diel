#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: mount_zhayolm",
          "[pathfinding][treasures_of_aht_urhgan][zone:mount_zhayolm]")
{
    RunZonePathfindingRegression("mount_zhayolm");
}
