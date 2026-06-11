#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: zhayolm_remnants",
          "[pathfinding][treasures_of_aht_urhgan][zone:zhayolm_remnants]")
{
    RunZonePathfindingRegression("zhayolm_remnants");
}
