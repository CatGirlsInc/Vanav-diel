#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: hazhalm_testing_grounds",
          "[pathfinding][treasures_of_aht_urhgan][zone:hazhalm_testing_grounds]")
{
    RunZonePathfindingRegression("hazhalm_testing_grounds");
}
