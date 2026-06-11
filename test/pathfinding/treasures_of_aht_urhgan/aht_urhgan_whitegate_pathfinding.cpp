#include "../zone_regression_common.h"
#include "../city_homepoints_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: aht_urhgan_whitegate",
          "[pathfinding][treasures_of_aht_urhgan][zone:aht_urhgan_whitegate]")
{
    RunZonePathfindingRegression("aht_urhgan_whitegate");
}

TEST_CASE("City homepoints reachable from zone lines: aht_urhgan_whitegate",
          "[pathfinding][cities][homepoints][zone:aht_urhgan_whitegate]")
{
    RunCityZoneLineToHomepointChecks(
        "aht_urhgan_whitegate",
        {
            {-21.129f, -0.001f, 20.944f},
            {130.0f, -0.001f, 16.0f},
            {-108.0f, 6.0f, -108.0f},
            {-99.0f, -0.001f, 68.0f},
        });
}
