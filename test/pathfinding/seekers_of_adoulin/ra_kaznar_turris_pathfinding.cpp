#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ra_kaznar_turris",
          "[pathfinding][seekers_of_adoulin][zone:ra_kaznar_turris]")
{
    RunZonePathfindingRegression("ra_kaznar_turris");
}
