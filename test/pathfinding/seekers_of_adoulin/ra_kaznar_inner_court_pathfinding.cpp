#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ra_kaznar_inner_court",
          "[pathfinding][seekers_of_adoulin][zone:ra_kaznar_inner_court]")
{
    RunZonePathfindingRegression("ra_kaznar_inner_court");
}
