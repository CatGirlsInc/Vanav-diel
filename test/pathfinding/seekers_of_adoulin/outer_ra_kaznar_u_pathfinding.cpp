#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: outer_ra_kaznar_u",
          "[pathfinding][seekers_of_adoulin][zone:outer_ra_kaznar_u]")
{
    RunZonePathfindingRegression("outer_ra_kaznar_u");
}
