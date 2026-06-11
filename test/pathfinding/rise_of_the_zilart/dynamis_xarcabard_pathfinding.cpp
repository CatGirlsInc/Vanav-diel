#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: dynamis_xarcabard",
          "[pathfinding][rise_of_the_zilart][zone:dynamis_xarcabard]")
{
    RunZonePathfindingRegression("dynamis_xarcabard");
}
