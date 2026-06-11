#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: sanctuary_of_zi_tah",
          "[pathfinding][rise_of_the_zilart][zone:sanctuary_of_zi_tah]")
{
    RunZonePathfindingRegression("sanctuary_of_zi_tah");
}
