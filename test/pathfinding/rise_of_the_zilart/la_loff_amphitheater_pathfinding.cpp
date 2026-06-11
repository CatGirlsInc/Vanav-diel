#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: la_loff_amphitheater",
          "[pathfinding][rise_of_the_zilart][zone:la_loff_amphitheater]")
{
    RunZonePathfindingRegression("la_loff_amphitheater");
}
