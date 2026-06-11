#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: dynamis_windurst",
          "[pathfinding][rise_of_the_zilart][zone:dynamis_windurst]")
{
    RunZonePathfindingRegression("dynamis_windurst");
}
