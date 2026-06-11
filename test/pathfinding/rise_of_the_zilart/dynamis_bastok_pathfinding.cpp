#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: dynamis_bastok",
          "[pathfinding][rise_of_the_zilart][zone:dynamis_bastok]")
{
    RunZonePathfindingRegression("dynamis_bastok");
}
