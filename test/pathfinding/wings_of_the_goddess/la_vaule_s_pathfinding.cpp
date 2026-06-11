#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: la_vaule_s",
          "[pathfinding][wings_of_the_goddess][zone:la_vaule_s]")
{
    RunZonePathfindingRegression("la_vaule_s");
}
