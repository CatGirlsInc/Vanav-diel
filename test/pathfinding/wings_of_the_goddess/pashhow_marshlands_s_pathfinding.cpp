#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: pashhow_marshlands_s",
          "[pathfinding][wings_of_the_goddess][zone:pashhow_marshlands_s]")
{
    RunZonePathfindingRegression("pashhow_marshlands_s");
}
