#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: jugner_forest_s",
          "[pathfinding][wings_of_the_goddess][zone:jugner_forest_s]")
{
    RunZonePathfindingRegression("jugner_forest_s");
}
