#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: cloister_of_flames",
          "[pathfinding][rise_of_the_zilart][zone:cloister_of_flames]")
{
    RunZonePathfindingRegression("cloister_of_flames");
}
