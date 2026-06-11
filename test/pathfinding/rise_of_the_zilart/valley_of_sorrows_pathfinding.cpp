#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: valley_of_sorrows",
          "[pathfinding][rise_of_the_zilart][zone:valley_of_sorrows]")
{
    RunZonePathfindingRegression("valley_of_sorrows");
}
