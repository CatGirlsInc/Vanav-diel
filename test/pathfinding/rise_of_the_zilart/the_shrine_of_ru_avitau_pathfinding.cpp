#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: the_shrine_of_ru_avitau",
          "[pathfinding][rise_of_the_zilart][zone:the_shrine_of_ru_avitau]")
{
    RunZonePathfindingRegression("the_shrine_of_ru_avitau");
}
