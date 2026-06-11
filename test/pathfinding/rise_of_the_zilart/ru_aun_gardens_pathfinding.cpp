#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ru_aun_gardens",
          "[pathfinding][rise_of_the_zilart][zone:ru_aun_gardens]")
{
    RunZonePathfindingRegression("ru_aun_gardens");
}
