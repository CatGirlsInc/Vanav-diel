#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ru_lude_gardens",
          "[pathfinding][base_game][zone:ru_lude_gardens]")
{
    RunZonePathfindingRegression("ru_lude_gardens");
}
