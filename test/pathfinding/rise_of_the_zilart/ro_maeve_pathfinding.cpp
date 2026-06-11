#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ro_maeve",
          "[pathfinding][rise_of_the_zilart][zone:ro_maeve]")
{
    RunZonePathfindingRegression("ro_maeve");
}
