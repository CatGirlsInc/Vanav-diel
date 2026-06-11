#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: sea_serpent_grotto",
          "[pathfinding][rise_of_the_zilart][zone:sea_serpent_grotto]")
{
    RunZonePathfindingRegression("sea_serpent_grotto");
}
