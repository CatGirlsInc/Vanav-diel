#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: beaucedine_glacier_s",
          "[pathfinding][wings_of_the_goddess][zone:beaucedine_glacier_s]")
{
    RunZonePathfindingRegression("beaucedine_glacier_s");
}
