#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: stellar_fulcrum",
          "[pathfinding][rise_of_the_zilart][zone:stellar_fulcrum]")
{
    RunZonePathfindingRegression("stellar_fulcrum");
}
