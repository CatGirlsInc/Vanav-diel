#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: chamber_of_oracles",
          "[pathfinding][rise_of_the_zilart][zone:chamber_of_oracles]")
{
    RunZonePathfindingRegression("chamber_of_oracles");
}
