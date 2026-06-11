#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: korroloka_tunnel",
          "[pathfinding][rise_of_the_zilart][zone:korroloka_tunnel]")
{
    RunZonePathfindingRegression("korroloka_tunnel");
}
