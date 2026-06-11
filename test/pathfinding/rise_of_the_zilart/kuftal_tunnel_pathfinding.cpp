#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: kuftal_tunnel",
          "[pathfinding][rise_of_the_zilart][zone:kuftal_tunnel]")
{
    RunZonePathfindingRegression("kuftal_tunnel");
}
