#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: cloister_of_gales",
          "[pathfinding][rise_of_the_zilart][zone:cloister_of_gales]")
{
    RunZonePathfindingRegression("cloister_of_gales");
}
