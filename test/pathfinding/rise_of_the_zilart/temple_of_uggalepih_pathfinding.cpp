#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: temple_of_uggalepih",
          "[pathfinding][rise_of_the_zilart][zone:temple_of_uggalepih]")
{
    RunZonePathfindingRegression("temple_of_uggalepih");
}
