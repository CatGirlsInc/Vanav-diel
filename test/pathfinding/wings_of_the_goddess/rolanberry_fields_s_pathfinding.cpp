#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: rolanberry_fields_s",
          "[pathfinding][wings_of_the_goddess][zone:rolanberry_fields_s]")
{
    RunZonePathfindingRegression("rolanberry_fields_s");
}
