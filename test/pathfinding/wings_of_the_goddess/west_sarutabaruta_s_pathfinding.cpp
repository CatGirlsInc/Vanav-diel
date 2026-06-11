#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: west_sarutabaruta_s",
          "[pathfinding][wings_of_the_goddess][zone:west_sarutabaruta_s]")
{
    RunZonePathfindingRegression("west_sarutabaruta_s");
}
