#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ghoyu_s_reverie",
          "[pathfinding][wings_of_the_goddess][zone:ghoyu_s_reverie]")
{
    RunZonePathfindingRegression("ghoyu_s_reverie");
}
