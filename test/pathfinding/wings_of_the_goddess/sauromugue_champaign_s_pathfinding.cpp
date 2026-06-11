#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: sauromugue_champaign_s",
          "[pathfinding][wings_of_the_goddess][zone:sauromugue_champaign_s]")
{
    RunZonePathfindingRegression("sauromugue_champaign_s");
}
