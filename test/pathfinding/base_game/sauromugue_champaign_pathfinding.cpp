#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: sauromugue_champaign",
          "[pathfinding][base_game][zone:sauromugue_champaign]")
{
    RunZonePathfindingRegression("sauromugue_champaign");
}
