#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: marjami_ravine",
          "[pathfinding][seekers_of_adoulin][zone:marjami_ravine]")
{
    RunZonePathfindingRegression("marjami_ravine");
}
