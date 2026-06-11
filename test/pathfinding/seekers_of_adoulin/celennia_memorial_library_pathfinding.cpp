#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: celennia_memorial_library",
          "[pathfinding][seekers_of_adoulin][zone:celennia_memorial_library]")
{
    RunZonePathfindingRegression("celennia_memorial_library");
}
