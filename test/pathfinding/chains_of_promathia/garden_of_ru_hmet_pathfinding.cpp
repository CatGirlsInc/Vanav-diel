#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: garden_of_ru_hmet",
          "[pathfinding][chains_of_promathia][zone:garden_of_ru_hmet]")
{
    RunZonePathfindingRegression("garden_of_ru_hmet");
}
