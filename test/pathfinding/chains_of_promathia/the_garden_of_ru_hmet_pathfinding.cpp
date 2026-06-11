#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: the_garden_of_ru_hmet",
          "[pathfinding][chains_of_promathia][zone:the_garden_of_ru_hmet]")
{
    RunZonePathfindingRegression("the_garden_of_ru_hmet");
}
