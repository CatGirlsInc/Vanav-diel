#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: phomiuna_aqueducts",
          "[pathfinding][chains_of_promathia][zone:phomiuna_aqueducts]")
{
    RunZonePathfindingRegression("phomiuna_aqueducts");
}
