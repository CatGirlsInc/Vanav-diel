#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: foret_de_hennetiel",
          "[pathfinding][seekers_of_adoulin][zone:foret_de_hennetiel]")
{
    RunZonePathfindingRegression("foret_de_hennetiel");
}
