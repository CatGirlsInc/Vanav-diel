#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: east_ronfaure_s",
          "[pathfinding][wings_of_the_goddess][zone:east_ronfaure_s]")
{
    RunZonePathfindingRegression("east_ronfaure_s");
}
