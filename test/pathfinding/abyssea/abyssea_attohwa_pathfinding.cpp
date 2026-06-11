#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_attohwa",
          "[pathfinding][abyssea][zone:abyssea_attohwa]")
{
    RunZonePathfindingRegression("abyssea_attohwa");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_attohwa",
          "[pathfinding][abyssea][confluxes][zone:abyssea_attohwa]")
{
    RunDbNpcSequenceWalkChecks("abyssea_attohwa", "Veridical Conflux #%");
}
