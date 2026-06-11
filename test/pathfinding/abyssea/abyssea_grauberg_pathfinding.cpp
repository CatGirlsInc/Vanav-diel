#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_grauberg",
          "[pathfinding][abyssea][zone:abyssea_grauberg]")
{
    RunZonePathfindingRegression("abyssea_grauberg");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_grauberg",
          "[pathfinding][abyssea][confluxes][zone:abyssea_grauberg]")
{
    RunDbNpcSequenceWalkChecks("abyssea_grauberg", "Veridical Conflux #%");
}
