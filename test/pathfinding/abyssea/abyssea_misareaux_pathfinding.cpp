#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_misareaux",
          "[pathfinding][abyssea][zone:abyssea_misareaux]")
{
    RunZonePathfindingRegression("abyssea_misareaux");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_misareaux",
          "[pathfinding][abyssea][confluxes][zone:abyssea_misareaux]")
{
    RunDbNpcSequenceWalkChecks("abyssea_misareaux", "Veridical Conflux #%");
}
