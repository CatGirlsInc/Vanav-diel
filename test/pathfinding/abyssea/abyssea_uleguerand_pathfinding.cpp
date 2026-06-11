#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_uleguerand",
          "[pathfinding][abyssea][zone:abyssea_uleguerand]")
{
    RunZonePathfindingRegression("abyssea_uleguerand");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_uleguerand",
          "[pathfinding][abyssea][confluxes][zone:abyssea_uleguerand]")
{
    RunDbNpcCustomSequenceWalkChecks(
        "abyssea_uleguerand",
        "Veridical Conflux #%",
        {1, 4, 5, 6, 7},
        false);

    RunDbNpcCustomSequenceWalkChecks(
        "abyssea_uleguerand",
        "Veridical Conflux #%",
        {1, 2, 8},
        false);
}
