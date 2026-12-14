//------------------------------------------------------------------------------
/**
 * @file tx_ready_gate_test.cpp
 * @brief Host tests for the SPI TX READY gate: the line may fall only after the
 *        FIFO and both double-buffer stages are empty.
 */
#include <doctest.h>

#include "net/tx_ready_gate.h"

TEST_CASE("READY starts low")
{
    net::TxReadyGate gate;
    CHECK_FALSE(gate.ready());
}

TEST_CASE("READY rises with a queued byte")
{
    net::TxReadyGate gate;
    gate.fifo_pending(true);
    CHECK(gate.ready());
}

TEST_CASE("READY survives FIFO drain while a filled stage remains")
{
    net::TxReadyGate gate;
    gate.fifo_pending(true);

    // First transfer-complete: the retired stage had no data, the refill took
    // the whole queued frame and emptied the FIFO.
    gate.stage_clocked(0);
    gate.stage_loaded(0, true);
    gate.fifo_pending(false);
    CHECK(gate.ready());

    // Second transfer-complete: the other stage also carries data.
    gate.stage_clocked(1);
    gate.stage_loaded(1, true);
    CHECK(gate.ready());
}

TEST_CASE("READY falls only after both data stages are clocked")
{
    net::TxReadyGate gate;
    gate.fifo_pending(true);
    gate.stage_clocked(0);
    gate.stage_loaded(0, true);
    gate.stage_clocked(1);
    gate.stage_loaded(1, true);
    gate.fifo_pending(false);
    CHECK(gate.ready());

    // Both stages have now left the shifter and the refills are padding.
    gate.stage_clocked(0);
    gate.stage_loaded(0, false);
    CHECK(gate.ready());
    gate.stage_clocked(1);
    gate.stage_loaded(1, false);
    CHECK_FALSE(gate.ready());
}

TEST_CASE("Padding refills never raise READY")
{
    net::TxReadyGate gate;
    gate.stage_clocked(0);
    gate.stage_loaded(0, false);
    gate.stage_clocked(1);
    gate.stage_loaded(1, false);
    CHECK_FALSE(gate.ready());

    gate.fifo_pending(true);
    CHECK(gate.ready());
    gate.fifo_pending(false);
    CHECK_FALSE(gate.ready());
}
