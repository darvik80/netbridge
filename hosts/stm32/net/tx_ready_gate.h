#ifndef NET_TX_READY_GATE_H
#define NET_TX_READY_GATE_H

#include <cstdint>

namespace net {

/**
 * @brief Tracks whether the SPI slave still has bytes that the master must clock.
 *
 * The READY line may only fall once every queued byte has left the shifter, not
 * when the software FIFO empties: a filled DMA stage is still ahead of the
 * clock. The gate combines the FIFO occupancy with one flag per double-buffer
 * stage, so the master stops only when the FIFO and both stages are empty.
 *
 * The FIFO flag is owned by the thread that appends and the ISR that consumes;
 * the stage flags are touched only by the transfer-complete ISR.
 */
class TxReadyGate {
public:
    /** @brief Report whether the software FIFO currently holds encoded bytes. */
    void fifo_pending(bool pending) noexcept { fifo_ = pending; }

    /** @brief Mark a stage as fully clocked out. */
    void stage_clocked(uint8_t idx) noexcept { stage_[idx & 1u] = false; }

    /** @brief Record what the refilled stage contains. */
    void stage_loaded(uint8_t idx, bool has_data) noexcept { stage_[idx & 1u] = has_data; }

    /** @brief true while the master should keep clocking. */
    bool ready() const noexcept { return fifo_ || stage_[0] || stage_[1]; }

private:
    bool fifo_    = false;
    bool stage_[2] = {};
};

} // namespace net

#endif // NET_TX_READY_GATE_H
