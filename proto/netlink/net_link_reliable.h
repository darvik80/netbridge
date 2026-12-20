#ifndef NETLINK_NET_LINK_RELIABLE_H
#define NETLINK_NET_LINK_RELIABLE_H

/**
 * @file net_link_reliable.h
 * @brief Sequence, cumulative ACK and the retransmit window for netlink Data.
 *
 * Used only after both peers advertise kFeatureAck. Sequence numbers live in
 * Data req_id and start at 1; 0 stays the legacy "no sequence" value. The ACK
 * is the last in-order sequence the receiver accepted, carried as the second
 * u16 of a Window frame. Unacked payloads stay in a byte ring no larger than
 * the credit window and are sent again after kAckTimeoutMs.
 */

#include <cstring>
#include <stdint.h>

#include "net_link_proto.h"

namespace netlink {

constexpr uint32_t kAckTimeoutMs = 40u;
constexpr uint16_t kReliableSlots = 192u;

/** @brief Next Data sequence. 0 is skipped so it never looks like a legacy frame. */
inline uint16_t next_data_seq(uint16_t seq) noexcept
{
    ++seq;
    return seq == 0u ? 1u : seq;
}

/**
 * @brief true when @p seq has already been covered by cumulative @p ack.
 *
 * Signed difference keeps the test correct across the u16 wrap. The credit
 * window holds far fewer than 32768 frames, so the comparison cannot alias.
 */
inline bool seq_acked(uint16_t ack, uint16_t seq) noexcept
{
    return seq != 0u && static_cast<int16_t>(ack - seq) >= 0;
}

/** @brief In-order Data receiver. Duplicates and gaps are rejected. */
class ReliableRx {
public:
    void reset() noexcept
    {
        next_ = 1u;
        ack_ = 0u;
    }

    uint16_t ack() const noexcept { return ack_; }
    uint16_t next() const noexcept { return next_; }

    /** @brief true when @p seq is the next frame that may be delivered. */
    bool is_next(uint16_t seq) const noexcept { return seq == next_; }

    /** @brief Record an in-order delivery. Caller must have checked is_next(). */
    void accept(uint16_t seq) noexcept
    {
        ack_ = seq;
        next_ = next_data_seq(seq);
    }

private:
    uint16_t next_ = 1u;
    uint16_t ack_ = 0u;
};

/**
 * @brief Unacked Data payloads, packed into one credit window.
 *
 * push() copies the payload. ack() drops every frame the peer has covered.
 * A failed first send removes the newest frame with pop_tail().
 */
class ReliableTx {
public:
    struct View {
        uint16_t seq;
        uint16_t len;
        const uint8_t* data;
    };

    void reset() noexcept
    {
        head_ = 0u;
        count_ = 0u;
        used_ = 0u;
        next_seq_ = 1u;
    }

    uint16_t count() const noexcept { return count_; }
    uint16_t next_seq() const noexcept { return next_seq_; }

    bool can_push(uint16_t len) const noexcept
    {
        return len != 0u && count_ < kReliableSlots &&
               static_cast<uint32_t>(used_) + len <= kRxWindowBytes;
    }

    /** @brief Store one payload and assign its sequence. 0 if the window is full. */
    uint16_t push(const uint8_t* payload, uint16_t len, uint32_t now_ms) noexcept
    {
        if (!payload || !can_push(len)) return 0u;
        Meta& slot = meta_[index(count_)];
        slot.seq = next_seq_;
        slot.len = len;
        slot.sent_ms = now_ms;
        std::memcpy(data_ + used_, payload, len);
        used_ = static_cast<uint16_t>(used_ + len);
        ++count_;
        const uint16_t seq = next_seq_;
        next_seq_ = next_data_seq(next_seq_);
        return seq;
    }

    /** @brief Drop the newest frame when its first transmission never left. */
    void pop_tail() noexcept
    {
        if (count_ == 0u) return;
        --count_;
        const Meta& slot = meta_[index(count_)];
        used_ = static_cast<uint16_t>(used_ - slot.len);
        next_seq_ = slot.seq;
    }

    /** @brief Release every frame covered by cumulative @p ack. */
    void ack(uint16_t ack) noexcept
    {
        while (count_ != 0u && seq_acked(ack, meta_[head_].seq)) {
            const uint16_t len = meta_[head_].len;
            used_ = static_cast<uint16_t>(used_ - len);
            if (used_ != 0u) std::memmove(data_, data_ + len, used_);
            head_ = static_cast<uint16_t>((head_ + 1u) % kReliableSlots);
            --count_;
        }
    }

    /** @brief true when the oldest unacked frame has waited kAckTimeoutMs. */
    bool due(uint32_t now_ms) const noexcept
    {
        return count_ != 0u && (now_ms - meta_[head_].sent_ms) >= kAckTimeoutMs;
    }

    /** @brief Restart the retransmit timer on every frame still waiting. */
    void stamp(uint32_t now_ms) noexcept
    {
        for (uint16_t i = 0; i < count_; ++i) meta_[index(i)].sent_ms = now_ms;
    }

    /** @brief Frame @p i in send order. data points into the ring until the next ack/push. */
    bool at(uint16_t i, View& out) const noexcept
    {
        if (i >= count_) return false;
        uint16_t off = 0u;
        for (uint16_t n = 0; n < i; ++n) off = static_cast<uint16_t>(off + meta_[index(n)].len);
        const Meta& slot = meta_[index(i)];
        out.seq = slot.seq;
        out.len = slot.len;
        out.data = data_ + off;
        return true;
    }

    uint16_t head_seq() const noexcept { return count_ == 0u ? 0u : meta_[head_].seq; }

private:
    struct Meta {
        uint16_t seq;
        uint16_t len;
        uint32_t sent_ms;
    };

    uint16_t index(uint16_t i) const noexcept
    {
        return static_cast<uint16_t>((head_ + i) % kReliableSlots);
    }

    Meta meta_[kReliableSlots]{};
    uint8_t data_[kRxWindowBytes]{};
    uint16_t head_ = 0u;
    uint16_t count_ = 0u;
    uint16_t used_ = 0u;
    uint16_t next_seq_ = 1u;
};

} // namespace netlink

#endif // NETLINK_NET_LINK_RELIABLE_H
