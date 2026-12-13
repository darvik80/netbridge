#ifndef NETLINK_NET_LINK_CODEC_H
#define NETLINK_NET_LINK_CODEC_H

/**
 * @file net_link_codec.h
 * @brief COBS framing, CRC-32C and payload helpers for the netlink bridge.
 *
 * Free of hardware, RTOS and allocation so the exact code that runs on the
 * STM32 and the ESP32-C3 is exercised by the host unit tests.
 */

#include <stddef.h>
#include <stdint.h>

#include "net_link_proto.h"

namespace netlink {

/** @brief Running CRC-32C (Castagnoli) state. Start with 0xFFFFFFFF. */
uint32_t crc32c_update(uint32_t state, const uint8_t* data, size_t len) noexcept;

/** @brief Finalise a CRC-32C state. */
inline uint32_t crc32c_final(uint32_t state) noexcept { return state ^ 0xFFFFFFFFu; }

/** @brief One-shot CRC-32C over @p data. */
inline uint32_t crc32c(const uint8_t* data, size_t len) noexcept
{
    return crc32c_final(crc32c_update(0xFFFFFFFFu, data, len));
}

/**
 * @brief COBS-encode @p len bytes into @p dst.
 * @return Encoded length (always >= 1), or 0 when @p dst is too small.
 */
size_t cobs_encode(const uint8_t* src, size_t len, uint8_t* dst, size_t cap) noexcept;

/**
 * @brief COBS-decode @p len bytes from @p src into @p dst.
 * @param[out] out_len  Decoded length on success.
 * @return false when the input is malformed or @p dst is too small.
 */
bool cobs_decode(const uint8_t* src, size_t len, uint8_t* dst, size_t cap,
                 size_t& out_len) noexcept;

/** @brief Decoded frame handed to the decoder callback. */
struct FrameView {
    FrameType     type;
    uint8_t       chan;
    uint8_t       flags;
    uint16_t      req_id;
    uint16_t      len;
    const uint8_t* payload;
};

/**
 * @brief Build one COBS frame with its 0x00 delimiter.
 *
 * @param[in]  type,chan,flags,req_id  Header fields.
 * @param[in]  payload,len             Payload (len <= kMaxPayload).
 * @param[out] out                     Destination buffer.
 * @param[in]  cap                     Capacity of @p out.
 * @return Bytes written including the delimiter, or 0 when it does not fit.
 */
size_t encode_frame(FrameType type, uint8_t chan, uint8_t flags, uint16_t req_id,
                    const uint8_t* payload, uint16_t len,
                    uint8_t* out, size_t cap) noexcept;

/**
 * @brief Streaming COBS decoder with CRC validation and resynchronisation.
 *
 * Any 0x00 byte ends the current frame. A frame that fails COBS decoding,
 * version check, length check or CRC is counted and dropped; decoding resumes
 * with the next byte after the delimiter, so boot noise can never wedge the
 * parser.
 */
class Decoder {
public:
    using Handler = void (*)(const FrameView& frame, void* ctx);

    Decoder() noexcept = default;

    void set_handler(Handler fn, void* ctx) noexcept
    {
        handler_ = fn;
        ctx_     = ctx;
    }

    /** @brief Drop any partially accumulated frame. */
    void reset() noexcept;

    /** @brief Feed raw bytes from the UART. */
    void feed(const uint8_t* data, size_t len) noexcept;

    /** @brief Frames delivered to the handler. */
    uint32_t frames() const noexcept { return frames_; }
    /** @brief Frames dropped on COBS/CRC/header failure. */
    uint32_t crc_errors() const noexcept { return crc_errors_; }
    /** @brief Frames dropped because the encoded frame exceeded the buffer. */
    uint32_t oversize() const noexcept { return oversize_; }

private:
    void byte(uint8_t b) noexcept;
    void finish() noexcept;

    Handler handler_ = nullptr;
    void*   ctx_     = nullptr;

    uint8_t  enc_[kMaxEncodedWire]{};
    size_t   enc_len_ = 0;
    bool     over_    = false;

    uint8_t  dec_[kMaxFrame]{};

    uint32_t frames_     = 0;
    uint32_t crc_errors_ = 0;
    uint32_t oversize_   = 0;
};

/** @brief Bounds-checked payload writer. */
class Writer {
public:
    Writer(uint8_t* buf, size_t cap) noexcept : buf_(buf), cap_(cap) {}

    bool put_u8(uint8_t v) noexcept;
    bool put_u16(uint16_t v) noexcept;
    bool put_u32(uint32_t v) noexcept;
    bool put(const uint8_t* data, size_t len) noexcept;
    bool put_str(const char* s) noexcept; ///< Bytes only, no NUL, length must be <= 255.

    size_t size() const noexcept { return len_; }
    bool   ok() const noexcept { return ok_; }

private:
    uint8_t* buf_;
    size_t   cap_;
    size_t   len_ = 0;
    bool     ok_  = true;
};

/** @brief Bounds-checked payload reader. */
class Reader {
public:
    Reader(const uint8_t* buf, size_t len) noexcept : buf_(buf), len_(len) {}

    bool u8(uint8_t& v) noexcept;
    bool u16(uint16_t& v) noexcept;
    bool u32(uint32_t& v) noexcept;
    bool bytes(const uint8_t*& out, size_t n) noexcept;
    bool str(char* out, size_t cap) noexcept; ///< Reads u8 length then that many bytes, NUL-terminates.

    size_t remaining() const noexcept { return len_ - pos_; }
    bool   ok() const noexcept { return ok_; }

private:
    const uint8_t* buf_;
    size_t         len_;
    size_t         pos_ = 0;
    bool           ok_  = true;
};

} // namespace netlink

#endif // NETLINK_NET_LINK_CODEC_H
