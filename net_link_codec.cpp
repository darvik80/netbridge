#include "net_link_codec.h"

#include <string.h>

namespace netlink {

uint32_t crc32c_update(uint32_t state, const uint8_t* data, size_t len) noexcept
{
    for (size_t i = 0; i < len; ++i) {
        state ^= data[i];
        for (unsigned bit = 0; bit < 8u; ++bit) {
            const uint32_t mask = 0u - (state & 1u);
            state = (state >> 1) ^ (0x82F63B78u & mask);
        }
    }
    return state;
}

size_t cobs_encode(const uint8_t* src, size_t len, uint8_t* dst, size_t cap) noexcept
{
    if (!dst || cap < 2u) return 0;

    size_t read  = 0;
    size_t write = 1;
    size_t code  = 0;

    while (read < len) {
        const uint8_t b = src[read++];
        if (b == 0u) {
            if (write >= cap) return 0;
            dst[code] = static_cast<uint8_t>(write - code);
            code      = write++;
        } else {
            if (write >= cap) return 0;
            dst[write++] = b;
        }

        if (write - code == 0xFFu) {
            if (write >= cap) return 0;
            dst[code] = 0xFFu;
            code      = write++;
        }
    }

    if (write >= cap) return 0;
    dst[code] = static_cast<uint8_t>(write - code);
    return write;
}

bool cobs_decode(const uint8_t* src, size_t len, uint8_t* dst, size_t cap,
                 size_t& out_len) noexcept
{
    if (!src || !dst || len == 0u) return false;

    size_t read  = 0;
    size_t write = 0;

    while (read < len) {
        const uint8_t code = src[read++];
        if (code == 0u) return false;
        if (read + static_cast<size_t>(code - 1u) > len) return false;

        for (uint8_t i = 1; i < code; ++i) {
            if (write >= cap) return false;
            dst[write++] = src[read++];
        }
        if (code != 0xFFu && read < len) {
            if (write >= cap) return false;
            dst[write++] = 0u;
        }
    }

    out_len = write;
    return true;
}

size_t encode_frame(FrameType type, uint8_t chan, uint8_t flags, uint16_t req_id,
                    const uint8_t* payload, uint16_t len,
                    uint8_t* out, size_t cap) noexcept
{
    if (len > kMaxPayload) return 0;
    const size_t plain = kHeaderBytes + static_cast<size_t>(len) + kCrcBytes;
    if (plain > kMaxFrame || !out) return 0;

    uint8_t frame[kMaxFrame];

    frame[0] = encode_ver_type(type);
    frame[1] = chan;
    frame[2] = flags;
    put_u16(&frame[3], req_id);
    put_u16(&frame[5], len);
    if (len != 0u) {
        if (!payload) return 0;
        memcpy(&frame[kHeaderBytes], payload, len);
    }
    put_u32(&frame[kHeaderBytes + len],
            crc32c(frame, kHeaderBytes + static_cast<size_t>(len)));

    const size_t encoded = cobs_encode(frame, plain, out, cap);
    if (encoded == 0u || encoded + 1u > cap) return 0;
    out[encoded] = kDelimiter;
    return encoded + 1u;
}

void Decoder::reset() noexcept
{
    enc_len_ = 0;
    over_    = false;
}

void Decoder::feed(const uint8_t* data, size_t len) noexcept
{
    if (!data) return;
    for (size_t i = 0; i < len; ++i) {
        byte(data[i]);
    }
}

void Decoder::byte(uint8_t b) noexcept
{
    if (b == kDelimiter) {
        finish();
        return;
    }
    if (over_) return;
    if (enc_len_ < sizeof(enc_)) {
        enc_[enc_len_++] = b;
    } else {
        over_ = true;
    }
}

void Decoder::finish() noexcept
{
    if (enc_len_ == 0u && !over_) return;

    if (over_) {
        ++oversize_;
        reset();
        return;
    }

    size_t decoded = 0;
    const bool cobs_ok = cobs_decode(enc_, enc_len_, dec_, sizeof(dec_), decoded);
    reset();

    if (!cobs_ok || decoded < kHeaderBytes + kCrcBytes) {
        ++crc_errors_;
        return;
    }

    if (frame_version(dec_[0]) != kVersion) {
        ++crc_errors_;
        return;
    }

    const uint16_t len = get_u16(&dec_[5]);
    const size_t plain = kHeaderBytes + static_cast<size_t>(len) + kCrcBytes;
    if (len > kMaxPayload || plain != decoded) {
        ++crc_errors_;
        return;
    }

    const uint32_t expected = get_u32(&dec_[kHeaderBytes + len]);
    if (crc32c(dec_, kHeaderBytes + static_cast<size_t>(len)) != expected) {
        ++crc_errors_;
        return;
    }

    ++frames_;

    FrameView view{};
    view.type    = frame_type(dec_[0]);
    view.chan    = dec_[1];
    view.flags   = dec_[2];
    view.req_id  = get_u16(&dec_[3]);
    view.len     = len;
    view.payload = &dec_[kHeaderBytes];

    if (handler_) handler_(view, ctx_);
}

bool Writer::put_u8(uint8_t v) noexcept
{
    if (!ok_ || len_ + 1u > cap_) {
        ok_ = false;
        return false;
    }
    buf_[len_++] = v;
    return true;
}

bool Writer::put_u16(uint16_t v) noexcept
{
    if (!ok_ || len_ + 2u > cap_) {
        ok_ = false;
        return false;
    }
    netlink::put_u16(&buf_[len_], v);
    len_ += 2u;
    return true;
}

bool Writer::put_u32(uint32_t v) noexcept
{
    if (!ok_ || len_ + 4u > cap_) {
        ok_ = false;
        return false;
    }
    netlink::put_u32(&buf_[len_], v);
    len_ += 4u;
    return true;
}

bool Writer::put(const uint8_t* data, size_t len) noexcept
{
    if (!ok_ || (len != 0u && !data) || len_ + len > cap_) {
        ok_ = false;
        return false;
    }
    if (len != 0u) memcpy(&buf_[len_], data, len);
    len_ += len;
    return true;
}

bool Writer::put_str(const char* s) noexcept
{
    if (!s) return put_u8(0u);
    const size_t n = strlen(s);
    if (n > 255u) {
        ok_ = false;
        return false;
    }
    return put_u8(static_cast<uint8_t>(n)) && put(reinterpret_cast<const uint8_t*>(s), n);
}

bool Reader::u8(uint8_t& v) noexcept
{
    if (!ok_ || remaining() < 1u) {
        ok_ = false;
        return false;
    }
    v = buf_[pos_++];
    return true;
}

bool Reader::u16(uint16_t& v) noexcept
{
    if (!ok_ || remaining() < 2u) {
        ok_ = false;
        return false;
    }
    v = get_u16(&buf_[pos_]);
    pos_ += 2u;
    return true;
}

bool Reader::u32(uint32_t& v) noexcept
{
    if (!ok_ || remaining() < 4u) {
        ok_ = false;
        return false;
    }
    v = get_u32(&buf_[pos_]);
    pos_ += 4u;
    return true;
}

bool Reader::bytes(const uint8_t*& out, size_t n) noexcept
{
    if (!ok_ || remaining() < n) {
        ok_ = false;
        return false;
    }
    out = &buf_[pos_];
    pos_ += n;
    return true;
}

bool Reader::str(char* out, size_t cap) noexcept
{
    uint8_t n = 0;
    if (!u8(n) || cap == 0u || static_cast<size_t>(n) + 1u > cap) {
        ok_ = false;
        return false;
    }
    if (remaining() < n) {
        ok_ = false;
        return false;
    }
    memcpy(out, &buf_[pos_], n);
    out[n] = '\0';
    pos_ += n;
    return true;
}

} // namespace netlink
