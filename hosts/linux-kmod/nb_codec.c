// SPDX-License-Identifier: MIT
/**
 * @file nb_codec.c
 * @brief COBS framing, CRC-32C and the streaming decoder inside the kernel.
 *
 * A byte-for-byte port of proto/netlink/net_link_codec.cpp: same polynomial,
 * same resynchronisation rule, same order of validation. The CRC table is built
 * at module init instead of depending on CONFIG_CRC32C, which may be a module of
 * its own and whose result has to be proven identical to the firmware side.
 */

#include <linux/kernel.h>
#include <linux/string.h>

#include "netbridge.h"

#define NB_CRC_POLY 0x82F63B78u /* reflected form of the Castagnoli polynomial */

static u32 nb_crc_tab[256];

void nb_crc32c_build(void)
{
	unsigned int i, bit;

	for (i = 0; i < ARRAY_SIZE(nb_crc_tab); ++i) {
		u32 c = i;

		for (bit = 0; bit < 8u; ++bit)
			c = (c & 1u) ? (c >> 1) ^ NB_CRC_POLY : c >> 1;
		nb_crc_tab[i] = c;
	}
}

static u32 nb_crc32c_update(u32 state, const u8 *data, size_t len)
{
	while (len--)
		state = (state >> 8) ^ nb_crc_tab[(state ^ *data++) & 0xFFu];

	return state;
}

u32 nb_crc32c(const u8 *data, size_t len)
{
	return nb_crc32c_update(~0u, data, len) ^ ~0u;
}

size_t nb_cobs_encode(const u8 *src, size_t len, u8 *dst, size_t cap)
{
	size_t read = 0;
	size_t write = 1;
	size_t code = 0;

	if (!dst || cap < 2u)
		return 0;

	while (read < len) {
		const u8 b = src[read++];

		if (b == 0u) {
			if (write >= cap)
				return 0;
			dst[code] = (u8)(write - code);
			code = write++;
		} else {
			if (write >= cap)
				return 0;
			dst[write++] = b;
		}

		if (write - code == 0xFFu) {
			if (write >= cap)
				return 0;
			dst[code] = 0xFFu;
			code = write++;
		}
	}

	if (write >= cap)
		return 0;
	dst[code] = (u8)(write - code);

	return write;
}

bool nb_cobs_decode(const u8 *src, size_t len, u8 *dst, size_t cap, size_t *out_len)
{
	size_t read = 0;
	size_t write = 0;

	if (!src || !dst || len == 0u)
		return false;

	while (read < len) {
		const u8 code = src[read++];
		unsigned int i;

		if (code == 0u)
			return false;
		if (read + (size_t)(code - 1u) > len)
			return false;

		for (i = 1; i < code; ++i) {
			if (write >= cap)
				return false;
			dst[write++] = src[read++];
		}
		if (code != 0xFFu && read < len) {
			if (write >= cap)
				return false;
			dst[write++] = 0u;
		}
	}

	*out_len = write;

	return true;
}

/**
 * @brief Assemble a frame in the caller's buffer and COBS it into @p out.
 * @param scratch NB_MAX_FRAME bytes the caller owns, because a full frame does not
 *		  belong on the stack of a 32-bit kernel.
 *
 * The transmit queue is the only caller and it holds nb->lock, so one device-wide
 * buffer serves every frame without a second copy.
 */
size_t nb_encode_frame(u8 *scratch, u8 type, u8 chan, u8 flags, u16 req_id,
		       const u8 *payload, u16 len, u8 *out, size_t cap)
{
	u8 *frame = scratch;
	size_t plain = NB_HEADER_BYTES + (size_t)len + NB_CRC_BYTES;
	size_t encoded;

	if (len > NB_MAX_PAYLOAD || plain > NB_MAX_FRAME || !out || !frame)
		return 0;
	if (len != 0u && !payload)
		return 0;

	frame[0] = nb_encode_ver_type(type);
	frame[1] = chan;
	frame[2] = flags;
	nb_put_u16(&frame[3], req_id);
	nb_put_u16(&frame[5], len);
	if (len != 0u)
		memcpy(&frame[NB_HEADER_BYTES], payload, len);
	nb_put_u32(&frame[NB_HEADER_BYTES + len],
		   nb_crc32c(frame, NB_HEADER_BYTES + (size_t)len));

	encoded = nb_cobs_encode(frame, plain, out, cap);
	if (encoded == 0u || encoded + 1u > cap)
		return 0;
	out[encoded] = NB_DELIMITER;

	return encoded + 1u;
}

void nb_decoder_reset(struct nb_decoder *d)
{
	d->enc_len = 0;
	d->over = false;
}

static void nb_decoder_finish(struct nb_decoder *d)
{
	size_t decoded = 0;
	struct nb_frame f;
	u16 len;

	if (d->enc_len == 0u && !d->over)
		return;

	if (d->over) {
		++d->oversize;
		nb_decoder_reset(d);
		return;
	}

	if (!nb_cobs_decode(d->enc, d->enc_len, d->dec, sizeof(d->dec), &decoded)) {
		nb_decoder_reset(d);
		++d->crc_errors;
		return;
	}
	nb_decoder_reset(d);

	if (decoded < NB_HEADER_BYTES + NB_CRC_BYTES ||
	    nb_frame_version(d->dec[0]) != NB_VERSION) {
		++d->crc_errors;
		return;
	}

	len = nb_get_u16(&d->dec[5]);
	if (len > NB_MAX_PAYLOAD ||
	    NB_HEADER_BYTES + (size_t)len + NB_CRC_BYTES != decoded) {
		++d->crc_errors;
		return;
	}

	if (nb_get_u32(&d->dec[NB_HEADER_BYTES + len]) !=
	    nb_crc32c(d->dec, NB_HEADER_BYTES + (size_t)len)) {
		++d->crc_errors;
		return;
	}

	++d->frames;
	f.type = nb_frame_type(d->dec[0]);
	f.chan = d->dec[1];
	f.flags = d->dec[2];
	f.req_id = nb_get_u16(&d->dec[3]);
	f.len = len;
	f.payload = &d->dec[NB_HEADER_BYTES];
	if (d->cb)
		d->cb(d->cb_ctx, &f);
}

static void nb_decoder_byte(struct nb_decoder *d, u8 b)
{
	if (b == NB_DELIMITER) {
		nb_decoder_finish(d);
		return;
	}
	if (d->over)
		return;
	if (d->enc_len < sizeof(d->enc))
		d->enc[d->enc_len++] = b;
	else
		d->over = true;
}

void nb_decoder_feed(struct nb_decoder *d, const u8 *data, size_t len)
{
	size_t i;

	if (!data)
		return;
	for (i = 0; i < len; ++i)
		nb_decoder_byte(d, data[i]);
}
