/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Bluetooth Classic BR baseband coding (Core Vol 2 Part B). Plain C, no IDF deps. */
#include "bt_br/bt_bb.h"

#include <string.h>

/* Generator of the (64,30) expurgated BCH code, octal 260534236651. */
#define BT_BCH_GEN UINT64_C(0260534236651)
/* 64-bit PN sequence; bit i is p_i. */
#define BT_PN UINT64_C(0x83848D96BBCC54FC)

/* ---- access code ---- */

static uint64_t bch_mod(uint64_t a)
{
	for (int i = 63; i >= 34; i--) {
		if (a & (UINT64_C(1) << i))
			a ^= BT_BCH_GEN << (i - 34);
	}
	return a;
}

uint64_t bt_sync_word(uint32_t lap)
{
	lap &= 0xFFFFFFu;
	uint64_t ext = (lap & 0x800000u) ? UINT64_C(0b010011) : UINT64_C(0b101100);
	uint64_t info = (uint64_t)lap | (ext << 24);
	uint64_t scrambled = info ^ (BT_PN >> 34);
	uint64_t parity = bch_mod(scrambled << 34);
	return ((scrambled << 34) | parity) ^ BT_PN;
}

void bt_access_code(uint32_t lap, uint8_t out[72])
{
	uint64_t sw = bt_sync_word(lap);
	uint8_t first = (uint8_t)(sw & 1);
	uint8_t last = (uint8_t)((sw >> 63) & 1);
	out[0] = first;
	out[1] = first ^ 1;
	out[2] = first;
	out[3] = first ^ 1;
	for (int i = 0; i < 64; i++)
		out[4 + i] = (uint8_t)((sw >> i) & 1);
	out[68] = last ^ 1;
	out[69] = last;
	out[70] = last ^ 1;
	out[71] = last;
}

size_t bt_id_packet(uint32_t lap, uint8_t *out)
{
	uint8_t ac[72];
	bt_access_code(lap, ac);
	memcpy(out, ac, 68);
	return 68;
}

/* ---- whitening ---- */

void bt_whitener_init(struct bt_whitener *w, uint8_t clk6)
{
	for (int i = 0; i < 6; i++)
		w->pos[i] = (clk6 >> i) & 1;
	w->pos[6] = 1;
}

uint8_t bt_whitener_next(struct bt_whitener *w)
{
	uint8_t out = w->pos[6];
	w->pos[6] = w->pos[5];
	w->pos[5] = w->pos[4];
	w->pos[4] = w->pos[3] ^ out;
	w->pos[3] = w->pos[2];
	w->pos[2] = w->pos[1];
	w->pos[1] = w->pos[0];
	w->pos[0] = out;
	return out;
}

void bt_whitener_apply(struct bt_whitener *w, uint8_t *bits, size_t n)
{
	unsigned reg = 0;
	for (unsigned i = 0; i < 7; i++) reg |= (unsigned)w->pos[i] << i;
	for (size_t i = 0; i < n; i++) {
		unsigned out = (reg >> 6) & 1;
		bits[i] ^= out;
		reg = (reg << 1) ^ (out * 0x11u);
	}
	for (unsigned i = 0; i < 7; i++) w->pos[i] = (reg >> i) & 1;
}

/* ---- HEC ---- */

void bt_hec(const uint8_t hdr10[10], uint8_t uap, uint8_t out[8])
{
	uint8_t reg = uap;
	for (int i = 0; i < 10; i++) {
		uint8_t fb = (uint8_t)(((reg >> 7) ^ (hdr10[i] & 1)) & 1);
		reg = (uint8_t)(reg << 1);
		if (fb)
			reg ^= 0xA7;
	}
	for (int i = 0; i < 8; i++)
		out[i] = (reg >> (7 - i)) & 1;
}

uint8_t bt_uap_from_hec(const uint8_t hdr10[10], const uint8_t hec[8])
{
	uint8_t reg = 0;
	for (int i = 0; i < 8; i++)
		reg |= (uint8_t)((hec[i] & 1) << (7 - i));
	for (int i = 9; i >= 0; i--) {
		uint8_t fb = reg & 1;
		if (fb)
			reg ^= 0xA7;
		reg = (uint8_t)((reg >> 1) | ((fb ^ (hdr10[i] & 1)) << 7));
	}
	return reg;
}

/* ---- CRC ---- */

void bt_crc16(const uint8_t *bits, size_t n, uint8_t uap, uint8_t out[16])
{
	uint16_t reg = uap;
	for (size_t i = 0; i < n; i++) {
		uint16_t fb = (uint16_t)((((reg >> 15) & 1) ^ (bits[i] & 1)) & 1);
		reg = (uint16_t)(reg << 1);
		if (fb)
			reg ^= 0x1021;
	}
	for (int i = 0; i < 16; i++)
		out[i] = (uint8_t)((reg >> (15 - i)) & 1);
}

bool bt_crc16_check(const uint8_t *bits, size_t payload_bits, const uint8_t crc16[16], uint8_t uap)
{
	uint8_t calc[16];
	bt_crc16(bits, payload_bits, uap, calc);
	for (int i = 0; i < 16; i++) {
		if (calc[i] != (crc16[i] & 1))
			return false;
	}
	return true;
}

/* ---- FEC ---- */

void bt_fec13_encode(const uint8_t *in, size_t n, uint8_t *out)
{
	for (size_t i = 0; i < n; i++) {
		uint8_t b = in[i] & 1;
		out[3 * i] = b;
		out[3 * i + 1] = b;
		out[3 * i + 2] = b;
	}
}

void bt_fec13_decode(const uint8_t *in, size_t out_bits, uint8_t *out, int *fixed)
{
	int f = 0;
	for (size_t i = 0; i < out_bits; i++) {
		uint8_t s = (in[3 * i] & 1) + (in[3 * i + 1] & 1) + (in[3 * i + 2] & 1);
		if (s == 1 || s == 2)
			f++;
		out[i] = s >= 2 ? 1 : 0;
	}
	if (fixed)
		*fixed = f;
}

static void fec23_parity(const uint8_t info10[10], uint8_t out[5])
{
	uint8_t reg = 0;
	for (int i = 0; i < 10; i++) {
		uint8_t fb = (uint8_t)((((reg >> 4) & 1) ^ (info10[i] & 1)) & 1);
		reg = (uint8_t)((reg << 1) & 0x1F);
		if (fb)
			reg ^= 0x15;
	}
	for (int i = 0; i < 5; i++)
		out[i] = (reg >> (4 - i)) & 1;
}

size_t bt_fec23_encoded_bits(size_t info_bits)
{
	return ((info_bits + 9) / 10) * 15;
}

void bt_fec23_encode(const uint8_t *in, size_t nbits, uint8_t *out)
{
	size_t pos = 0;
	for (size_t off = 0; off < nbits; off += 10) {
		uint8_t block[10] = { 0 };
		size_t n = nbits - off < 10 ? nbits - off : 10;
		for (size_t j = 0; j < n; j++)
			block[j] = in[off + j] & 1;
		memcpy(out + pos, block, 10);
		fec23_parity(block, out + pos + 10);
		pos += 15;
	}
}

/* Syndrome of each single bit, the inverse of the table below. */
static const uint8_t column[15] = { 26, 13, 28, 14, 7, 25, 22, 11, 31, 21, 16, 8, 4, 2, 1 };
/* Syndrome -> one-based error position, from the 15 unit vectors. */
static const uint8_t correction[32] = {
	0, 15, 14, 0, 13, 0, 0, 5, 12, 0, 0, 8, 0, 2, 4, 0,
	11, 0, 0, 0, 0, 10, 7, 0, 0, 6, 1, 0, 3, 0, 0, 9
};

int bt_fec23_decode(const uint8_t *in, size_t coded_bits, uint8_t *out, int *fixed)
{
	int f = 0, bad = 0;
	size_t blocks = coded_bits / 15;
	for (size_t blk = 0; blk < blocks; blk++) {
		uint8_t b[15];
		memcpy(b, in + blk * 15, 15);
		unsigned syndrome = 0;
		for (int i = 0; i < 15; i++)
			syndrome ^= -(b[i] & 1u) & column[i];
		if (syndrome) {
			unsigned pos = correction[syndrome];
			if (pos) { b[pos-1] ^= 1; f++; }
			else bad++;
		}
		memcpy(out + blk * 10, b, 10);
	}
	if (fixed)
		*fixed = f;
	return bad;
}

/* ---- header ---- */

void bt_header_bits(const struct bt_header *h, uint8_t out10[10])
{
	uint16_t v = (uint16_t)((h->lt_addr & 7) |
				((h->type & 15) << 3) |
				((h->flow & 1) << 7) |
				((h->arqn & 1) << 8) |
				((h->seqn & 1) << 9));
	for (int i = 0; i < 10; i++)
		out10[i] = (v >> i) & 1;
}

void bt_header_from_bits(const uint8_t in10[10], struct bt_header *h)
{
	uint16_t v = 0;
	for (int i = 0; i < 10; i++)
		v |= (uint16_t)((in10[i] & 1) << i);
	h->lt_addr = v & 7;
	h->type = (v >> 3) & 15;
	h->flow = (v >> 7) & 1;
	h->arqn = (v >> 8) & 1;
	h->seqn = (v >> 9) & 1;
}

static void fhs_bits(const struct bt_fhs *f, uint8_t out[144])
{
	uint64_t sw = bt_sync_word(f->lap);
	for (int i = 0; i < 34; i++)
		out[i] = (uint8_t)((sw >> i) & 1);
	uint64_t v;
	int p = 34;
	v = f->lap;
	for (int i = 0; i < 24; i++, p++)
		out[p] = (uint8_t)((v >> i) & 1);
	out[p++] = f->eir & 1;
	out[p++] = 0;
	v = f->sr;
	for (int i = 0; i < 2; i++, p++)
		out[p] = (uint8_t)((v >> i) & 1);
	out[p++] = 0;
	out[p++] = 0;
	v = f->uap;
	for (int i = 0; i < 8; i++, p++)
		out[p] = (uint8_t)((v >> i) & 1);
	v = f->nap;
	for (int i = 0; i < 16; i++, p++)
		out[p] = (uint8_t)((v >> i) & 1);
	v = f->class_of_device;
	for (int i = 0; i < 24; i++, p++)
		out[p] = (uint8_t)((v >> i) & 1);
	v = f->lt_addr;
	for (int i = 0; i < 3; i++, p++)
		out[p] = (uint8_t)((v >> i) & 1);
	v = f->clk27_2;
	for (int i = 0; i < 26; i++, p++)
		out[p] = (uint8_t)((v >> i) & 1);
	v = f->page_scan_mode;
	for (int i = 0; i < 3; i++, p++)
		out[p] = (uint8_t)((v >> i) & 1);
}

static void fhs_from_bits(const uint8_t b[144], struct bt_fhs *f)
{
	uint64_t v;
	int p = 34;
	v = 0;
	for (int i = 0; i < 24; i++, p++)
		v |= (uint64_t)(b[p] & 1) << i;
	f->lap = (uint32_t)v;
	p = 58;
	f->eir = b[p++] & 1;
	p++; /* reserved */
	f->sr = 0;
	for (int i = 0; i < 2; i++, p++)
		f->sr |= (uint8_t)((b[p] & 1) << i);
	p += 2;
	f->uap = 0;
	for (int i = 0; i < 8; i++, p++)
		f->uap |= (uint8_t)((b[p] & 1) << i);
	f->nap = 0;
	for (int i = 0; i < 16; i++, p++)
		f->nap |= (uint16_t)((b[p] & 1) << i);
	f->class_of_device = 0;
	for (int i = 0; i < 24; i++, p++)
		f->class_of_device |= (uint32_t)(b[p] & 1) << i;
	f->lt_addr = 0;
	for (int i = 0; i < 3; i++, p++)
		f->lt_addr |= (uint8_t)((b[p] & 1) << i);
	f->clk27_2 = 0;
	for (int i = 0; i < 26; i++, p++)
		f->clk27_2 |= (uint32_t)(b[p] & 1) << i;
	f->page_scan_mode = 0;
	for (int i = 0; i < 3; i++, p++)
		f->page_scan_mode |= (uint8_t)((b[p] & 1) << i);
}

size_t bt_encode_packet(uint32_t lap, uint8_t uap, uint8_t clk6, const struct bt_header *hdr,
			const struct bt_fhs *fhs, uint8_t llid, const uint8_t *data, size_t data_len,
			uint8_t *out)
{
	size_t pos = 0;
	bt_access_code(lap, out);
	pos = 72;

	struct bt_whitener w;
	bt_whitener_init(&w, clk6);

	uint8_t hb[10], hec[8], h18[18], h54[54];
	bt_header_bits(hdr, hb);
	bt_hec(hb, uap, hec);
	memcpy(h18, hb, 10);
	memcpy(h18 + 10, hec, 8);
	bt_whitener_apply(&w, h18, 18);
	bt_fec13_encode(h18, 18, h54);
	memcpy(out + pos, h54, 54);
	pos += 54;

	if (hdr->type == BT_TYPE_FHS && fhs != NULL) {
		uint8_t info[160], crc[16], coded[240];
		fhs_bits(fhs, info);
		bt_crc16(info, 144, uap, crc);
		memcpy(info + 144, crc, 16);
		bt_whitener_apply(&w, info, 160);
		bt_fec23_encode(info, 160, coded);
		memcpy(out + pos, coded, 240);
		pos += 240;
	} else if ((hdr->type == BT_TYPE_DM1 || hdr->type == BT_TYPE_DH1) && data != NULL) {
		uint8_t info[256], crc[16], coded[384];
		size_t max_len = hdr->type == BT_TYPE_DM1 ? 17 : 27;
		if (data_len > max_len)
			data_len = max_len;
		size_t ip = 0;
		info[ip++] = llid & 1;
		info[ip++] = (llid >> 1) & 1;
		info[ip++] = 1; /* payload header FLOW */
		for (int i = 0; i < 5; i++)
			info[ip++] = (uint8_t)((data_len >> i) & 1);
		for (size_t i = 0; i < data_len; i++)
			for (int b = 0; b < 8; b++)
				info[ip++] = (data[i] >> b) & 1;
		bt_crc16(info, ip, uap, crc);
		memcpy(info + ip, crc, 16);
		ip += 16;
		bt_whitener_apply(&w, info, ip);
		if (hdr->type == BT_TYPE_DM1) {
			size_t n = bt_fec23_encoded_bits(ip);
			bt_fec23_encode(info, ip, coded);
			memcpy(out + pos, coded, n);
			pos += n;
		} else {
			memcpy(out + pos, info, ip);
			pos += ip;
		}
	}
	return pos;
}

void bt_decode_header(const uint8_t hdr54[54], uint8_t clk6, uint8_t uap, struct bt_header *hdr,
		      bool *hec_ok, int *fixed)
{
	uint8_t h18[18], plain[18], hec[8];
	bt_fec13_decode(hdr54, 18, h18, fixed);
	memcpy(plain, h18, 18);
	struct bt_whitener w;
	bt_whitener_init(&w, clk6);
	bt_whitener_apply(&w, plain, 18);
	bt_header_from_bits(plain, hdr);
	bt_hec(plain, uap, hec);
	bool ok = true;
	for (int i = 0; i < 8; i++) {
		if (hec[i] != (plain[10 + i] & 1)) {
			ok = false;
			break;
		}
	}
	if (hec_ok)
		*hec_ok = ok;
}

uint8_t bt_decode_header_derive_uap(const uint8_t hdr54[54], uint8_t clk6, struct bt_header *hdr,
				    int *fixed)
{
	uint8_t h18[18], plain[18];
	bt_fec13_decode(hdr54, 18, h18, fixed);
	memcpy(plain, h18, 18);
	struct bt_whitener w;
	bt_whitener_init(&w, clk6);
	bt_whitener_apply(&w, plain, 18);
	bt_header_from_bits(plain, hdr);
	return bt_uap_from_hec(plain, plain + 10);
}

bool bt_decode_acl(const uint8_t *after_ac, size_t avail_bits, const struct bt_header *hdr,
		   uint8_t uap, uint8_t clk6, uint8_t *llid, uint8_t *data, size_t *data_len,
		   bool *crc_ok)
{
	if (crc_ok)
		*crc_ok = false;
	if (avail_bits < 54)
		return false;
	struct bt_whitener w;
	bt_whitener_init(&w, clk6);
	uint8_t skip[18] = {0};
	bt_whitener_apply(&w, skip, 18); /* advance whitener past the header */
	const uint8_t *raw = after_ac + 54;
	size_t raw_bits = avail_bits - 54;

	size_t max_len;
	bool fec;
	if (hdr->type == BT_TYPE_DM1) {
		max_len = 17;
		fec = true;
	} else if (hdr->type == BT_TYPE_DH1) {
		max_len = 27;
		fec = false;
	} else {
		return false;
	}
	size_t max_info = 8 + max_len * 8 + 16;
	uint8_t info[8 + 27 * 8 + 16 + 16];
	size_t info_bits;
	if (fec) {
		size_t blocks = raw_bits / 15;
		if (blocks > (max_info + 9) / 10)
			blocks = (max_info + 9) / 10;
		if (blocks == 0)
			return false;
		bt_fec23_decode(raw, blocks * 15, info, NULL);
		info_bits = blocks * 10;
	} else {
		info_bits = raw_bits < max_info ? raw_bits : max_info;
		memcpy(info, raw, info_bits);
	}
	if (info_bits < 8 + 16)
		return false;
	bt_whitener_apply(&w, info, info_bits);
	uint8_t l = (uint8_t)((info[0] & 1) | ((info[1] & 1) << 1));
	size_t len = 0;
	for (int i = 0; i < 5; i++)
		len |= (size_t)(info[3 + i] & 1) << i;
	if (len > max_len)
		return false;
	size_t body_end = 8 + len * 8;
	if (info_bits < body_end + 16)
		return false;
	bool ok = bt_crc16_check(info, body_end, info + body_end, uap);
	if (crc_ok)
		*crc_ok = ok;
	if (!ok)
		return false;
	if (llid)
		*llid = l;
	if (data) {
		for (size_t i = 0; i < len; i++) {
			uint8_t v = 0;
			for (int b = 0; b < 8; b++)
				v |= (uint8_t)((info[8 + i * 8 + b] & 1) << b);
			data[i] = v;
		}
	}
	if (data_len)
		*data_len = len;
	return true;
}

/* DH1, DH3 and DH5 payloads in bytes instead of bits. The whitening sequence repeats after 127 bits:
 * white_byte[p] holds eight of them from position p. The CRC register is mirrored, as its top bit
 * is sent first. */
static uint8_t white_byte[127], white_start[64];
static uint16_t crc_table[256];

void bt_dh_init(void)
{
	uint8_t seq[127 + 8] = {0};
	struct bt_whitener w;
	bt_whitener_init(&w, 0);
	bt_whitener_apply(&w, seq, sizeof(seq));
	for (unsigned p = 0; p < 127; p++) {
		white_byte[p] = 0;
		for (unsigned i = 0; i < 8; i++) white_byte[p] |= seq[p + i] << i;
	}
	for (unsigned clk = 0; clk < 64; clk++) {
		uint8_t bits[18 + 8] = {0}, first = 0;
		bt_whitener_init(&w, clk);
		bt_whitener_apply(&w, bits, sizeof(bits));
		for (unsigned i = 0; i < 8; i++) first |= bits[18 + i] << i;
		/* Eight bits determine the seven bit register, so the match is unique. */
		for (unsigned p = 0; p < 127; p++) if (white_byte[p] == first) white_start[clk] = p;
	}
	for (unsigned i = 0; i < 256; i++) {
		unsigned r = i;
		for (int k = 0; k < 8; k++) r = r >> 1 ^ ((r & 1) ? 0x8408 : 0);
		crc_table[i] = r;
	}
}

static unsigned crc_start(uint8_t uap)
{
	unsigned r = 0;
	for (int k = 0; k < 8; k++) r |= (uap >> k & 1) << (15 - k);
	return r;
}

void bt_dh_whiten(uint8_t *raw, size_t from, size_t n, uint8_t clk6)
{
	unsigned p = (white_start[clk6 & 63] + 8*from) % 127;
	for (size_t i = 0; i < n; i++) {
		raw[i] ^= white_byte[p];
		p += 8;
		if (p >= 127) p -= 127;
	}
}

size_t bt_dh_max(uint8_t type)
{
	return type == BT_TYPE_DH1 ? 27 : type == BT_TYPE_DH3 ? 183 : type == BT_TYPE_DH5 ? 339 : 0;
}

size_t bt_dh_encode(uint8_t type, uint8_t uap, uint8_t clk6, uint8_t llid, const uint8_t *data, size_t len,
		    uint8_t *raw)
{
	size_t n = 0;
	raw[n++] = llid | 4 | len << 3; /* flow on */
	if (type != BT_TYPE_DH1) raw[n++] = len >> 5;
	memcpy(raw + n, data, len);
	n += len;
	unsigned r = crc_start(uap);
	for (size_t i = 0; i < n; i++) r = r >> 8 ^ crc_table[(r ^ raw[i]) & 0xff];
	raw[n++] = r;
	raw[n++] = r >> 8;
	bt_dh_whiten(raw, 0, n, clk6);
	return n;
}

size_t bt_dh_bytes(uint8_t type, uint8_t clk6, const uint8_t raw[2])
{
	uint8_t head[2] = { raw[0], raw[1] };
	bt_dh_whiten(head, 0, 2, clk6);
	const size_t len = type == BT_TYPE_DH1 ? head[0] >> 3 : (size_t)(head[0] >> 3 | (head[1] & 31) << 5);
	return len <= bt_dh_max(type) ? len + (type == BT_TYPE_DH1 ? 3 : 4) : 0;
}

bool bt_dh_decode(uint8_t type, uint8_t uap, uint8_t clk6, uint8_t *raw, uint8_t *llid, uint8_t **data, size_t *len)
{
	const size_t n = bt_dh_bytes(type, clk6, raw), head = type == BT_TYPE_DH1 ? 1 : 2;
	if (!n) return false;
	bt_dh_whiten(raw, 0, n, clk6);
	unsigned r = crc_start(uap);
	for (size_t i = 0; i < n - 2; i++) r = r >> 8 ^ crc_table[(r ^ raw[i]) & 0xff];
	if ((raw[n - 2] | raw[n - 1] << 8) != (int)r) return false;
	*llid = raw[0] & 3;
	*len = n - head - 2;
	*data = raw + head;
	return true;
}

static bool decode_fhs_range(unsigned first, unsigned end, const uint8_t *after_ac, size_t avail_bits, struct bt_header *hdr,
		   struct bt_fhs *fhs, uint8_t *uap_out, uint8_t *clk6_out)
{
	if (avail_bits < 54 + 240)
		return false;
	uint8_t h18[18];
	int fixed;
	bt_fec13_decode(after_ac, 18, h18, &fixed);
	for (uint8_t clk6 = first; clk6 < end; clk6++) {
		uint8_t plain[18], hec[8];
		memcpy(plain, h18, 18);
		struct bt_whitener w;
		bt_whitener_init(&w, clk6);
		bt_whitener_apply(&w, plain, 18);
		struct bt_header h;
		bt_header_from_bits(plain, &h);
		if (h.type != BT_TYPE_FHS)
			continue;
		uint8_t uap = bt_uap_from_hec(plain, plain + 10);
		bt_hec(plain, uap, hec);
		bool hok = true;
		for (int i = 0; i < 8; i++) {
			if (hec[i] != (plain[10 + i] & 1)) {
				hok = false;
				break;
			}
		}
		if (!hok)
			continue;
		uint8_t info[160];
		bt_fec23_decode(after_ac + 54, 240, info, NULL);
		bt_whitener_apply(&w, info, 160);
		uint8_t crc[16];
		bt_crc16(info, 144, uap, crc);
		bool cok = true;
		for (int i = 0; i < 16; i++) {
			if (crc[i] != (info[144 + i] & 1)) {
				cok = false;
				break;
			}
		}
		if (!cok)
			continue;
		struct bt_fhs f;
		fhs_from_bits(info, &f);
		uint64_t sw = bt_sync_word(f.lap);
		bool parity_ok = true;
		for (int i = 0; i < 34; i++) {
			if ((info[i] & 1) != ((sw >> i) & 1)) {
				parity_ok = false;
				break;
			}
		}
		if (!parity_ok)
			continue;
		if (hdr)
			*hdr = h;
		if (fhs)
			*fhs = f;
		if (uap_out)
			*uap_out = uap;
		if (clk6_out)
			*clk6_out = clk6;
		return true;
	}
	return false;
}

bool bt_decode_fhs(const uint8_t *after_ac, size_t avail_bits, struct bt_header *hdr,
		   struct bt_fhs *fhs, uint8_t *uap_out, uint8_t *clk6_out)
{
	return decode_fhs_range(0, 64, after_ac, avail_bits, hdr, fhs, uap_out, clk6_out);
}

bool bt_decode_page_fhs(const uint8_t *bits, size_t len, uint8_t seed, uint8_t uap, struct bt_fhs *fhs)
{
	uint8_t got;
	return fhs && seed < 64 && decode_fhs_range(seed, seed + 1, bits, len, NULL, fhs, &got, NULL)
	       && got == uap && fhs->lt_addr != 0;
}

/* ---- hop selection ---- */

uint8_t bt_perm5(uint8_t z, uint8_t p_high, uint16_t p_low)
{
	static const uint8_t index1[14] = { 0, 2, 1, 3, 0, 1, 0, 3, 1, 0, 2, 1, 0, 1 };
	static const uint8_t index2[14] = { 1, 3, 2, 4, 4, 3, 2, 4, 4, 3, 4, 3, 3, 2 };
	uint16_t p = (uint16_t)(p_low | ((uint16_t)p_high << 9)); /* p[0..8]=D, p[9..13]=C^Y1 */
	uint8_t zb[5];
	for (int i = 0; i < 5; i++)
		zb[i] = (z >> i) & 1;
	for (int i = 13; i >= 0; i--) {
		if ((p >> i) & 1) {
			uint8_t t = zb[index1[i]];
			zb[index1[i]] = zb[index2[i]];
			zb[index2[i]] = t;
		}
	}
	uint8_t out = 0;
	for (int i = 0; i < 5; i++)
		out |= (uint8_t)(zb[i] << i);
	return out;
}

uint8_t bt_channel_from_index(uint32_t index)
{
	return (uint8_t)((index * 2) % BT_CHANNEL_COUNT);
}

uint8_t bt_hop_kernel(uint32_t addr28, uint8_t x, uint8_t y1, uint8_t a_xor,
		      uint8_t c_xor, uint16_t d_xor, uint32_t f)
{
	uint8_t a = (uint8_t)(((addr28 >> 23) & 0x1F) ^ (a_xor & 0x1F));
	uint8_t b = (uint8_t)((addr28 >> 19) & 0x0F);
	uint8_t c = (uint8_t)(((((addr28 >> 4) & 0x10) | ((addr28 >> 3) & 0x08) |
				((addr28 >> 2) & 0x04) | ((addr28 >> 1) & 0x02) |
				(addr28 & 0x01))) ^ (c_xor & 0x1F));
	uint16_t d = (uint16_t)(((addr28 >> 10) & 0x1FF) ^ (d_xor & 0x1FF));
	uint8_t e = (uint8_t)(((addr28 >> 7) & 0x40) | ((addr28 >> 6) & 0x20) |
			      ((addr28 >> 5) & 0x10) | ((addr28 >> 4) & 0x08) |
			      ((addr28 >> 3) & 0x04) | ((addr28 >> 2) & 0x02) |
			      ((addr28 >> 1) & 0x01));
	uint8_t z = (uint8_t)((((x & 0x1F) + a) & 0x1F) ^ b);
	uint8_t p_high = (uint8_t)(c ^ (y1 ? 0x1F : 0));
	uint8_t perm = bt_perm5(z, p_high, d);
	uint32_t idx = ((uint32_t)perm + e + (f % BT_CHANNEL_COUNT) + (y1 ? 32u : 0u)) % BT_CHANNEL_COUNT;
	return bt_channel_from_index(idx);
}

uint8_t bt_hop_connection(uint32_t addr28, uint32_t clk)
{
	uint8_t x = (uint8_t)((clk >> 2) & 0x1F);
	uint8_t y1 = (uint8_t)((clk >> 1) & 1);
	uint8_t a_xor = (uint8_t)((clk >> 21) & 0x1F);
	uint8_t c_xor = (uint8_t)((clk >> 16) & 0x1F);
	uint16_t d_xor = (uint16_t)((clk >> 7) & 0x1FF);
	uint32_t f = ((clk >> 3) & 0x1FFFFF0u) % BT_CHANNEL_COUNT;
	return bt_hop_kernel(addr28, x, y1, a_xor, c_xor, d_xor, f);
}

uint8_t bt_hop_page_scan(uint32_t addr28, uint32_t clkn)
{
	return bt_hop_kernel(addr28, (uint8_t)((clkn >> 12) & 0x1F), 0, 0, 0, 0, 0);
}

uint8_t bt_hop_inquiry_scan(uint32_t clkn)
{
	uint32_t addr28 = ((uint32_t)BT_DCI << 24) | BT_LAP_GIAC;
	return bt_hop_kernel(addr28, (uint8_t)((clkn >> 12) & 0x1F), 0, 0, 0, 0, 0);
}

uint8_t bt_hop_page_response(uint32_t addr28, uint32_t clkn_frozen, uint32_t clkn_now, uint32_t n)
{
	uint8_t x = (uint8_t)((((clkn_frozen >> 12) & 0x1F) + n) & 0x1F);
	uint8_t y1 = (uint8_t)((clkn_now >> 1) & 1);
	return bt_hop_kernel(addr28, x, y1, 0, 0, 0, 0);
}

uint8_t bt_hop_inquiry_response(uint32_t clkn, uint32_t n)
{
	uint32_t addr28 = ((uint32_t)BT_DCI << 24) | BT_LAP_GIAC;
	uint8_t x = (uint8_t)((((clkn >> 12) & 0x1F) + n) & 0x1F);
	return bt_hop_kernel(addr28, x, 1, 0, 0, 0, 0);
}

/* Ten data bits of a 15 bit FEC block, first bit in bit 0. */
static unsigned fec23_block(const uint8_t *raw, size_t block)
{
	const size_t bit = 15*block;
	unsigned v = (raw[bit >> 3] | raw[(bit >> 3) + 1] << 8) >> (bit & 7);
	if ((bit & 7) > 1) v |= raw[(bit >> 3) + 2] << (16 - (bit & 7));
	unsigned syndrome = 0;
	for (int i = 0; i < 15; i++) syndrome ^= -(v >> i & 1u) & column[i];
	if (correction[syndrome]) v ^= 1u << (correction[syndrome] - 1);
	return v & 0x3ff;
}

size_t bt_dm1_bytes(uint8_t clk6, const uint8_t raw[2])
{
	uint8_t head = fec23_block(raw, 0);
	bt_dh_whiten(&head, 0, 1, clk6);
	const size_t len = head >> 3;
	return len > 17 ? 0 : ((8*(len + 3) + 9)/10*15 + 7)/8;
}

bool bt_dm1_decode(uint8_t uap, uint8_t clk6, const uint8_t *raw, uint8_t *llid, uint8_t *data, size_t *len)
{
	uint8_t info[20];
	size_t n = 0, need = 3;
	unsigned held = 0, bits = 0, r = crc_start(uap);
	for (size_t block = 0; n < need; block++) {
		held |= fec23_block(raw, block) << bits;
		for (bits += 10; bits >= 8 && n < need; bits -= 8, held >>= 8) {
			info[n] = held;
			bt_dh_whiten(info + n, n, 1, clk6);
			if (!n) need = (info[0] >> 3) + 3;
			if (need > sizeof(info)) return false;
			n++;
		}
	}
	for (size_t i = 0; i < n - 2; i++) r = r >> 8 ^ crc_table[(r ^ info[i]) & 0xff];
	if ((info[n - 2] | info[n - 1] << 8) != (int)r) return false;
	*llid = info[0] & 3;
	*len = n - 3;
	memcpy(data, info + 1, n - 3);
	return true;
}
