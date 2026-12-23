/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Bluetooth Classic BR baseband coding: access code, header/HEC, CRC, whitening, FEC, FHS, hop selection.
 * Host-testable plain C (no IDF dependencies). Bits are 0/1 bytes in transmit order unless noted. */
#ifndef BT_BR_BT_BB_H
#define BT_BR_BT_BB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BT_CHANNEL_COUNT 79
#define BT_CHANNEL_MIN_MHZ 2402U
#define BT_CHANNEL_MAX_MHZ 2480U
#define BT_LAP_GIAC 0x9E8B33U
#define BT_LAP_LIAC 0x9E8B00U
#define BT_DCI 0x00U
#define BT_SLOT_US 625U
/* Packet types (TYPE header field). */
#define BT_TYPE_NULL 0
#define BT_TYPE_POLL 1
#define BT_TYPE_FHS 2
#define BT_TYPE_DM1 3
#define BT_TYPE_DH1 4
#define BT_TYPE_DH3 11
#define BT_TYPE_DH5 15

struct bt_header {
	uint8_t lt_addr; /* 3 bits */
	uint8_t type;    /* 4 bits */
	uint8_t flow;    /* 1 bit */
	uint8_t arqn;    /* 1 bit */
	uint8_t seqn;    /* 1 bit */
};

struct bt_fhs {
	uint32_t lap;
	uint8_t uap;
	uint16_t nap;
	uint8_t eir;
	uint8_t sr;
	uint32_t class_of_device;
	uint8_t lt_addr;
	uint32_t clk27_2;
	uint8_t page_scan_mode;
};

struct bt_whitener {
	uint8_t pos[7];
};

/* ---- access code ---- */
/* 64-bit sync word (bit i = i-th transmitted bit) for a LAP. */
uint64_t bt_sync_word(uint32_t lap);
/* 72-bit full access code: 4-bit preamble + sync + 4-bit trailer. */
void bt_access_code(uint32_t lap, uint8_t out[72]);
/* 68-bit shortened access code (ID packet): preamble + sync, no trailer. Returns 68. */
size_t bt_id_packet(uint32_t lap, uint8_t *out);

/* ---- whitening (x^7+x^4+1, seeded with CLK1..6 at positions 0..5, pos 6 = 1) ---- */
void bt_whitener_init(struct bt_whitener *w, uint8_t clk6);
uint8_t bt_whitener_next(struct bt_whitener *w);
void bt_whitener_apply(struct bt_whitener *w, uint8_t *bits, size_t n);

/* ---- HEC, CRC, FEC ---- */
void bt_hec(const uint8_t hdr10[10], uint8_t uap, uint8_t out[8]);
uint8_t bt_uap_from_hec(const uint8_t hdr10[10], const uint8_t hec[8]);
void bt_crc16(const uint8_t *bits, size_t n, uint8_t uap, uint8_t out[16]);
bool bt_crc16_check(const uint8_t *bits, size_t payload_bits, const uint8_t crc16[16], uint8_t uap);

void bt_fec13_encode(const uint8_t *in, size_t n, uint8_t *out);
void bt_fec13_decode(const uint8_t *in, size_t out_bits, uint8_t *out, int *fixed);
size_t bt_fec23_encoded_bits(size_t info_bits);
void bt_fec23_encode(const uint8_t *in, size_t nbits, uint8_t *out);
/* Decode whole 15-bit blocks; output gets (coded_bits/15)*10 bits. Returns number of uncorrectable blocks. */
int bt_fec23_decode(const uint8_t *in, size_t coded_bits, uint8_t *out, int *fixed);

/* ---- header and packets ---- */
void bt_header_bits(const struct bt_header *h, uint8_t out10[10]);
void bt_header_from_bits(const uint8_t in10[10], struct bt_header *h);

/* Encode a packet (full access code + FEC1/3 header + optional payload).
 * fhs != NULL: FHS packet (header type from hdr, payload from fhs).
 * data != NULL or fhs == NULL with type DM1/DH1: ACL data packet with 1-byte payload header.
 * Returns number of bits written to out (out must hold at least 400 bytes). */
size_t bt_encode_packet(uint32_t lap, uint8_t uap, uint8_t clk6, const struct bt_header *hdr,
			const struct bt_fhs *fhs, uint8_t llid, const uint8_t *data, size_t data_len,
			uint8_t *out);

/* Decode 54 coded header bits (bits right after access code, starting at header triple). */
void bt_decode_header(const uint8_t hdr54[54], uint8_t clk6, uint8_t uap, struct bt_header *hdr,
		      bool *hec_ok, int *fixed);
/* Derive the UAP from the HEC for a given whitening seed (used when UAP is not known yet). */
uint8_t bt_decode_header_derive_uap(const uint8_t hdr54[54], uint8_t clk6, struct bt_header *hdr,
				    int *fixed);

/* Decode ACL payload after header (bits after access code; header54 then payload).
 * type 3 (DM1) and 4 (DH1) supported. Returns true and fills data/len/llid on CRC success. */
bool bt_decode_acl(const uint8_t *after_ac, size_t avail_bits, const struct bt_header *hdr,
		   uint8_t uap, uint8_t clk6, uint8_t *llid, uint8_t *data, size_t *data_len,
		   bool *crc_ok);

/* Decode FHS packet payload with unknown whitening seed and unknown UAP (tries all 64 seeds).
 * after_ac points to header bits (starts right after 72-bit access code). */
bool bt_decode_fhs(const uint8_t *after_ac, size_t avail_bits, struct bt_header *hdr,
		   struct bt_fhs *fhs, uint8_t *uap_out, uint8_t *clk6_out);

bool bt_decode_page_fhs(const uint8_t *bits, size_t len, uint8_t seed, uint8_t uap, struct bt_fhs *fhs);

/* ---- hop selection (Core Vol 2 Part B 2.6) ---- */
uint8_t bt_perm5(uint8_t z, uint8_t p_high, uint16_t p_low);
uint8_t bt_channel_from_index(uint32_t index);
/* Basic selection kernel. addr28 is {UAP3-0, LAP23-0} (for page scan/response the
 * address of the device being paged; for inquiry scan/response GIAC|DCI<<24).
 * x is 0..31, y1 0..1. a_xor/c_xor/d_xor/f are the connection-state clock XOR/offset terms. */
uint8_t bt_hop_kernel(uint32_t addr28, uint8_t x, uint8_t y1, uint8_t a_xor,
		      uint8_t c_xor, uint16_t d_xor, uint32_t f);
/* Connection state: clk is the Central's 28-bit half-slot clock (CLK ticks 312.5 us). */
uint8_t bt_hop_connection(uint32_t addr28, uint32_t clk);
/* Page scan / inquiry scan: channel for native clock clkn (X = CLKN16-12, Y1 = 0). */
uint8_t bt_hop_page_scan(uint32_t addr28, uint32_t clkn);
uint8_t bt_hop_inquiry_scan(uint32_t clkn);
/* Peripheral page response: X = (CLKN*16-12 + n) mod 32, Y1 = CLKN1 of clkn_now.
 * clkn_frozen is the value of CLKN when the page access code was recognized; n is
 * incremented each time CLKN1 goes to zero (Central TX slot) starting from 0. */
uint8_t bt_hop_page_response(uint32_t addr28, uint32_t clkn_frozen, uint32_t clkn_now, uint32_t n);
/* Inquiry response: X = (CLKN16-12 + n) mod 32, Y1 = 1, address GIAC/DCI. */
uint8_t bt_hop_inquiry_response(uint32_t clkn, uint32_t n);

/* Unprotected payloads in bytes, first received bit lowest: whitening and CRC from tables.
 * raw holds the payload header, data and CRC as on the air. Call bt_dh_init() once before. */
#define BT_DH_RAW_MAX (2 + 339 + 2)
void bt_dh_init(void);
size_t bt_dh_max(uint8_t type);                 /* payload bytes of a packet type, 0 for others */
/* Bytes on the air for the packet whose first two are raw, 0 if its length is impossible. */
size_t bt_dh_bytes(uint8_t type, uint8_t clk6, const uint8_t raw[2]);
size_t bt_dh_encode(uint8_t type, uint8_t uap, uint8_t clk6, uint8_t llid, const uint8_t *data, size_t len,
		    uint8_t *raw);
/* Decodes in place. *data points into raw. */
bool bt_dh_decode(uint8_t type, uint8_t uap, uint8_t clk6, uint8_t *raw, uint8_t *llid, uint8_t **data, size_t *len);
void bt_dh_whiten(uint8_t *raw, size_t from, size_t n, uint8_t clk6);
/* The same for DM1, whose 2/3 FEC turns 10 bits into 15. data needs room for 20 bytes. */
size_t bt_dm1_bytes(uint8_t clk6, const uint8_t raw[2]);
bool bt_dm1_decode(uint8_t uap, uint8_t clk6, const uint8_t *raw, uint8_t *llid, uint8_t *data, size_t *len);

#endif
