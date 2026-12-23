/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host unit tests for Bluetooth BR baseband coding (bt_bb.c). */
#include "bt_br/bt_bb.h"
#include "partg_hop_vectors.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail;

#define CHECK(cond, ...) do { \
	if (!(cond)) { \
		printf("FAIL %s:%d: ", __FILE__, __LINE__); \
		printf(__VA_ARGS__); \
		printf("\n"); \
		g_fail++; \
	} \
} while (0)

static uint64_t reverse_bits64(uint64_t x)
{
	uint64_t r = 0;
	for (int i = 0; i < 64; i++)
		if ((x >> i) & 1)
			r |= UINT64_C(1) << (63 - i);
	return r;
}

static void bits_to_hex(const uint8_t *bits, int n, char *out)
{
	/* first transmitted bit becomes MSB of first hex digit pair (like spec print) */
	static const char hexd[] = "0123456789abcdef";
	int nibbles = (n + 3) / 4;
	for (int i = 0; i < nibbles; i++) {
		int v = 0;
		for (int b = 0; b < 4; b++) {
			int idx = i * 4 + b;
			v = (v << 1) | (idx < n ? (bits[idx] & 1) : 0);
		}
		out[i] = hexd[v];
	}
	out[nibbles] = 0;
}

static void test_access_code(void)
{
	struct { uint32_t lap; const char *sync_hex; char pre; char trail; } vec[] = {
		{ 0x000000, "7e7041e34000000d", '5', '5' },
		{ 0xffffff, "e758b5227ffffff2", 'a', 'a' },
		{ 0x9e8b33, "475c58cc73345e72", '5', 'a' },
		{ 0x9e8b34, "28ed3c34cb345e72", '5', 'a' },
		{ 0x616cec, "586a491f0dcda18d", '5', '5' },
	};
	for (size_t i = 0; i < sizeof(vec) / sizeof(vec[0]); i++) {
		uint64_t sw = bt_sync_word(vec[i].lap);
		char hex[40];
		uint8_t swb[64];
		for (int b = 0; b < 64; b++)
			swb[b] = (sw >> b) & 1;
		bits_to_hex(swb, 64, hex);
		CHECK(strcmp(hex, vec[i].sync_hex) == 0, "lap %06x sync %s expected %s",
		      vec[i].lap, hex, vec[i].sync_hex);
		uint8_t ac[72];
		bt_access_code(vec[i].lap, ac);
		CHECK(ac[0] == (vec[i].pre == 'a'), "preamble lap %06x", vec[i].lap);
		CHECK(ac[1] == !ac[0] && ac[2] == ac[0] && ac[3] == !ac[0], "preamble pattern");
		CHECK(ac[68] == (vec[i].trail == 'a'), "trailer lap %06x", vec[i].lap);
		CHECK(ac[67] != ac[68] && ac[68] != ac[69] && ac[68] == ac[70] && ac[69] == ac[71],
		      "trailer pattern");
		uint8_t id[68];
		CHECK(bt_id_packet(vec[i].lap, id) == 68, "id len");
		CHECK(memcmp(id, ac, 68) == 0, "id==ac prefix");
	}
	/* reversed sync word equals published transmit-order hex */
	CHECK(reverse_bits64(bt_sync_word(0x9e8b33)) == UINT64_C(0x475c58cc73345e72), "GIAC sw");
}

static void test_whitening(void)
{
	const char *expect =
		"1110001110110001010010111110101010000101101111001110010101100110"
		"0000110110101110100011001000100000010010011010011110111000011111";
	struct bt_whitener w;
	/* all-ones register as in Part G sample data */
	memset(w.pos, 1, sizeof(w.pos));
	for (int i = 0; i < 128; i++) {
		uint8_t b = bt_whitener_next(&w);
		CHECK(b == (expect[i] - '0'), "whitening bit %d got %d exp %c", i, b, expect[i]);
	}
	/* clk6 init: positions 0..5 = clock bits, 6 = 1 */
	bt_whitener_init(&w, 0);
	CHECK(w.pos[0] == 0 && w.pos[5] == 0 && w.pos[6] == 1, "whitener init clk0");
	bt_whitener_init(&w, 0x2A);
	for (int i = 0; i < 6; i++)
		CHECK(w.pos[i] == ((0x2A >> i) & 1), "whitener init clk 2A bit %d", i);
}

static void test_hec_crc_fec(void)
{
	/* Part G HEC sample rows: UAP, header word (Data), expected HEC value printed
	 * LSB-first (first transmitted bit = LSB), expected 54-bit air header in octal. */
	struct { uint8_t uap; uint16_t data; uint8_t hec; const char *oct; } rows[] = {
		{ 0x00, 0x123, 0xe1, "770007007070000777" },
		{ 0x47, 0x123, 0x06, "770007007007700000" },
		{ 0x00, 0x124, 0x32, "007007007007007700" },
		{ 0x47, 0x124, 0xd5, "007007007070707077" },
		{ 0x47, 0x125, 0xbd, "707007007070777707" },
		{ 0x00, 0x11b, 0x9e, "770770007007777007" },
		{ 0x47, 0x11b, 0x79, "770770007070077770" },
		{ 0x47, 0x11f, 0x12, "777770007007007000" },
	};
	for (size_t r = 0; r < sizeof(rows) / sizeof(rows[0]); r++) {
		uint8_t hb[10], hec[8], h18[18], h54[54];
		for (int i = 0; i < 10; i++)
			hb[i] = (rows[r].data >> i) & 1;
		bt_hec(hb, rows[r].uap, hec);
		/* printed HEC value = first transmitted bit as LSB */
		uint8_t val = 0;
		for (int i = 0; i < 8; i++)
			val |= hec[i] << i;
		CHECK(val == rows[r].hec, "HEC row %zu uap %02x data %03x got %02x exp %02x",
		      r, rows[r].uap, rows[r].data, val, rows[r].hec);
		uint8_t uap2 = bt_uap_from_hec(hb, hec);
		CHECK(uap2 == rows[r].uap, "uap_from_hec row %zu got %02x exp %02x", r, uap2, rows[r].uap);
		memcpy(h18, hb, 10);
		memcpy(h18 + 10, hec, 8);
		bt_fec13_encode(h18, 18, h54);
		/* Convert 54 bits to octal digits (3 bits MSB-first) */
		char oct[19];
		for (int d = 0; d < 18; d++) {
			int v = 0;
			for (int b = 0; b < 3; b++)
				v = (v << 1) | (h54[d * 3 + b] & 1);
			oct[d] = (char)('0' + v);
		}
		oct[18] = 0;
		CHECK(strcmp(oct, rows[r].oct) == 0, "header54 row %zu got %s exp %s", r, oct, rows[r].oct);
	}
	/* CRC sample: data 4e 01..09, UAP 0x47 -> CRC bytes 6d d2 */
	uint8_t data[10] = { 0x4e, 1, 2, 3, 4, 5, 6, 7, 8, 9 };
	uint8_t bits[80];
	for (int i = 0; i < 10; i++)
		for (int b = 0; b < 8; b++)
			bits[i * 8 + b] = (data[i] >> b) & 1;
	uint8_t crc[16];
	bt_crc16(bits, 80, 0x47, crc);
	uint8_t cb[2];
	for (int byte = 0; byte < 2; byte++) {
		uint8_t v = 0;
		for (int b = 0; b < 8; b++)
			v |= crc[byte * 8 + b] << b;
		cb[byte] = v;
	}
	CHECK(cb[0] == 0x6d && cb[1] == 0xd2, "CRC got %02x %02x exp 6d d2", cb[0], cb[1]);
	CHECK(bt_crc16_check(bits, 80, crc, 0x47), "crc check");
	crc[3] ^= 1;
	CHECK(!bt_crc16_check(bits, 80, crc, 0x47), "crc check detects error");

	/* FEC 2/3 sample rows */
	struct { uint16_t data; const char *cw; } frows[] = {
		{ 0x001, "100000000011010" }, { 0x002, "010000000001101" },
		{ 0x004, "001000000011100" }, { 0x008, "000100000001110" },
		{ 0x010, "000010000000111" }, { 0x020, "000001000011001" },
		{ 0x040, "000000100010110" }, { 0x080, "000000010001011" },
		{ 0x100, "000000001011111" }, { 0x200, "000000000110101" },
	};
	for (size_t r = 0; r < sizeof(frows) / sizeof(frows[0]); r++) {
		uint8_t in[10], out[15];
		for (int i = 0; i < 10; i++)
			in[i] = (frows[r].data >> i) & 1;
		bt_fec23_encode(in, 10, out);
		for (int i = 0; i < 15; i++)
			CHECK(out[i] == (frows[r].cw[i] - '0'), "fec23 row %zu bit %d", r, i);
		/* with one error, decode repairs */
		for (int pos = 0; pos < 15; pos++) {
			out[pos] ^= 1;
			uint8_t dec[10];
			int fixed = -1;
			CHECK(bt_fec23_decode(out, 15, dec, &fixed) == 0, "fec23 repair bad=0");
			CHECK(fixed == 1, "fec23 repair fixed=%d", fixed);
			CHECK(memcmp(dec, in, 10) == 0, "fec23 repair row %zu bit %d", r, pos);
			out[pos] ^= 1;
		}
	}
	/* FEC 1/3 majority and fixed count */
	uint8_t src[6] = { 1, 0, 1, 1, 0, 0 }, enc[18], dec[6];
	bt_fec13_encode(src, 6, enc);
	enc[4] ^= 1;
	int fx = -1;
	bt_fec13_decode(enc, 6, dec, &fx);
	CHECK(fx == 1 && memcmp(src, dec, 6) == 0, "fec13 majority fixed=%d", fx);
}

static uint32_t rng_state = 0x12345678;
static uint32_t rng(void)
{
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 17;
	rng_state ^= rng_state << 5;
	return rng_state;
}

static void test_packet_roundtrip(void)
{
	/* ACL DM1 and DH1 encode/decode roundtrips with random UAP/clk/data */
	for (int iter = 0; iter < 200; iter++) {
		uint32_t lap = rng() & 0xFFFFFF;
		uint8_t uap = rng() & 0xFF;
		uint8_t clk6 = rng() & 0x3F;
		uint8_t type = (iter & 1) ? BT_TYPE_DM1 : BT_TYPE_DH1;
		size_t maxlen = type == BT_TYPE_DM1 ? 17 : 27;
		size_t len = rng() % (maxlen + 1);
		uint8_t data[32];
		for (size_t i = 0; i < len; i++)
			data[i] = rng();
		uint8_t llid = 1 + (rng() % 3);
		struct bt_header h = { .lt_addr = rng() & 7, .type = type,
				       .flow = rng() & 1, .arqn = rng() & 1, .seqn = rng() & 1 };
		uint8_t bits[400];
		size_t n = bt_encode_packet(lap, uap, clk6, &h, NULL, llid, data, len, bits);
		CHECK(n >= 72 + 54 && n <= 400, "encode len %zu", n);
		/* access code matches */
		uint8_t ac[72];
		bt_access_code(lap, ac);
		CHECK(memcmp(bits, ac, 72) == 0, "packet access code");
		/* decode header using known uap/clk6 */
		struct bt_header dh;
		bool hec_ok = false;
		int fixed = 0;
		bt_decode_header(bits + 72, clk6, uap, &dh, &hec_ok, &fixed);
		CHECK(hec_ok && fixed == 0, "header decode hec_ok=%d fixed=%d", hec_ok, fixed);
		CHECK(dh.lt_addr == h.lt_addr && dh.type == h.type && dh.flow == h.flow &&
		      dh.arqn == h.arqn && dh.seqn == h.seqn, "header fields");
		/* derive uap from header */
		struct bt_header dh2;
		uint8_t uap2 = bt_decode_header_derive_uap(bits + 72, clk6, &dh2, &fixed);
		CHECK(uap2 == uap, "derive uap got %02x exp %02x", uap2, uap);
		/* decode ACL */
		uint8_t dllid = 0, ddata[32];
		size_t dlen = 0;
		bool crc_ok = false;
		size_t avail = n - 72;
		bool ok = bt_decode_acl(bits + 72, avail, &dh, uap, clk6, &dllid, ddata, &dlen, &crc_ok);
		CHECK(ok && crc_ok, "decode acl ok=%d crc=%d type=%u len=%zu", ok, crc_ok, type, len);
		CHECK(dllid == llid && dlen == len && (len == 0 || memcmp(ddata, data, len) == 0),
		      "acl data mismatch type=%u len=%zu dlen=%zu llid=%u/%u", type, len, dlen, dllid, llid);
	}
	/* corrupt one payload bit -> CRC fails */
	{
		uint8_t data[5] = { 1, 2, 3, 4, 5 };
		struct bt_header h = { .lt_addr = 3, .type = BT_TYPE_DH1, .arqn = 1 };
		uint8_t bits[400];
		size_t n = bt_encode_packet(0x616cec, 0x47, 0x2b, &h, NULL, 2, data, 5, bits);
		bits[72 + 54 + 20] ^= 1;
		struct bt_header dh;
		bool hec_ok;
		int fixed = 0;
		bt_decode_header(bits + 72, 0x2b, 0x47, &dh, &hec_ok, &fixed);
		CHECK(hec_ok, "corrupted payload leaves header intact");
		uint8_t dllid = 0, ddata[32];
		size_t dlen = 0;
		bool crc_ok = true;
		bool ok = bt_decode_acl(bits + 72, n - 72, &dh, 0x47, 0x2b, &dllid, ddata, &dlen, &crc_ok);
		CHECK(!ok && !crc_ok, "corrupted payload CRC must fail ok=%d crc=%d", ok, crc_ok);
	}
}

/* Part G complete sample packets: DH1 and DM1 with UAP 0x47, header 0x123, 5 data bytes 01..05, no whitening */
static void test_sample_packets(void)
{
	struct bt_header h = { .lt_addr = 3, .type = BT_TYPE_DH1, .flow = 0, .arqn = 1, .seqn = 0 };
	uint8_t hb[10], hec[8], h18[18], h54[54];
	bt_header_bits(&h, hb);
	bt_hec(hb, 0x47, hec);
	memcpy(h18, hb, 10);
	memcpy(h18 + 10, hec, 8);
	bt_fec13_encode(h18, 18, h54);
	const char *dh1_hdr = "111111000000000111000000111000000111111000000000000000";
	for (int i = 0; i < 54; i++)
		CHECK(h54[i] == (dh1_hdr[i] - '0'), "DH1 sample header bit %d got %d", i, h54[i]);

	uint8_t data[5] = { 1, 2, 3, 4, 5 };
	uint8_t info[8 + 40 + 16];
	for (int i = 0; i < 2; i++)
		info[i] = (2 >> i) & 1; /* LLID = 10 (binary 2) => bits 0,1 */
	info[2] = 1;
	for (int i = 0; i < 5; i++)
		info[3 + i] = (5 >> i) & 1;
	for (int i = 0; i < 5; i++)
		for (int b = 0; b < 8; b++)
			info[8 + i * 8 + b] = (data[i] >> b) & 1;
	uint8_t crc[16];
	bt_crc16(info, 8 + 40, 0x47, crc);
	memcpy(info + 48, crc, 16);
	/* sample payload air bits grouped as printed: "01110100 10000000 01000000 11000000 00100000 10100000 1110110000110110" */
	const char *dh1_pay =
		"0111010010000000010000001100000000100000101000001110110000110110";
	for (int i = 0; i < 64; i++)
		CHECK(info[i] == (dh1_pay[i] - '0'), "DH1 sample payload bit %d got %d", i, info[i]);

	/* DM1: same payload FEC 2/3 (64 bits -> 70 bits -> 7 blocks = 105 bits) */
	h.type = BT_TYPE_DM1;
	bt_header_bits(&h, hb);
	bt_hec(hb, 0x47, hec);
	memcpy(h18, hb, 10);
	memcpy(h18 + 10, hec, 8);
	bt_fec13_encode(h18, 18, h54);
	const char *dm1_hdr = "111111000111111000000000111000111000000111111111111000";
	for (int i = 0; i < 54; i++)
		CHECK(h54[i] == (dm1_hdr[i] - '0'), "DM1 sample header bit %d got %d", i, h54[i]);
	uint8_t dm1_code[105];
	bt_fec23_encode(info, 64, dm1_code);
	const char *dm1_pay =
		"011101001011001000000010001011000011000011110000010000000111"
		"101000001101100101100001100010011000000010001";
	for (int i = 0; i < 105; i++)
		CHECK(dm1_code[i] == (dm1_pay[i] - '0'), "DM1 sample payload bit %d got %d", i, dm1_code[i]);
}

static void test_fhs(void)
{
	struct bt_fhs f = {
		.lap = 0x601F2A, .uap = 0x60, .nap = 0x0C9A, .eir = 0, .sr = 1,
		.class_of_device = 0x5A020C, .lt_addr = 0, .clk27_2 = 0x1234567,
		.page_scan_mode = 0,
	};
	struct bt_header h = { .lt_addr = 0, .type = BT_TYPE_FHS };
	/* inquiry response FHS: clk6 seed = X | 0x20, HEC/CRC UAP = DCI */
	uint8_t bits[400];
	size_t n = bt_encode_packet(BT_LAP_GIAC, BT_DCI, 0x15 | 0x20, &h, &f, 0, NULL, 0, bits);
	CHECK(n == 366, "FHS length %zu", n);
	/* inject one channel bit error in the FEC-coded payload, still decodes */
	bits[72 + 54 + 100] ^= 1;
	struct bt_header dh;
	struct bt_fhs df;
	uint8_t uap = 0xFF, clk6 = 0xFF;
	bool ok = bt_decode_fhs(bits + 72, n - 72, &dh, &df, &uap, &clk6);
	CHECK(ok, "FHS decode");
	CHECK(uap == BT_DCI && clk6 == (0x15 | 0x20), "FHS uap %02x clk6 %02x", uap, clk6);
	CHECK(dh.type == BT_TYPE_FHS && dh.lt_addr == 0, "FHS header");
	CHECK(df.lap == f.lap && df.uap == f.uap && df.nap == f.nap && df.eir == f.eir &&
	      df.sr == f.sr && df.class_of_device == f.class_of_device && df.lt_addr == f.lt_addr &&
	      df.clk27_2 == f.clk27_2 && df.page_scan_mode == f.page_scan_mode, "FHS fields");

	/* page response FHS: header/CRC with peripheral's UAP, payload carries master's address */
	struct bt_fhs f2 = f;
	f2.uap = 0x99;
	f2.lt_addr = 1;
	uint8_t bits2[400];
	n = bt_encode_packet(0x616cec, 0x99, 0x07 | 0x20, &h, &f2, 0, NULL, 0, bits2);
	CHECK(n == 366, "FHS2 length");
	CHECK(bt_decode_page_fhs(bits2+72, n-72, 39, 0x99, &df), "page FHS known seed");
	CHECK(!bt_decode_page_fhs(bits2+72, n-72, 38, 0x99, &df), "reject wrong seed");
	CHECK(!bt_decode_page_fhs(bits2+72, n-72, 39, 0x98, &df), "reject wrong UAP");
	ok = bt_decode_fhs(bits2 + 72, n - 72, &dh, &df, &uap, &clk6);
	CHECK(ok && uap == 0x99 && clk6 == (0x07 | 0x20) && df.uap == 0x99 && df.lap == f2.lap,
	      "FHS2 decode ok=%d uap=%02x clk6=%02x", ok, uap, clk6);
	/* heavily corrupting the payload must be rejected */
	for (int i = 0; i < 24; i++)
		bits2[72 + 54 + 20 + i] ^= 1;
	ok = bt_decode_fhs(bits2 + 72, n - 72, &dh, &df, &uap, &clk6);
	CHECK(!ok, "FHS2 corrupted payload rejected");
}

static uint32_t page_resp_n(uint32_t clkn)
{
	/* N starts at zero at the first response slot (CLKN=0x12) and increments each
	 * time CLKN1 goes to zero (start of a Central TX slot). */
	uint32_t n = 0;
	for (uint32_t t = 0x12u + 2u; t <= clkn; t += 2u)
		if (((t >> 1) & 1) == 0)
			n++;
	return n;
}

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))
#define GIAC_ADDR28 (((uint32_t)BT_DCI << 24) | BT_LAP_GIAC)

static void test_hop(void)
{
	/* Every expected value below is copied from Core Spec Vol 2 Part G section 2
	 * (page scan/inquiry scan, Peripheral page response, connection state) for all
	 * three published address sets (ULAP 0x00000000, 0x2a96ef25, 0x6587cba9). */
	const struct hop_vec *scans[3] = { partg_page_scan_0, partg_page_scan_1, partg_page_scan_2 };
	const size_t scan_n[3] = { ARRAY_LEN(partg_page_scan_0), ARRAY_LEN(partg_page_scan_1),
				   ARRAY_LEN(partg_page_scan_2) };
	const uint32_t ulaps[3] = { PARTG_ULAP_0, PARTG_ULAP_1, PARTG_ULAP_2 };
	for (int s = 0; s < 3; s++) {
		uint32_t addr28 = ulaps[s] & 0x0FFFFFFFu;
		for (size_t i = 0; i < scan_n[s]; i++) {
			uint8_t ch = bt_hop_page_scan(addr28, scans[s][i].clock);
			CHECK(ch == scans[s][i].channel, "Part G page_scan set %d clkn %x got %u exp %u",
			      s + 1, scans[s][i].clock, ch, scans[s][i].channel);
		}
	}
	const struct hop_vec *presps[3] = { partg_page_resp_0, partg_page_resp_1,
					    partg_page_resp_2 };
	const size_t presp_n[3] = { ARRAY_LEN(partg_page_resp_0), ARRAY_LEN(partg_page_resp_1),
				    ARRAY_LEN(partg_page_resp_2) };
	for (int s = 0; s < 3; s++) {
		uint32_t addr28 = ulaps[s] & 0x0FFFFFFFu;
		for (size_t i = 0; i < presp_n[s]; i++) {
			uint32_t clkn = presps[s][i].clock;
			uint8_t ch = bt_hop_page_response(addr28, 0x10, clkn, page_resp_n(clkn));
			CHECK(ch == presps[s][i].channel, "Part G page_resp set %d clkn %x got %u exp %u",
			      s + 1, clkn, ch, presps[s][i].channel);
		}
	}
	const struct hop_vec *conns[3] = { partg_conn_0, partg_conn_1, partg_conn_2 };
	const size_t conn_n[3] = { ARRAY_LEN(partg_conn_0), ARRAY_LEN(partg_conn_1),
				   ARRAY_LEN(partg_conn_2) };
	for (int s = 0; s < 3; s++) {
		uint32_t addr28 = ulaps[s] & 0x0FFFFFFFu;
		for (size_t i = 0; i < conn_n[s]; i++) {
			uint8_t ch = bt_hop_connection(addr28, conns[s][i].clock);
			CHECK(ch == conns[s][i].channel, "Part G conn set %d clk %x got %u exp %u",
			      s + 1, conns[s][i].clock, ch, conns[s][i].channel);
		}
	}

	/* Part G has no published vector for the GIAC inquiry scan sequence or the
	 * inquiry response sequence (the Page/Inquiry tables are for the Central's page
	 * and inquiry hopping states). Check only that these functions follow the
	 * Table 2.2 path verified above for the other states: X=CLKN16-12 (+N), Y1=0
	 * for inquiry scan, Y1=1 for inquiry response, address GIAC/DCI, A..E from the
	 * address with no clock XOR, F=0. (Model-only check; see docs/spp_progress.md.) */
	for (uint32_t clkn = 0; clkn < 0x50000; clkn += 0x1001) {
		uint8_t x = (uint8_t)((clkn >> 12) & 0x1F);
		uint8_t a = bt_hop_inquiry_scan(clkn);
		uint8_t b = bt_hop_kernel(GIAC_ADDR28, x, 0, 0, 0, 0, 0);
		CHECK(a == b, "inquiry_scan path clkn %x %u vs kernel %u", clkn, a, b);
		for (uint32_t n = 0; n < 5; n++) {
			a = bt_hop_inquiry_response(clkn, n);
			b = bt_hop_kernel(GIAC_ADDR28, (uint8_t)((x + n) & 0x1F), 1, 0, 0, 0, 0);
			CHECK(a == b, "inquiry_response path clkn %x n %u %u vs %u", clkn, n, a, b);
		}
	}
	/* Channel outputs always valid. */
	for (int i = 0; i < 1000; i++) {
		uint32_t addr = rng() & 0x0FFFFFFF;
		for (int x = 0; x < 32; x++) {
			uint8_t c = bt_hop_kernel(addr, x, 0, 0, 0, 0, 0);
			CHECK(c < 79, "hop channel range %u", c);
		}
	}
}

static void test_dh_bytes(void)
{
	bt_dh_init();
	unsigned accepted = 0;
	for (unsigned i = 0; i < 100000; i++) {
		uint8_t data[27], bits[400], a[27], raw[32] = {0}, mine[32], *b = NULL, la = 9, lb = 9, uap = rng(), clk = rng() & 63;
		size_t n = rng() % 28, na = 99, nb = 99;
		for (int k = 0; k < 27; k++) data[k] = rng();
		struct bt_header h = { .lt_addr = 1, .type = BT_TYPE_DH1 };
		memset(bits, 0, sizeof(bits));
		bt_encode_packet(0x123456, uap, clk, &h, NULL, 1 + (i & 1), data, n, bits);
		CHECK(bt_dh_encode(BT_TYPE_DH1, uap, clk, 1 + (i & 1), data, n, mine) == n + 3, "DH1 size");
		for (unsigned k = 0; k < (n + 3)*8; k++) CHECK((mine[k/8] >> k%8 & 1) == bits[126 + k], "DH1 bit %u", k);
		/* Damage two of three, some only in bits the length leaves unused. */
		for (unsigned k = 0; k < i % 3; k++) bits[126 + rng() % 240] ^= 1;
		for (unsigned k = 0; k < 240; k++) raw[k/8] |= bits[126 + k] << k%8;
		const bool x = bt_decode_acl(bits + 72, 294, &h, uap, clk, &la, a, &na, NULL);
		const bool y = bt_dh_decode(BT_TYPE_DH1, uap, clk, raw, &lb, &b, &nb);
		CHECK(x == y, "DH1 verdict %d vs %d", x, y);
		if (x && y) { accepted++; CHECK(la == lb && na == nb && !memcmp(a, b, na), "DH1 data"); }
	}
	CHECK(accepted > 33000, "DH1 accepted %u", accepted);
	accepted = 0;
	for (unsigned i = 0; i < 100000; i++) {
		const uint8_t uap = rng(), clk = rng() & 63;
		const struct bt_header h = { .lt_addr = 1, .type = BT_TYPE_DM1 };
		uint8_t data[17], bits[400] = {0}, raw[33] = {0}, a[27], b[20], la, lb;
		size_t n = rng() % 18, na, nb;
		for (size_t k = 0; k < n; k++) data[k] = rng();
		bt_encode_packet(0x123456, uap, clk, &h, NULL, 2, data, n, bits);
		for (unsigned k = 0; k < i % 5; k++) bits[126 + rng() % 240] ^= 1;
		for (unsigned k = 0; k < 240; k++) raw[k/8] |= bits[126 + k] << k%8;
		const bool x = bt_decode_acl(bits + 72, 294, &h, uap, clk, &la, a, &na, NULL);
		const bool y = bt_dm1_decode(uap, clk, raw, &lb, b, &nb);
		CHECK(x == y, "DM1 verdict %d vs %d", x, y);
		if (x && y) { accepted++; CHECK(la == lb && na == nb && !memcmp(a, b, na), "DM1 data"); }
		if (y) CHECK(bt_dm1_bytes(clk, raw) == ((8*(nb + 3) + 9)/10*15 + 7)/8, "DM1 size");
	}
	CHECK(accepted > 50000, "DM1 accepted %u", accepted);
	for (unsigned i = 0; i < 20000; i++) {
		const uint8_t type = i & 1 ? BT_TYPE_DH3 : BT_TYPE_DH5, uap = rng(), clk = rng() & 63;
		uint8_t data[339], raw[BT_DH_RAW_MAX], *b, llid;
		size_t n = rng() % (bt_dh_max(type) + 1), len;
		for (size_t k = 0; k < n; k++) data[k] = rng();
		const size_t size = bt_dh_encode(type, uap, clk, 2, data, n, raw);
		CHECK(size == n + 4 && bt_dh_bytes(type, clk, raw) == size, "multi-slot size");
		if (i % 4 > 1) raw[rng() % size] ^= 1 << rng() % 8;
		const bool ok = bt_dh_decode(type, uap, clk, raw, &llid, &b, &len);
		CHECK(ok == (i % 4 < 2), "multi-slot verdict");
		if (ok) CHECK(llid == 2 && len == n && !memcmp(b, data, n), "multi-slot data");
	}
}

int main(void)
{
	test_dh_bytes();
	test_access_code();
	test_whitening();
	test_hec_crc_fec();
	test_packet_roundtrip();
	test_sample_packets();
	test_fhs();
	test_hop();
	if (g_fail) {
		printf("%d FAILURES\n", g_fail);
		return 1;
	}
	printf("all bt_bb host tests passed\n");
	return 0;
}
