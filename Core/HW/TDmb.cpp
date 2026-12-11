// Copyright (c) 2012- PPSSPP Project.

// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, version 2.0 or later versions.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License 2.0 for more details.

// A copy of the GPL 2.0 should have been included with the program.
// If not, see http://www.gnu.org/licenses/

// Official git repository and contact information can be found at
// https://github.com/hrydgard/ppsspp and http://www.ppsspp.org/.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "Common/Log.h"
#include "Core/HW/TDmb.h"

namespace TDmb {

// FIB layout and FIG encodings are from ETSI EN 300 401.
static const int FIB_DATA_SIZE = 30;

static const Service servicesA[] = {
	{ "PPSSPP TV 1", 0x1001, 1, 0, 1 },
	{ "PPSSPP TV 2", 0x1002, 2, 1, 2 },
};

static const Service servicesB[] = {
	{ "PPSSPP TV 3", 0x1003, 1, 2, 3 },
	{ "PPSSPP TV 4", 0x1004, 2, 3, 4 },
};

static const Service servicesRadio[] = {
	{ "PPSSPP Radio 1", 0x1011, 1, 0, 0, "C-D-E-F-G-A-G-F-E-D-" },  // A scale
	// Ode to Joy
	{ "PPSSPP Radio 2", 0x1012, 2, 0, 0, "E-E-F-G-G-F-E-D-C-C-D-E-E--DD---E-E-F-G-G-F-E-D-C-C-D-E-D--CC---" },
	// Twinkle, Twinkle, Little Star
	{ "PPSSPP Radio 3", 0x1013, 3, 0, 0, "C-C-G-G-A-A-G---F-F-E-E-D-D-C---G-G-F-F-E-E-D---G-G-F-F-E-E-D---C-C-G-G-A-A-G---F-F-E-E-D-D-C---" },
	// Frere Jacques
	{ "PPSSPP Radio 4", 0x1014, 4, 0, 0, "C-D-E-C-C-D-E-C-E-F-G---E-F-G---GAGFE-C-GAGFE-C-C-g-C---C-g-C---" },
};

// Korean band III blocks 8A, 8B and 12A, in kHz: all ones the app's shortest scan visits.
static const std::vector<Ensemble> ensembles = {
	{ 181280, 0x4001, "PPSSPP DMB A", servicesA, (int)(sizeof(servicesA) / sizeof(servicesA[0])) },
	{ 205280, 0x4002, "PPSSPP DMB B", servicesB, (int)(sizeof(servicesB) / sizeof(servicesB[0])) },
	{ 183008, 0x4003, "PPSSPP DAB", servicesRadio, (int)(sizeof(servicesRadio) / sizeof(servicesRadio[0])) },
};

const std::vector<Ensemble> &Ensembles() {
	return ensembles;
}

const Ensemble *FindEnsemble(uint32_t frequencyKHz) {
	for (const Ensemble &e : ensembles) {
		if (e.frequencyKHz == frequencyKHz) {
			return &e;
		}
	}
	return nullptr;
}

const Service *FindService(uint32_t frequencyKHz, int subChId) {
	const Ensemble *e = FindEnsemble(frequencyKHz);
	if (!e) {
		return nullptr;
	}
	for (int i = 0; i < e->numServices; i++) {
		if (e->services[i].subChId == subChId) {
			return &e->services[i];
		}
	}
	return nullptr;
}

int FibsPerFrame(int mode) {
	static const int fibs[4] = { 12, 3, 4, 6 };
	return fibs[mode & 3];
}

typedef std::vector<uint8_t> Bytes;

// FIG type 0: header, then C/N, OE, P/D and the extension.
static Bytes Fig0(int ext, bool pd, const Bytes &body) {
	Bytes fig;
	fig.push_back((uint8_t)((0 << 5) | (body.size() + 1)));
	fig.push_back((uint8_t)((pd ? 0x20 : 0) | ext));
	fig.insert(fig.end(), body.begin(), body.end());
	return fig;
}

// FIG type 1 (labels): charset 0 (EBU Latin), the id, 16 characters and the abbreviation flags.
static Bytes Fig1(int ext, uint16_t id, const char *label) {
	Bytes fig;
	fig.push_back((uint8_t)((1 << 5) | 21));
	fig.push_back((uint8_t)ext);
	fig.push_back(id >> 8);
	fig.push_back(id & 0xFF);
	size_t len = strlen(label);
	for (size_t i = 0; i < 16; i++) {
		fig.push_back(i < len ? (uint8_t)label[i] : ' ');
	}
	// Abbreviate to the first eight characters.
	fig.push_back(0xFF);
	fig.push_back(0x00);
	return fig;
}

static std::vector<Bytes> BuildFigs(const Ensemble &ensemble, uint32_t frameCount) {
	std::vector<Bytes> figs;

	// 0/0 ensemble information. Every frame starts with it (the app syncs on its header byte, 0x05).
	uint32_t cifCount = (frameCount * 4) % 5000;
	figs.push_back(Fig0(0, false, {
		(uint8_t)(ensemble.eid >> 8), (uint8_t)ensemble.eid,
		(uint8_t)((cifCount / 250) & 0x1F), (uint8_t)(cifCount % 250),
	}));

	// 0/1 sub-channel organisation, long form: EEP 3-A, which takes 6 CUs per 8 kbit/s. TV channels
	// get 408 CUs (544 kbit/s).
	Bytes subch;
	uint16_t start = 0;
	for (int i = 0; i < ensemble.numServices; i++) {
		const Service &s = ensemble.services[i];
		uint16_t size = s.IsRadio() ? RADIO_BITRATE_KBPS / 8 * 6 : 408;
		subch.push_back((uint8_t)((s.subChId << 2) | (start >> 8)));
		subch.push_back((uint8_t)start);
		subch.push_back((uint8_t)(0x80 | (0 << 4) | (2 << 2) | (size >> 8)));
		subch.push_back((uint8_t)size);
		start += size;
	}
	figs.push_back(Fig0(1, false, subch));

	// 0/2 service organisation: one stream mode data component (TMId 1) per service, DSCTy 24
	// (MPEG-2 transport stream), as T-DMB video services are signalled. Radio stations have an audio
	// component (TMId 0) instead, ASCTy 0 (foreground sound).
	for (int i = 0; i < ensemble.numServices; i++) {
		const Service &s = ensemble.services[i];
		figs.push_back(Fig0(2, false, {
			(uint8_t)(s.sid >> 8), (uint8_t)s.sid,
			0x01,
			(uint8_t)(s.IsRadio() ? 0 : ((1 << 6) | 24)),
			(uint8_t)((s.subChId << 2) | 0x02),
		}));
	}

	figs.push_back(Fig1(0, ensemble.eid, ensemble.label));
	for (int i = 0; i < ensemble.numServices; i++) {
		figs.push_back(Fig1(1, ensemble.services[i].sid, ensemble.services[i].label));
	}
	return figs;
}

void BuildFicFrame(const Ensemble &ensemble, int mode, uint32_t frameCount, std::vector<uint8_t> *out) {
	int numFibs = FibsPerFrame(mode);
	out->assign(numFibs * FIB_DATA_SIZE, 0);

	std::vector<Bytes> figs = BuildFigs(ensemble, frameCount);
	size_t next = 0;
	for (int fib = 0; fib < numFibs; fib++) {
		uint8_t *data = out->data() + fib * FIB_DATA_SIZE;
		int pos = 0;
		// Whatever doesn't fit in this frame waits for the next one.
		while (next < figs.size() && pos + (int)figs[next].size() <= FIB_DATA_SIZE) {
			memcpy(data + pos, figs[next].data(), figs[next].size());
			pos += (int)figs[next].size();
			next++;
		}
		if (pos < FIB_DATA_SIZE) {
			// End marker, then zero padding.
			data[pos] = 0xFF;
		}
		if (next == figs.size() && fib + 1 < numFibs) {
			// Fill the rest of the frame again from the start, 0/0 excepted.
			next = 1;
		}
	}
}

// Test patterns.

struct Rgb {
	int r, g, b;
};

// BT.601, studio range.
static void ToYCbCr(Rgb c, uint8_t *y, uint8_t *cb, uint8_t *cr) {
	*y = (uint8_t)std::clamp((66 * c.r + 129 * c.g + 25 * c.b + 128) / 256 + 16, 16, 235);
	*cb = (uint8_t)std::clamp((-38 * c.r - 74 * c.g + 112 * c.b + 128) / 256 + 128, 16, 240);
	*cr = (uint8_t)std::clamp((112 * c.r - 94 * c.g - 18 * c.b + 128) / 256 + 128, 16, 240);
}

// Fills a rectangle. Chroma follows the even pixels, so rectangles should start and end on them.
static void FillRect(Picture *pic, int x0, int y0, int w, int h, Rgb c) {
	uint8_t yv, cbv, crv;
	ToYCbCr(c, &yv, &cbv, &crv);
	int x1 = std::min(x0 + w, (int)VIDEO_WIDTH);
	int y1 = std::min(y0 + h, (int)VIDEO_HEIGHT);
	x0 = std::max(x0, 0);
	y0 = std::max(y0, 0);
	for (int y = y0; y < y1; y++) {
		memset(pic->y + y * VIDEO_WIDTH + x0, yv, x1 - x0);
	}
	for (int y = y0 / 2; y < (y1 + 1) / 2; y++) {
		memset(pic->cb + y * (VIDEO_WIDTH / 2) + x0 / 2, cbv, (x1 - x0 + 1) / 2);
		memset(pic->cr + y * (VIDEO_WIDTH / 2) + x0 / 2, crv, (x1 - x0 + 1) / 2);
	}
}

// 5x7 glyphs for 0-9 and ':', one byte per row, the low 5 bits.
static const uint8_t font[11][7] = {
	{ 0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E },
	{ 0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E },
	{ 0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F },
	{ 0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E },
	{ 0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02 },
	{ 0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E },
	{ 0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E },
	{ 0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 },
	{ 0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E },
	{ 0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C },
	{ 0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00 },
};

static int DrawText(Picture *pic, int x, int y, int scale, const char *text, Rgb c) {
	for (const char *p = text; *p; p++) {
		int glyph = *p == ':' ? 10 : *p - '0';
		if (glyph >= 0 && glyph <= 10) {
			for (int row = 0; row < 7; row++) {
				for (int col = 0; col < 5; col++) {
					if (font[glyph][row] & (0x10 >> col)) {
						FillRect(pic, x + col * scale, y + row * scale, scale, scale, c);
					}
				}
			}
		}
		x += 6 * scale;
	}
	return x;
}

static const Rgb black = { 0, 0, 0 };
static const Rgb white = { 255, 255, 255 };

static void DrawBackground(int pattern, Picture *pic) {
	switch (pattern % 4) {
	case 0:
	{
		// 75% colour bars, on macroblock boundaries.
		static const Rgb bars[7] = {
			{ 191, 191, 191 }, { 191, 191, 0 }, { 0, 191, 191 }, { 0, 191, 0 },
			{ 191, 0, 191 }, { 191, 0, 0 }, { 0, 0, 191 },
		};
		static const int edges[8] = { 0, 48, 96, 144, 192, 240, 288, 320 };
		for (int i = 0; i < 7; i++) {
			FillRect(pic, edges[i], 0, edges[i + 1] - edges[i], 176, bars[i]);
			FillRect(pic, edges[i], 176, edges[i + 1] - edges[i], 64, bars[6 - i]);
		}
		break;
	}
	case 1:
		// Grey ramp above, hue ramp below: each column the same all the way down.
		for (int x = 0; x < VIDEO_WIDTH; x += 2) {
			int v = x * 255 / (VIDEO_WIDTH - 2);
			FillRect(pic, x, 0, 2, 128, { v, v, v });
			FillRect(pic, x, 128, 2, 112, { v, 255 - v, 128 });
		}
		break;
	case 2:
		// A checkerboard of 64 pixel squares.
		for (int y = 0; y < VIDEO_HEIGHT; y += 64) {
			for (int x = 0; x < VIDEO_WIDTH; x += 64) {
				bool odd = ((x + y) / 64) & 1;
				FillRect(pic, x, y, 64, 64, odd ? Rgb{ 32, 64, 160 } : Rgb{ 224, 192, 32 });
			}
		}
		break;
	case 3:
		// Each row the same all the way across: a vertical rainbow.
		for (int y = 0; y < VIDEO_HEIGHT; y += 2) {
			int t = y * 6 * 256 / VIDEO_HEIGHT;
			int seg = t / 256, f = t % 256;
			Rgb c;
			switch (seg) {
			case 0: c = { 255, f, 0 }; break;
			case 1: c = { 255 - f, 255, 0 }; break;
			case 2: c = { 0, 255, f }; break;
			case 3: c = { 0, 255 - f, 255 }; break;
			case 4: c = { f, 0, 255 }; break;
			default: c = { 255, 0, 255 - f }; break;
			}
			FillRect(pic, 0, y, VIDEO_WIDTH, 2, c);
		}
		break;
	}
}

void DrawPicture(const Service &service, uint32_t frame, Picture *pic) {
	DrawBackground(service.pattern, pic);

	// The channel number, large, top left.
	char text[16];
	snprintf(text, sizeof(text), "%d", service.number);
	FillRect(pic, 16, 16, 16 + (int)strlen(text) * 30, 56, black);
	DrawText(pic, 24, 22, 6, text, white);

	// A clock, bottom right, counting seconds since tuning in.
	uint32_t seconds = frame / VIDEO_FPS;
	snprintf(text, sizeof(text), "%02u:%02u", (seconds / 60) % 100, seconds % 60);
	FillRect(pic, 208, 208, 96, 24, black);
	DrawText(pic, 214, 212, 2, text, white);

	// A square crossing the screen and back, one 16 pixel step every frame.
	int travel = VIDEO_WIDTH - 16;
	int pos = (int)((frame * 4) % (2 * travel));
	if (pos > travel) {
		pos = 2 * travel - pos;
	}
	pos &= ~1;
	FillRect(pic, pos, 96, 16, 16, white);
	FillRect(pic, pos + 4, 100, 8, 8, { 255, 0, 0 });
}

// H.264 (ITU-T H.264) bit writing.

class BitWriter {
public:
	void Bit(int b) {
		cur_ = (uint8_t)((cur_ << 1) | (b & 1));
		if (++bits_ == 8) {
			buf_.push_back(cur_);
			cur_ = 0;
			bits_ = 0;
		}
	}
	void U(int n, uint32_t v) {
		for (int i = n - 1; i >= 0; i--) {
			Bit((v >> i) & 1);
		}
	}
	void Ue(uint32_t v) {
		uint32_t x = v + 1;
		int len = 0;
		while ((x >> len) > 1) {
			len++;
		}
		U(len, 0);
		U(len + 1, x);
	}
	void Se(int v) {
		Ue(v <= 0 ? (uint32_t)(-2 * v) : (uint32_t)(2 * v - 1));
	}
	void AlignZero() {
		while (bits_) {
			Bit(0);
		}
	}
	void Trailing() {
		Bit(1);
		AlignZero();
	}
	const Bytes &Data() const { return buf_; }

private:
	Bytes buf_;
	uint8_t cur_ = 0;
	int bits_ = 0;
};

// The NAL unit with its header and emulation prevention bytes, without a start code.
static Bytes MakeNal(uint8_t header, const Bytes &rbsp) {
	Bytes nal;
	nal.push_back(header);
	int zeros = 0;
	for (uint8_t b : rbsp) {
		if (zeros >= 2 && b <= 3) {
			nal.push_back(3);
			zeros = 0;
		}
		nal.push_back(b);
		zeros = b == 0 ? zeros + 1 : 0;
	}
	return nal;
}

enum {
	MB_W = VIDEO_WIDTH / 16,
	MB_H = VIDEO_HEIGHT / 16,
	LOG2_MAX_FRAME_NUM = 11,
};

H264Encoder::H264Encoder(int levelIdc, bool frameRateInfo) {
	// Field values picked so the SPS comes to 9 bytes and the PPS to 5, the sizes the app copies.
	BitWriter sps;
	sps.U(8, 66);  // profile_idc: baseline
	sps.U(8, 0xC0);  // constraint_set0 and 1
	sps.U(8, levelIdc);
	sps.Ue(0);  // seq_parameter_set_id
	sps.Ue(LOG2_MAX_FRAME_NUM - 4);  // log2_max_frame_num_minus4
	sps.Ue(2);  // pic_order_cnt_type: output order is decoding order
	sps.Ue(3);  // max_num_ref_frames
	sps.U(1, 0);  // gaps_in_frame_num_value_allowed_flag
	sps.Ue(MB_W - 1);
	sps.Ue(MB_H - 1);
	sps.U(1, 1);  // frame_mbs_only_flag
	sps.U(1, 1);  // direct_8x8_inference_flag
	sps.U(1, 0);  // frame_cropping_flag
	sps.U(1, frameRateInfo ? 1 : 0);  // vui_parameters_present_flag
	if (frameRateInfo) {
		sps.U(1, 0);  // aspect_ratio_info_present_flag
		sps.U(1, 0);  // overscan_info_present_flag
		sps.U(1, 0);  // video_signal_type_present_flag
		sps.U(1, 0);  // chroma_loc_info_present_flag
		sps.U(1, 1);  // timing_info_present_flag
		sps.U(32, 1);  // num_units_in_tick
		sps.U(32, 2 * VIDEO_FPS);  // time_scale: two ticks a frame
		sps.U(1, 1);  // fixed_frame_rate_flag
		sps.U(1, 0);  // nal_hrd_parameters_present_flag
		sps.U(1, 0);  // vcl_hrd_parameters_present_flag
		sps.U(1, 0);  // pic_struct_present_flag
		sps.U(1, 0);  // bitstream_restriction_flag
	}
	sps.Trailing();
	sps_ = MakeNal(0x67, sps.Data());

	BitWriter pps;
	pps.Ue(0);  // pic_parameter_set_id
	pps.Ue(0);  // seq_parameter_set_id
	pps.U(1, 0);  // entropy_coding_mode_flag: CAVLC
	pps.U(1, 0);  // bottom_field_pic_order_in_frame_present_flag
	pps.Ue(0);  // num_slice_groups_minus1
	pps.Ue(0);  // num_ref_idx_l0_default_active_minus1
	pps.Ue(0);  // num_ref_idx_l1_default_active_minus1
	pps.U(1, 0);  // weighted_pred_flag
	pps.U(2, 0);  // weighted_bipred_idc
	pps.Se(8);  // pic_init_qp_minus26 (unused, there's no residual)
	pps.Se(0);  // pic_init_qs_minus26
	pps.Se(0);  // chroma_qp_index_offset
	pps.U(1, 1);  // deblocking_filter_control_present_flag, so slices can turn it off
	pps.U(1, 0);  // constrained_intra_pred_flag
	pps.U(1, 0);  // redundant_pic_cnt_present_flag
	pps.Trailing();
	pps_ = MakeNal(0x68, pps.Data());

	_dbg_assert_(frameRateInfo || sps_.size() == 9);
	_dbg_assert_(pps_.size() == 5);
}

static bool SameBlock(const uint8_t *a, const uint8_t *b, int stride, int x, int y, int size) {
	for (int j = 0; j < size; j++) {
		if (memcmp(a + (y + j) * stride + x, b + (y + j) * stride + x, size) != 0) {
			return false;
		}
	}
	return true;
}

// Whether every row of the block equals the row just above it (vertical prediction), or every
// column the column to its left (horizontal prediction).
static bool PredictsVertically(const uint8_t *p, int stride, int x, int y, int size) {
	if (y == 0) {
		return false;
	}
	for (int j = 0; j < size; j++) {
		if (memcmp(p + (y + j) * stride + x, p + (y - 1) * stride + x, size) != 0) {
			return false;
		}
	}
	return true;
}

static bool PredictsHorizontally(const uint8_t *p, int stride, int x, int y, int size) {
	if (x == 0) {
		return false;
	}
	for (int j = 0; j < size; j++) {
		const uint8_t *row = p + (y + j) * stride;
		for (int i = 0; i < size; i++) {
			if (row[x + i] != row[x - 1]) {
				return false;
			}
		}
	}
	return true;
}

static void WritePcm(BitWriter &bw, const Picture &pic, int mx, int my) {
	bw.AlignZero();
	for (int j = 0; j < 16; j++) {
		for (int i = 0; i < 16; i++) {
			bw.U(8, pic.y[(my * 16 + j) * VIDEO_WIDTH + mx * 16 + i]);
		}
	}
	for (const uint8_t *plane : { pic.cb, pic.cr }) {
		for (int j = 0; j < 8; j++) {
			for (int i = 0; i < 8; i++) {
				bw.U(8, plane[(my * 8 + j) * (VIDEO_WIDTH / 2) + mx * 8 + i]);
			}
		}
	}
}

void H264Encoder::Encode(const Picture &pic, bool idr, std::vector<uint8_t> *out) {
	if (idr) {
		frameNum_ = 0;
	}

	BitWriter bw;
	bw.Ue(0);  // first_mb_in_slice
	bw.Ue(idr ? 7 : 5);  // slice_type: I or P, the same for the whole picture
	bw.Ue(0);  // pic_parameter_set_id
	bw.U(LOG2_MAX_FRAME_NUM, frameNum_);
	if (idr) {
		bw.Ue(idrId_++ & 0xFFFF);  // idr_pic_id
		bw.U(1, 0);  // no_output_of_prior_pics_flag
		bw.U(1, 0);  // long_term_reference_flag
	} else {
		bw.U(1, 0);  // num_ref_idx_active_override_flag
		bw.U(1, 0);  // ref_pic_list_modification_flag_l0
		bw.U(1, 0);  // adaptive_ref_pic_marking_mode_flag
	}
	bw.Se(0);  // slice_qp_delta
	bw.Ue(1);  // disable_deblocking_filter_idc

	const int cstride = VIDEO_WIDTH / 2;
	// TotalCoeff of the neighbouring blocks for coeff_token: 16 next to I_PCM, otherwise 0.
	bool pcm[MB_H][MB_W]{};
	int skipRun = 0;
	for (int my = 0; my < MB_H; my++) {
		for (int mx = 0; mx < MB_W; mx++) {
			if (!idr) {
				bool same = SameBlock(pic.y, prev_.y, VIDEO_WIDTH, mx * 16, my * 16, 16) &&
					SameBlock(pic.cb, prev_.cb, cstride, mx * 8, my * 8, 8) &&
					SameBlock(pic.cr, prev_.cr, cstride, mx * 8, my * 8, 8);
				if (same) {
					// P_Skip. Every motion vector in these pictures is zero, so this copies the
					// macroblock from the previous picture.
					skipRun++;
					continue;
				}
				bw.Ue(skipRun);
				skipRun = 0;
				bw.Ue(5 + 25);  // mb_type: I_PCM in a P slice
				WritePcm(bw, pic, mx, my);
				continue;
			}

			int lumaMode = -1;
			if (PredictsVertically(pic.y, VIDEO_WIDTH, mx * 16, my * 16, 16)) {
				lumaMode = 0;
			} else if (PredictsHorizontally(pic.y, VIDEO_WIDTH, mx * 16, my * 16, 16)) {
				lumaMode = 1;
			}
			int chromaMode = -1;
			if (PredictsVertically(pic.cb, cstride, mx * 8, my * 8, 8) && PredictsVertically(pic.cr, cstride, mx * 8, my * 8, 8)) {
				chromaMode = 2;
			} else if (PredictsHorizontally(pic.cb, cstride, mx * 8, my * 8, 8) && PredictsHorizontally(pic.cr, cstride, mx * 8, my * 8, 8)) {
				chromaMode = 1;
			}

			if (lumaMode < 0 || chromaMode < 0) {
				bw.Ue(25);  // mb_type: I_PCM
				WritePcm(bw, pic, mx, my);
				pcm[my][mx] = true;
				continue;
			}

			// I_16x16 with no coded coefficients: mb_type 1 + the prediction mode.
			bw.Ue(1 + lumaMode);
			bw.Ue(chromaMode);  // intra_chroma_pred_mode
			bw.Se(0);  // mb_qp_delta
			// The Intra16x16DCLevel block is always there: coeff_token for no coefficients,
			// whose code depends on nC, from the blocks left and above.
			bool hasA = mx > 0, hasB = my > 0;
			int nA = hasA && pcm[my][mx - 1] ? 16 : 0;
			int nB = hasB && pcm[my - 1][mx] ? 16 : 0;
			int nC = hasA && hasB ? (nA + nB + 1) >> 1 : (hasA ? nA : nB);
			if (nC < 2) {
				bw.U(1, 1);
			} else if (nC < 4) {
				bw.U(2, 3);
			} else if (nC < 8) {
				bw.U(4, 0xF);
			} else {
				bw.U(6, 3);
			}
		}
	}
	if (skipRun) {
		bw.Ue(skipRun);
	}
	bw.Trailing();

	Bytes nal = MakeNal(idr ? 0x65 : 0x41, bw.Data());
	static const uint8_t startCode[4] = { 0, 0, 0, 1 };
	out->insert(out->end(), startCode, startCode + 4);
	out->insert(out->end(), nal.begin(), nal.end());

	prev_ = pic;
	frameNum_ = (frameNum_ + 1) & ((1 << LOG2_MAX_FRAME_NUM) - 1);
}

// The transport stream.

enum : uint16_t {
	PID_PAT = 0x0000,
	PID_PMT = 0x0100,
	PID_OD = 0x0101,
	PID_VIDEO = 0x0113,
	PID_AUDIO = 0x0114,
	PID_NULL = 0x1FFF,

	ES_ID_OD = 1,
	ES_ID_VIDEO = 3,
	OD_ID_VIDEO = 2,
	ES_ID_AUDIO = 4,
	OD_ID_AUDIO = 3,
};

// The audio: silent ER BSAC (ISO/IEC 14496-3), the codec T-DMB uses, mono at 48 kHz.
// 1024 samples a frame, so a frame lasts 1920 ticks of 90 kHz.
static const int AUDIO_FRAME_TICKS = 1920;
static const int AUDIO_FRAME_BYTES = 16;

// AudioSpecificConfig: object type 22 (ER BSAC), 48 kHz, mono, 1024-sample frames, no core
// coder, extensionFlag (required for ER types) with numOfSubFrame and layer_length 0, no
// extensionFlag3, epConfig 0.
static const uint8_t bsacConfig[5] = { 0xB1, 0x89, 0x00, 0x00, 0x00 };

// A frame with nothing in it: the header fields of bsac_header() and general_header(), with
// base_band 1 (the decoder refuses 0) and max_sfb 0, so no band carries data, then zero padding.
static Bytes SilentBsacFrame() {
	BitWriter bw;
	bw.U(11, AUDIO_FRAME_BYTES);  // frame_length, in bytes
	bw.U(4, 0);  // header_length
	bw.U(1, 0);  // sba_mode
	bw.U(6, 0);  // top_layer
	bw.U(2, 0);  // base_snf_thr
	bw.U(8, 0);  // max_scalefactor
	bw.U(5, 1);  // base_band
	bw.U(5, 0);  // cband_si_type
	bw.U(3, 0);  // base_scf_model
	bw.U(3, 0);  // enh_scf_model
	bw.U(4, 0);  // max_sfb_si_len
	bw.U(1, 0);  // reserved_bit
	bw.U(2, 0);  // window_sequence: ONLY_LONG_SEQUENCE
	bw.U(1, 0);  // window_shape
	bw.U(6, 0);  // max_sfb
	bw.U(1, 0);  // pns_data_present
	bw.U(1, 0);  // tns_data_present
	bw.U(1, 0);  // ltp_data_present
	bw.AlignZero();
	Bytes frame = bw.Data();
	frame.resize(AUDIO_FRAME_BYTES, 0);
	return frame;
}

static const int TS_PACKET_SIZE = 188;
// Presentation runs this far behind the PCR.
static const int64_t PTS_DELAY = 45000;

uint32_t Crc32(const uint8_t *data, size_t size) {
	uint32_t crc = 0xFFFFFFFF;
	for (size_t i = 0; i < size; i++) {
		crc ^= (uint32_t)data[i] << 24;
		for (int b = 0; b < 8; b++) {
			crc = (crc & 0x80000000) ? (crc << 1) ^ 0x04C11DB7 : crc << 1;
		}
	}
	return crc;
}

// An MPEG-4 descriptor: tag and the expandable size (ISO/IEC 14496-1).
static Bytes Descriptor(uint8_t tag, const Bytes &body) {
	Bytes d;
	d.push_back(tag);
	size_t size = body.size();
	if (size >= 0x80) {
		d.push_back((uint8_t)(0x80 | (size >> 7)));
	}
	d.push_back((uint8_t)(size & 0x7F));
	d.insert(d.end(), body.begin(), body.end());
	return d;
}

static void Put16(Bytes &b, uint32_t v) {
	b.push_back((uint8_t)(v >> 8));
	b.push_back((uint8_t)v);
}

static void Put24(Bytes &b, uint32_t v) {
	b.push_back((uint8_t)(v >> 16));
	Put16(b, v);
}

static void Put32(Bytes &b, uint32_t v) {
	Put16(b, v >> 16);
	Put16(b, v);
}

static void Append(Bytes &b, const Bytes &more) {
	b.insert(b.end(), more.begin(), more.end());
}

// SLConfigDescriptor. Object descriptors: one packet per AU, all random access points, no
// timestamps, so a one-byte SL header. Video and audio: also a random access flag and 33-bit
// 90 kHz timestamps.
static Bytes SlConfig(bool timed) {
	Bytes b;
	b.push_back(0);  // predefined: custom
	if (timed) {
		// useAccessUnitStart, End, RandomAccessPoint, TimeStamps.
		b.push_back(0x80 | 0x40 | 0x20 | 0x04);
		Put32(b, 90000);  // timeStampResolution
		Put32(b, 0);  // OCRResolution
		b.push_back(33);  // timeStampLength
	} else {
		// useAccessUnitStart, End, hasRandomAccessUnitsOnly.
		b.push_back(0x80 | 0x40 | 0x10);
		Put32(b, 1000);
		Put32(b, 0);
		b.push_back(0);
	}
	b.push_back(0);  // OCRLength
	b.push_back(0);  // AU_Length
	b.push_back(0);  // instantBitrateLength
	// degradationPriorityLength (4), AU_seqNumLength (5), packetSeqNumLength (5), reserved (2).
	Put16(b, 0x0003);
	return Descriptor(0x06, b);
}

// ES_Descriptor with its DecoderConfigDescriptor.
static Bytes EsDescriptor(uint16_t esId, uint8_t objectType, uint8_t streamType, const Bytes &dsi, bool video) {
	Bytes dc;
	dc.push_back(objectType);
	dc.push_back((uint8_t)((streamType << 2) | 1));
	Put24(dc, video ? 0x10000 : 0x400);  // bufferSizeDB
	Put32(dc, video ? 1000000 : 16000);  // maxBitrate
	Put32(dc, video ? 500000 : 16000);  // avgBitrate
	if (!dsi.empty()) {
		Append(dc, Descriptor(0x05, dsi));
	}

	Bytes esd;
	Put16(esd, esId);
	esd.push_back(0);  // no dependency, URL or OCR stream; priority 0
	Append(esd, Descriptor(0x04, dc));
	Append(esd, SlConfig(streamType != 0x01));
	return Descriptor(0x03, esd);
}

StreamGenerator::StreamGenerator(const Service &service, uint32_t firstFrame) : service_(service), frame_(firstFrame) {
	// The first audio frame that starts at or after the first picture.
	int64_t start = (int64_t)firstFrame * (90000 / VIDEO_FPS);
	audioFrame_ = (uint32_t)((start + AUDIO_FRAME_TICKS - 1) / AUDIO_FRAME_TICKS);
}

void TsMuxer::Packetize(uint16_t pid, const std::vector<uint8_t> &payload, bool pusi, int64_t pcr, std::vector<uint8_t> *out, bool randomAccess) {
	size_t pos = 0;
	bool first = true;
	while (pos < payload.size() || first) {
		uint8_t pkt[TS_PACKET_SIZE];
		pkt[0] = 0x47;
		pkt[1] = (uint8_t)(((first && pusi) ? 0x40 : 0) | (pid >> 8));
		pkt[2] = (uint8_t)pid;

		Bytes adaptation;
		if (first && (pcr >= 0 || randomAccess)) {
			adaptation.push_back((uint8_t)((randomAccess ? 0x40 : 0) | (pcr >= 0 ? 0x10 : 0)));  // random_access_indicator, PCR_flag
		}
		if (first && pcr >= 0) {
			uint64_t base = (uint64_t)pcr & 0x1FFFFFFFFULL;
			adaptation.push_back((uint8_t)(base >> 25));
			adaptation.push_back((uint8_t)(base >> 17));
			adaptation.push_back((uint8_t)(base >> 9));
			adaptation.push_back((uint8_t)(base >> 1));
			adaptation.push_back((uint8_t)(((base & 1) << 7) | 0x7E));
			adaptation.push_back(0);
		}
		size_t room = TS_PACKET_SIZE - 4 - (adaptation.empty() ? 0 : 1 + adaptation.size());
		size_t take = std::min(room, payload.size() - pos);
		if (take < room) {
			// Stuffing. An adaptation field of length 0 is a single byte.
			size_t stuff = room - take;
			if (adaptation.empty()) {
				stuff--;
				if (stuff > 0) {
					adaptation.push_back(0);
					stuff--;
				}
			}
			adaptation.insert(adaptation.end(), stuff, 0xFF);
		}
		bool hasAdaptation = !adaptation.empty() || take + 4 < TS_PACKET_SIZE;
		pkt[3] = (uint8_t)((hasAdaptation ? 0x30 : 0x10) | (cc_[pid] & 0xF));
		cc_[pid]++;
		size_t p = 4;
		if (hasAdaptation) {
			pkt[p++] = (uint8_t)adaptation.size();
			memcpy(pkt + p, adaptation.data(), adaptation.size());
			p += adaptation.size();
		}
		memcpy(pkt + p, payload.data() + pos, take);
		_dbg_assert_(p + take == TS_PACKET_SIZE);
		out->insert(out->end(), pkt, pkt + TS_PACKET_SIZE);
		pos += take;
		first = false;
	}
}

void TsMuxer::WriteSection(uint16_t pid, const std::vector<uint8_t> &section, std::vector<uint8_t> *out) {
	Bytes payload;
	payload.push_back(0);  // pointer_field
	Append(payload, section);
	// Stuffing after the section fills the last packet (ISO/IEC 13818-1 2.4.4), rather than an
	// adaptation field, which the 1seg app's demuxer doesn't expect on a table's PID.
	const size_t payloadPerPacket = TS_PACKET_SIZE - 4;
	payload.resize((payload.size() + payloadPerPacket - 1) / payloadPerPacket * payloadPerPacket, 0xFF);
	Packetize(pid, payload, true, -1, out);
}

Bytes PsiSection(uint8_t tableId, bool privateIndicator, uint16_t extension, const Bytes &body) {
	Bytes s;
	s.push_back(tableId);
	size_t length = 5 + body.size() + 4;
	Put16(s, (uint32_t)(0x8000 | (privateIndicator ? 0x4000 : 0) | 0x3000 | length));
	Put16(s, extension);
	s.push_back(0xC1);  // version 0, current
	s.push_back(0);  // section_number
	s.push_back(0);  // last_section_number
	Append(s, body);
	Put32(s, Crc32(s.data(), s.size()));
	return s;
}

// The SL packet header that starts an access unit: accessUnitStart, accessUnitEnd,
// randomAccessPoint, no DTS, CTS, then the 33-bit CTS.
static Bytes SlTimestampHeader(bool end, bool randomAccess, int64_t cts) {
	uint64_t header = 0;
	int bits = 0;
	auto put = [&](int n, uint64_t v) { header = (header << n) | (v & ((1ULL << n) - 1)); bits += n; };
	put(1, 1);
	put(1, end ? 1 : 0);
	put(1, randomAccess ? 1 : 0);
	put(1, 0);
	put(1, 1);
	put(33, (uint64_t)cts);
	put(40 - bits, 0);
	Bytes sl;
	for (int i = 4; i >= 0; i--) {
		sl.push_back((uint8_t)(header >> (i * 8)));
	}
	return sl;
}

// One SL packet in a PES packet with a PTS.
void StreamGenerator::WritePes(uint16_t pid, const std::vector<uint8_t> &sl, int64_t pts, int64_t pcr, std::vector<uint8_t> *out) {
	Bytes pes = { 0x00, 0x00, 0x01, 0xFA };
	size_t pesLength = 3 + 5 + sl.size();
	Put16(pes, (uint32_t)pesLength);
	pes.push_back(0x84);  // data_alignment_indicator
	pes.push_back(0x80);  // PTS only
	pes.push_back(5);
	pes.push_back((uint8_t)(0x21 | ((pts >> 29) & 0x0E)));
	Put16(pes, (uint32_t)(((pts >> 14) & 0xFFFE) | 1));
	Put16(pes, (uint32_t)(((pts << 1) & 0xFFFE) | 1));
	Append(pes, sl);
	mux_.Packetize(pid, pes, true, pcr, out);
}

void StreamGenerator::NextFrame(std::vector<uint8_t> *out) {
	bool idr = needIdr_ || frame_ % IDR_INTERVAL == 0;
	needIdr_ = false;
	int64_t pcr = (int64_t)frame_ * (90000 / VIDEO_FPS);
	int64_t pts = pcr + PTS_DELAY;

	if (idr) {
		// PAT.
		Bytes pat;
		Put16(pat, 1);  // program_number
		Put16(pat, 0xE000 | PID_PMT);
		mux_.WriteSection(PID_PAT, PsiSection(0x00, false, 1, pat), out);

		// PMT, with the IOD describing the object descriptor stream.
		Bytes iod;
		Put16(iod, (1 << 6) | 0x0F);  // ObjectDescriptorID 1, no URL, no inline profiles
		iod.push_back(0xFF);  // ODProfileLevelIndication
		iod.push_back(0xFF);  // sceneProfileLevelIndication
		iod.push_back(0xFF);  // audioProfileLevelIndication
		iod.push_back(0xFF);  // visualProfileLevelIndication
		iod.push_back(0xFF);  // graphicsProfileLevelIndication
		Append(iod, EsDescriptor(ES_ID_OD, 0x01, 0x01, {}, false));
		Bytes iodDesc;
		iodDesc.push_back(0x10);  // Scope_of_IOD_label
		iodDesc.push_back(0x01);  // IOD_label
		Append(iodDesc, Descriptor(0x02, iod));

		Bytes pmt;
		Put16(pmt, 0xE000 | PID_VIDEO);  // PCR_PID
		Bytes programInfo;
		programInfo.push_back(0x1D);  // IOD_descriptor
		programInfo.push_back((uint8_t)iodDesc.size());
		Append(programInfo, iodDesc);
		Put16(pmt, 0xF000 | (uint32_t)programInfo.size());
		Append(pmt, programInfo);
		struct { uint8_t type; uint16_t pid; uint16_t esId; } streams[] = {
			{ 0x13, PID_OD, ES_ID_OD },  // ISO/IEC 14496 sections
			{ 0x12, PID_VIDEO, ES_ID_VIDEO },  // ISO/IEC 14496 SL in PES
			{ 0x12, PID_AUDIO, ES_ID_AUDIO },
		};
		for (auto &st : streams) {
			pmt.push_back(st.type);
			Put16(pmt, 0xE000 | st.pid);
			Put16(pmt, 0xF000 | 4);
			pmt.push_back(0x1E);  // SL_descriptor
			pmt.push_back(2);
			Put16(pmt, st.esId);
		}
		mux_.WriteSection(PID_PMT, PsiSection(0x02, false, 1, pmt), out);

		// The object descriptor stream: an ObjectDescriptorUpdate with the video's ES_Descriptor,
		// whose decoder specific info is the AVCDecoderConfigurationRecord.
		Bytes avcc;
		const Bytes &sps = encoder_.Sps();
		const Bytes &pps = encoder_.Pps();
		avcc.push_back(1);
		avcc.push_back(sps[1]);
		avcc.push_back(sps[2]);
		avcc.push_back(sps[3]);
		avcc.push_back(0xFF);  // 4-byte NAL lengths
		avcc.push_back(0xE1);  // one SPS
		Put16(avcc, (uint32_t)sps.size());
		Append(avcc, sps);
		avcc.push_back(1);  // one PPS
		Put16(avcc, (uint32_t)pps.size());
		Append(avcc, pps);

		Bytes od;
		Put16(od, (OD_ID_VIDEO << 6) | 0x1F);  // ObjectDescriptorID, no URL
		Append(od, EsDescriptor(ES_ID_VIDEO, 0x21, 0x04, avcc, true));
		Bytes audioOd;
		Put16(audioOd, (OD_ID_AUDIO << 6) | 0x1F);
		Append(audioOd, EsDescriptor(ES_ID_AUDIO, 0x40, 0x05, Bytes(bsacConfig, bsacConfig + sizeof(bsacConfig)), false));
		Bytes ods = Descriptor(0x01, od);
		Append(ods, Descriptor(0x01, audioOd));
		Bytes odUpdate = Descriptor(0x01, ods);

		Bytes slPacket;
		slPacket.push_back(0xC0);  // accessUnitStartFlag, accessUnitEndFlag
		Append(slPacket, odUpdate);
		mux_.WriteSection(PID_OD, PsiSection(0x05, true, ES_ID_OD, slPacket), out);
	}

	DrawPicture(service_, frame_, &pic_);
	Bytes au;
	encoder_.Encode(pic_, idr, &au);
	// SL carries the NAL units with 4-byte lengths, as the avcC says, rather than start codes.
	uint32_t nalSize = (uint32_t)au.size() - 4;
	for (int i = 0; i < 4; i++) {
		au[i] = (uint8_t)(nalSize >> (24 - 8 * i));
	}

	// The access unit in SL packets, each in its own PES packet.
	const size_t maxChunk = 60000;
	for (size_t pos = 0; pos < au.size(); pos += maxChunk) {
		size_t chunk = std::min(maxChunk, au.size() - pos);
		bool start = pos == 0;
		bool end = pos + chunk == au.size();

		Bytes sl;
		if (start) {
			sl = SlTimestampHeader(end, idr, pts);
		} else {
			sl.push_back(end ? 0x40 : 0x00);
		}
		sl.insert(sl.end(), au.begin() + pos, au.begin() + pos + chunk);
		WritePes(PID_VIDEO, sl, pts, start ? pcr : -1, out);
	}

	// The audio frames that start before the next picture, one per SL packet.
	const Bytes silence = SilentBsacFrame();
	while ((int64_t)audioFrame_ * AUDIO_FRAME_TICKS < (int64_t)(frame_ + 1) * (90000 / VIDEO_FPS)) {
		int64_t audioPts = (int64_t)audioFrame_ * AUDIO_FRAME_TICKS + PTS_DELAY;
		Bytes sl = SlTimestampHeader(true, true, audioPts);
		Append(sl, silence);
		WritePes(PID_AUDIO, sl, audioPts, -1, out);
		audioFrame_++;
	}

	frame_++;
}

// Radio.

// The frequency of a note in Service::tune, or 0 for silence.
static double NoteFrequency(char note) {
	switch (note) {
	case 'g': return 196.00;
	case 'C': return 261.63;
	case 'D': return 293.66;
	case 'E': return 329.63;
	case 'F': return 349.23;
	case 'G': return 392.00;
	case 'A': return 440.00;
	default: return 0.0;
	}
}

// The CRC of an MPEG audio frame, over a string of bits.
static uint16_t MpegAudioCrc(const std::vector<bool> &bits) {
	uint16_t crc = 0xFFFF;
	for (bool bit : bits) {
		bool top = (crc & 0x8000) != 0;
		crc <<= 1;
		if (top != bit) {
			crc ^= 0x8005;
		}
	}
	return crc;
}

// Layer II (ISO/IEC 11172-3) codes 32 subbands 750 Hz wide, each sampled at 1500 Hz, so that a low
// note is just a sine wave in the samples of subband 0. No filter bank needed.
void BuildRadioFrame(const Service &service, uint32_t frame, std::vector<uint8_t> *out) {
	const int SAMPLES = 36;
	const double SAMPLE_RATE = 1500.0;
	const uint32_t FRAMES_PER_STEP = 8;
	const double STEP_SECONDS = FRAMES_PER_STEP * RADIO_FRAME_US / 1000000.0;

	// The note this frame is in, and how long it lasts.
	const char *tune = service.tune;
	const size_t length = strlen(tune);
	const size_t step = (frame / FRAMES_PER_STEP) % length;
	size_t first = step;
	while (first > 0 && tune[first] == '-') {
		first--;
	}
	size_t last = step + 1;
	while (last < length && tune[last] == '-') {
		last++;
	}
	const double freq = NoteFrequency(tune[first]);
	const double noteSeconds = (last - first) * STEP_SECONDS;
	const uint32_t frameInNote = (uint32_t)(step - first) * FRAMES_PER_STEP + frame % FRAMES_PER_STEP;

	// 12-bit codes. With half of the range or less in use, their top bits are 01 or 10, so the data
	// never contains FF FC, by which the app finds where frames start.
	const int CODE_BITS = 12;
	uint16_t codes[SAMPLES];
	for (int i = 0; i < SAMPLES; i++) {
		double t = (frameInNote * SAMPLES + i) / SAMPLE_RATE;
		// Fade in and out to avoid clicks, and die away like a plucked string.
		double envelope = std::min(std::min(t / 0.01, (noteSeconds - t) / 0.03), 1.0) * exp(-1.5 * t);
		double x = freq > 0.0 ? 0.4 * envelope * sin(2.0 * 3.14159265358979 * freq * t) : 0.0;
		// The quantizer of ISO/IEC 11172-3, then the top bit inverted.
		const double half = 1 << (CODE_BITS - 1);
		x = x * (2.0 * half - 1.0) / (2.0 * half) - 1.0 / (2.0 * half);
		codes[i] = (uint16_t)((int)floor(x * half) + (int)half);
	}

	// What the CRC covers, beyond the header: the bit allocation and scale factor selection. Only
	// subband 0 has any bits. The sizes are from table B.2a, the one for 48 kHz.
	BitWriter bw;
	std::vector<bool> crcBits;
	auto put = [&](int n, uint32_t v, bool crc) {
		for (int i = n - 1; i >= 0 && crc; i--) {
			crcBits.push_back((v >> i) & 1);
		}
		bw.U(n, v);
	};
	const uint32_t header = 0xA404;  // 192 kbit/s, 48 kHz, stereo, original
	for (int i = 15; i >= 0; i--) {
		crcBits.push_back((header >> i) & 1);
	}
	for (int sb = 0; sb < 27; sb++) {
		int bits = sb < 11 ? 4 : (sb < 23 ? 3 : 2);
		for (int ch = 0; ch < 2; ch++) {
			put(bits, sb == 0 ? CODE_BITS - 1 : 0, true);
		}
	}
	for (int ch = 0; ch < 2; ch++) {
		put(2, 2, true);  // one scale factor for the whole frame
	}
	for (int ch = 0; ch < 2; ch++) {
		put(6, 3, false);  // which is 1.0
	}
	for (int i = 0; i < SAMPLES; i += 3) {
		for (int ch = 0; ch < 2; ch++) {
			for (int j = 0; j < 3; j++) {
				put(CODE_BITS, codes[i + j], false);
			}
		}
	}
	bw.AlignZero();

	// The rest is padding. The last bytes are where DAB has the scale factor CRCs and the programme
	// associated data, of which zeros mean none.
	Bytes data = { 0xFF, 0xFC };  // syncword, MPEG-1, Layer II, with a CRC
	Put16(data, header);
	Put16(data, MpegAudioCrc(crcBits));
	Append(data, bw.Data());
	_dbg_assert_(data.size() <= RADIO_FRAME_BYTES);
	data.resize(RADIO_FRAME_BYTES, 0);
	Append(*out, data);
}

}  // namespace TDmb
