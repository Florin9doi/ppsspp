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

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

// A synthetic T-DMB broadcast for the emulated DMB tuner: the FIC a scan reads, per TV channel a
// transport stream carrying a generated test pattern, and per radio station MPEG audio of a
// generated tune. See docs/sceUsbDmb.md.
namespace TDmb {

struct Service {
	const char *label;
	uint16_t sid;
	uint8_t subChId;
	// Which test pattern the channel shows, and the number drawn on it.
	int pattern;
	int number;
	// Radio stations only: the tune it plays, over and over. One character per eighth note: a note
	// (g is below C, the rest go from C to A), '-' to hold the last one, or '.' for silence.
	const char *tune = nullptr;

	bool IsRadio() const { return tune != nullptr; }
};

struct Ensemble {
	uint32_t frequencyKHz;
	uint16_t eid;
	const char *label;
	const Service *services;
	int numServices;
};

const Ensemble *FindEnsemble(uint32_t frequencyKHz);
const Service *FindService(uint32_t frequencyKHz, int subChId);
const std::vector<Ensemble> &Ensembles();

// FIBs per FIC frame (without their CRC) for the DAB transmission mode (0 = mode I).
int FibsPerFrame(int mode);

// One FIC frame: FibsPerFrame(mode) FIBs of 30 bytes each.
void BuildFicFrame(const Ensemble &ensemble, int mode, uint32_t frameCount, std::vector<uint8_t> *out);

enum {
	VIDEO_WIDTH = 320,
	VIDEO_HEIGHT = 240,
	VIDEO_FPS = 15,
	// An IDR picture this often, so a receiver that tunes in gets a picture within a second.
	IDR_INTERVAL = 15,
};

// A 4:2:0 picture.
struct Picture {
	uint8_t y[VIDEO_WIDTH * VIDEO_HEIGHT];
	uint8_t cb[VIDEO_WIDTH * VIDEO_HEIGHT / 4];
	uint8_t cr[VIDEO_WIDTH * VIDEO_HEIGHT / 4];
};

// Draws frame n of a channel's test pattern.
void DrawPicture(const Service &service, uint32_t frame, Picture *pic);

// A minimal H.264 encoder for those pictures (baseline, CAVLC). Macroblocks that prediction alone
// reproduces exactly cost a few bits, the rest are I_PCM, and P frames skip what didn't change.
class H264Encoder {
public:
	// The parameter sets without start codes. The DMB app copies them with fixed sizes (9 and 5).
	const std::vector<uint8_t> &Sps() const { return sps_; }
	const std::vector<uint8_t> &Pps() const { return pps_; }

	// The DMB app wants level 1.3 and no VUI. 1seg is level 1.2, and broadcasts signal the frame rate.
	explicit H264Encoder(int levelIdc = 13, bool frameRateInfo = false);
	// One access unit: the slice NAL with a 4-byte start code.
	void Encode(const Picture &pic, bool idr, std::vector<uint8_t> *out);

private:
	std::vector<uint8_t> sps_;
	std::vector<uint8_t> pps_;
	Picture prev_{};
	uint32_t frameNum_ = 0;
	uint32_t idrId_ = 0;
};

// Transport stream packets, keeping each PID's continuity counter. The 1seg broadcast uses it too.
class TsMuxer {
public:
	// Splits a payload into 188-byte packets, the last one padded through its adaptation field. A PCR,
	// if not negative, and the random access indicator, if set, go in the first.
	void Packetize(uint16_t pid, const std::vector<uint8_t> &payload, bool pusi, int64_t pcr, std::vector<uint8_t> *out, bool randomAccess = false);
	// One section, after a pointer field, its last packet filled with 0xFF.
	void WriteSection(uint16_t pid, const std::vector<uint8_t> &section, std::vector<uint8_t> *out);

private:
	uint8_t cc_[0x2000]{};
};

// The CRC of MPEG-2 sections.
uint32_t Crc32(const uint8_t *data, size_t size);

// A section with the long syntax (ISO/IEC 13818-1), version 0, its CRC appended.
std::vector<uint8_t> PsiSection(uint8_t tableId, bool privateIndicator, uint16_t extension, const std::vector<uint8_t> &body);

// The transport stream of one channel: PAT, PMT with the MPEG-4 IOD, the object descriptor stream,
// and SL packetized H.264 and (silent) BSAC audio, as ETSI TS 102 428 has T-DMB carry them.
class StreamGenerator {
public:
	// Starts at any frame number, with an IDR picture and the tables.
	StreamGenerator(const Service &service, uint32_t firstFrame);
	uint32_t Frame() const { return frame_; }
	// Appends the next video frame's worth of 188-byte packets.
	void NextFrame(std::vector<uint8_t> *out);

private:
	void WritePes(uint16_t pid, const std::vector<uint8_t> &sl, int64_t pts, int64_t pcr, std::vector<uint8_t> *out);

	const Service &service_;
	H264Encoder encoder_;
	uint32_t frame_ = 0;
	uint32_t audioFrame_ = 0;
	bool needIdr_ = true;
	TsMuxer mux_;
	Picture pic_{};
};

enum {
	RADIO_BITRATE_KBPS = 192,
	// 1152 samples at 48 kHz.
	RADIO_FRAME_US = 24000,
	RADIO_FRAME_BYTES = RADIO_BITRATE_KBPS * RADIO_FRAME_US / 8000,
};

// One frame of a radio station, appended to out: DAB audio (ETSI EN 300 401), which is MPEG-1 Layer
// II at 48 kHz, with no programme associated data.
void BuildRadioFrame(const Service &service, uint32_t frame, std::vector<uint8_t> *out);

}  // namespace TDmb
