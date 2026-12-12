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

#include <cstdint>
#include <vector>

#include "Core/HW/TDmb.h"

// A synthetic ISDB-T 1seg broadcast for the emulated 1seg tuner: a few UHF channels on air, each
// with one service showing a generated test pattern. See docs/sceUsb1Seg.md.
namespace OneSeg {

enum {
	MIN_CHANNEL = 13,
	MAX_CHANNEL = 62,
};

struct ChannelInfo {
	// The physical UHF channel.
	int channel;
	uint16_t networkId;
	uint16_t serviceId;
	// The remote control button the service is on (ARIB TR-B14), 1 to 12. Also the test pattern
	// and the number shown on it.
	int remoteKey;
	const char *name;
	// Whether the service also carries a data broadcast (a BML page in a data carousel).
	bool dataBroadcast;
	// Whether the service has subtitles (ARIB STD-B24 captions).
	bool subtitles;
	// Whether the audio is dual mono: two languages, one per channel, which the app lets the user
	// choose between.
	bool dualAudio;
};

// The channel's broadcast, or null if nothing is on air there.
const ChannelInfo *FindChannel(int channel);
// The channels on air, as sceUsb1SegScanCh reports them: bit (channel - 1) set for each.
uint64_t ChannelsOnAir();

// One AAC-LC frame with its ADTS header: 24 kHz, 1024 samples, stereo or dual mono. Each channel
// is silent (bin 0) or a steady tone made of the one spectral line at that bin.
std::vector<uint8_t> AacFrame(int leftBin, int rightBin, bool dualMono);

// The transport stream of one channel: PAT, NIT, SDT, TOT, the 1seg PMT, H.264 video and AAC audio
// in PES, as ARIB STD-B10 and TR-B14 lay them out, and on some channels a data carousel with a BML
// page (ARIB STD-B24).
class StreamGenerator {
public:
	// startTime is the time the first frame is shown at, in seconds since 1970 (UTC). clockStart is
	// the PCR of the first frame (90 kHz): a broadcast's clock runs on while nobody is tuned in, so
	// tuning in again must not take it back.
	StreamGenerator(const ChannelInfo &info, int64_t startTime, int64_t clockStart);
	uint32_t Frame() const { return frame_; }
	// Appends the next video frame's worth of 188-byte packets.
	void NextFrame(std::vector<uint8_t> *out);

private:
	void WriteTables(std::vector<uint8_t> *out);
	void WriteEitBit(std::vector<uint8_t> *out);
	void WriteCarousel(std::vector<uint8_t> *out);
	void WriteSubtitles(int64_t pts, std::vector<uint8_t> *out);
	void WritePes(uint16_t pid, uint8_t streamId, const std::vector<uint8_t> &data, int64_t pts, bool randomAccess, std::vector<uint8_t> *out);
	void WritePcr(int64_t pcr, std::vector<uint8_t> *out);

	ChannelInfo info_;
	TDmb::Service pattern_;
	int64_t startTime_;
	int64_t clockStart_;
	TDmb::H264Encoder encoder_;
	TDmb::TsMuxer mux_;
	TDmb::Picture pic_{};
	uint32_t frame_ = 0;
	uint32_t audioFrame_ = 0;
};

}  // namespace OneSeg
