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

#include <cstdio>
#include <cstring>

#include "Core/HW/OneSeg.h"

namespace OneSeg {

typedef std::vector<uint8_t> Bytes;

enum : uint16_t {
	PID_PAT = 0x0000,
	PID_NIT = 0x0010,
	PID_SDT = 0x0011,
	PID_TOT = 0x0014,
	PID_BIT = 0x0024,
	// The EIT of the partial reception layer (1seg), the L-EIT.
	PID_LEIT = 0x0027,
	// 1seg PMTs are at 0x1FC8 plus the low three bits of the service ID (ARIB TR-B14). The app
	// looks for them there rather than in the PAT.
	PID_PMT_BASE = 0x1FC8,
	PID_VIDEO = 0x0181,
	PID_AUDIO = 0x0183,
	// Broadcasts carry the PCR on a PID of its own.
	PID_PCR = 0x01FF,
};

// 1024 samples at 24 kHz, in 90 kHz ticks.
static const int AUDIO_FRAME_TICKS = 3840;
static const int64_t PTS_DELAY = 45000;
// The PSI tables go out three times a second: a scan stays on a channel for about a second, and the
// app gives up on the EIT and the BIT after one.
static const uint32_t TABLE_INTERVAL_FRAMES = 5;

static void Put16(Bytes &b, uint32_t v) {
	b.push_back((uint8_t)(v >> 8));
	b.push_back((uint8_t)v);
}

static void Append(Bytes &b, const Bytes &more) {
	b.insert(b.end(), more.begin(), more.end());
}

static Bytes Descriptor(uint8_t tag, const Bytes &body) {
	Bytes d;
	d.push_back(tag);
	d.push_back((uint8_t)body.size());
	Append(d, body);
	return d;
}

// Text in the ARIB 8-bit code (STD-B24). LS1 puts the alphanumeric set G1 in GL, which covers ASCII.
static Bytes AribText(const char *text) {
	Bytes b;
	b.push_back(0x0E);
	b.insert(b.end(), text, text + strlen(text));
	return b;
}

// Terrestrial network IDs run from 0x7880 to 0x7FE8. A 1seg service ID has its type bits (8-7)
// set to 3, partial reception.
static const ChannelInfo channels[] = {
	{ 21, 0x7C01, 0x0381, 1 },
	{ 24, 0x7C02, 0x0581, 2 },
	{ 27, 0x7C03, 0x0781, 3 },
	{ 30, 0x7C04, 0x0981, 4 },
};

const ChannelInfo *FindChannel(int channel) {
	for (const ChannelInfo &info : channels) {
		if (info.channel == channel) {
			return &info;
		}
	}
	return nullptr;
}

uint64_t ChannelsOnAir() {
	uint64_t bits = 0;
	for (const ChannelInfo &info : channels) {
		bits |= 1ULL << (info.channel - 1);
	}
	return bits;
}

Bytes SilentAacFrame() {
	// The raw data block (ISO/IEC 14496-3): a CPE whose two channels have max_sfb 0, so no
	// spectral data, then END.
	Bytes raw;
	uint32_t acc = 0;
	int bits = 0;
	auto put = [&](int n, uint32_t v) {
		for (int i = n - 1; i >= 0; i--) {
			acc = (acc << 1) | ((v >> i) & 1);
			if (++bits == 8) {
				raw.push_back((uint8_t)acc);
				acc = 0;
				bits = 0;
			}
		}
	};
	put(3, 1);  // ID_CPE
	put(4, 0);  // element_instance_tag
	put(1, 0);  // common_window
	for (int ch = 0; ch < 2; ch++) {
		put(8, 100);  // global_gain
		put(1, 0);  // ics_reserved_bit
		put(2, 0);  // window_sequence: ONLY_LONG
		put(1, 0);  // window_shape
		put(6, 0);  // max_sfb
		put(1, 0);  // predictor_data_present
		put(1, 0);  // pulse_data_present
		put(1, 0);  // tns_data_present
		put(1, 0);  // gain_control_data_present
	}
	put(3, 7);  // ID_END
	if (bits) {
		put(8 - bits, 0);
	}

	const int length = 7 + (int)raw.size();
	Bytes f = {
		0xFF, 0xF9,  // syncword, MPEG-2 (the PSP skips MPEG-4 headers in a recording), layer 0, no CRC
		(uint8_t)((1 << 6) | (6 << 2)),  // AAC LC, 24 kHz, channel configuration's top bit 0
		(uint8_t)((2 << 6) | (length >> 11)),  // channel configuration 2 (stereo)
		(uint8_t)(length >> 3),
		(uint8_t)(((length & 7) << 5) | 0x1F),  // buffer fullness 0x7FF: variable rate
		0xFC,  // one raw data block
	};
	Append(f, raw);
	return f;
}

StreamGenerator::StreamGenerator(const ChannelInfo &info, int64_t startTime, int64_t clockStart) : info_(info), startTime_(startTime), clockStart_(clockStart), encoder_(12, true) {
	pattern_.label = "";
	pattern_.sid = info_.serviceId;
	pattern_.subChId = 0;
	pattern_.pattern = info_.remoteKey - 1;
	pattern_.number = info_.remoteKey;
}

// MJD and BCD time, the 40-bit format of the TOT (ARIB STD-B10), in JST.
static Bytes JstTime(int64_t unixTime) {
	int64_t t = unixTime + 9 * 3600;
	int64_t days = t / 86400;
	int secs = (int)(t % 86400);
	uint32_t mjd = (uint32_t)(days + 40587);
	auto bcd = [](int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); };
	Bytes b;
	Put16(b, mjd);
	b.push_back(bcd(secs / 3600));
	b.push_back(bcd(secs / 60 % 60));
	b.push_back(bcd(secs % 60));
	return b;
}

// A long-form section with the given section numbers (TDmb::PsiSection writes 0 and 0).
static Bytes NumberedSection(uint8_t tableId, uint16_t extension, const Bytes &body, uint8_t number, uint8_t last) {
	Bytes s = TDmb::PsiSection(tableId, true, extension, body);
	s[6] = number;
	s[7] = last;
	s.resize(s.size() - 4);
	uint32_t crc = TDmb::Crc32(s.data(), s.size());
	Put16(s, crc >> 16);
	Put16(s, crc);
	return s;
}

// The tables the app times out on when they're missing for a second: EIT present/following and the
// BIT (ARIB STD-B10). Without them it restarts the tuner every few seconds.
void StreamGenerator::WriteEitBit(Bytes *out) {
	const uint16_t tsid = info_.networkId;
	// One programme an hour, on the hour.
	const int64_t now = startTime_ + frame_ / TDmb::VIDEO_FPS;
	const int64_t hourStart = (now + 9 * 3600) / 3600 * 3600 - 9 * 3600;
	for (uint8_t section = 0; section < 2; section++) {
		const int64_t start = hourStart + section * 3600;
		Bytes eit;
		Put16(eit, tsid);
		Put16(eit, info_.networkId);  // original_network_id
		eit.push_back(1);  // segment_last_section_number
		eit.push_back(0x4E);  // last_table_id
		Put16(eit, (uint32_t)((start / 3600) & 0xFFFF));  // event_id
		Append(eit, JstTime(start));
		eit.push_back(0x01);  // duration 01:00:00, BCD
		eit.push_back(0x00);
		eit.push_back(0x00);
		Bytes shortEvent = { 'j', 'p', 'n' };
		char title[32];
		snprintf(title, sizeof(title), "Test pattern %d", info_.remoteKey);
		Bytes name = AribText(title);
		shortEvent.push_back((uint8_t)name.size());
		Append(shortEvent, name);
		shortEvent.push_back(0);  // no text
		Bytes descs = Descriptor(0x4D, shortEvent);  // short_event_descriptor
		const uint32_t running = section == 0 ? 4 : 1;  // running, not yet running
		Put16(eit, (running << 13) | (uint32_t)descs.size());
		Append(eit, descs);
		mux_.WriteSection(PID_LEIT, NumberedSection(0x4E, info_.serviceId, eit, section, 1), out);
	}

	// BIT: one broadcaster, no descriptors.
	Bytes bit;
	Put16(bit, 0xF000);  // broadcast_view_propriety, no first descriptors
	bit.push_back(1);  // broadcaster_id
	Put16(bit, 0xF000);
	mux_.WriteSection(PID_BIT, TDmb::PsiSection(0xC4, true, info_.networkId, bit), out);
}

void StreamGenerator::WriteTables(Bytes *out) {
	const uint16_t tsid = info_.networkId;
	char name[32];
	snprintf(name, sizeof(name), "PPSSPP 1seg %d", info_.remoteKey);

	Bytes pat;
	Put16(pat, 0);  // program_number 0: the NIT
	Put16(pat, 0xE000 | PID_NIT);
	Put16(pat, info_.serviceId);
	const uint16_t pmtPid = PID_PMT_BASE + (info_.serviceId & 7);
	Put16(pat, 0xE000 | pmtPid);
	mux_.WriteSection(PID_PAT, TDmb::PsiSection(0x00, false, tsid, pat), out);

	Bytes pmt;
	Put16(pmt, 0xE000 | PID_PCR);
	Put16(pmt, 0xF000);  // no program descriptors
	struct { uint8_t type; uint16_t pid; uint8_t componentTag; } streams[] = {
		{ 0x1B, PID_VIDEO, 0x81 },  // H.264
		{ 0x0F, PID_AUDIO, 0x83 },  // AAC with ADTS
	};
	for (auto &st : streams) {
		pmt.push_back(st.type);
		Put16(pmt, 0xE000 | st.pid);
		Bytes desc = Descriptor(0x52, { st.componentTag });  // stream_identifier_descriptor
		Put16(pmt, 0xF000 | (uint32_t)desc.size());
		Append(pmt, desc);
	}
	mux_.WriteSection(pmtPid, TDmb::PsiSection(0x02, false, info_.serviceId, pmt), out);

	// NIT: the network, and for its one TS the service list, the 1seg service, the frequency.
	Bytes networkDescs = Descriptor(0x40, AribText("PPSSPP"));  // network_name_descriptor
	Bytes tsDescs;
	Bytes tsInfo;
	tsInfo.push_back((uint8_t)info_.remoteKey);
	Bytes tsName = AribText(name);
	tsInfo.push_back((uint8_t)(tsName.size() << 2));  // length_of_ts_name, transmission_type_count 0
	Append(tsInfo, tsName);
	Append(tsDescs, Descriptor(0xCD, tsInfo));  // ts_information_descriptor
	Bytes serviceList;
	Put16(serviceList, info_.serviceId);
	serviceList.push_back(0xC0);  // data service, which 1seg services are
	Append(tsDescs, Descriptor(0x41, serviceList));
	Bytes partial;
	Put16(partial, info_.serviceId);
	Append(tsDescs, Descriptor(0xFB, partial));  // partial_reception_descriptor
	Bytes delivery;
	Put16(delivery, (0 << 4) | (1 << 2) | 2);  // area code 0, guard interval 1/8, mode 3
	Put16(delivery, (uint32_t)((473 + 6 * (info_.channel - MIN_CHANNEL)) * 7 + 1));  // 1/7 MHz units
	Append(tsDescs, Descriptor(0xFA, delivery));  // terrestrial_delivery_system_descriptor

	Bytes nit;
	Put16(nit, 0xF000 | (uint32_t)networkDescs.size());
	Append(nit, networkDescs);
	Bytes tsLoop;
	Put16(tsLoop, tsid);
	Put16(tsLoop, info_.networkId);
	Put16(tsLoop, 0xF000 | (uint32_t)tsDescs.size());
	Append(tsLoop, tsDescs);
	Put16(nit, 0xF000 | (uint32_t)tsLoop.size());
	Append(nit, tsLoop);
	mux_.WriteSection(PID_NIT, TDmb::PsiSection(0x40, true, info_.networkId, nit), out);

	// SDT: the service's name.
	Bytes service;
	service.push_back(0xC0);
	Bytes provider = AribText("PPSSPP");
	service.push_back((uint8_t)provider.size());
	Append(service, provider);
	Bytes serviceName = AribText(name);
	service.push_back((uint8_t)serviceName.size());
	Append(service, serviceName);
	Bytes serviceDescs = Descriptor(0x48, service);
	Bytes sdt;
	Put16(sdt, info_.networkId);  // original_network_id
	sdt.push_back(0xFF);
	Put16(sdt, info_.serviceId);
	sdt.push_back(0xFD);  // EIT present/following, no schedule
	Put16(sdt, (4 << 13) | (uint32_t)serviceDescs.size());  // running, not scrambled
	Append(sdt, serviceDescs);
	mux_.WriteSection(PID_SDT, TDmb::PsiSection(0x42, true, tsid, sdt), out);

	// TOT, the broadcast's clock. A short section, but with a CRC.
	Bytes tot = { 0x73, 0, 0 };
	Append(tot, JstTime(startTime_ + frame_ / TDmb::VIDEO_FPS));
	Put16(tot, 0xF000);  // no descriptors
	uint16_t length = (uint16_t)(tot.size() - 3 + 4);
	tot[1] = (uint8_t)(0x30 | (length >> 8));
	tot[2] = (uint8_t)length;
	uint32_t crc = TDmb::Crc32(tot.data(), tot.size());
	Put16(tot, crc >> 16);
	Put16(tot, crc);
	mux_.WriteSection(PID_TOT, tot, out);
}

void StreamGenerator::WritePcr(int64_t pcr, Bytes *out) {
	// Only an adaptation field: the continuity counter doesn't advance.
	uint8_t pkt[188];
	memset(pkt, 0xFF, sizeof(pkt));
	pkt[0] = 0x47;
	pkt[1] = (uint8_t)(PID_PCR >> 8);
	pkt[2] = (uint8_t)PID_PCR;
	pkt[3] = 0x20;
	pkt[4] = 183;
	pkt[5] = 0x10;  // PCR_flag
	uint64_t base = (uint64_t)pcr & 0x1FFFFFFFFULL;
	pkt[6] = (uint8_t)(base >> 25);
	pkt[7] = (uint8_t)(base >> 17);
	pkt[8] = (uint8_t)(base >> 9);
	pkt[9] = (uint8_t)(base >> 1);
	pkt[10] = (uint8_t)(((base & 1) << 7) | 0x7E);
	pkt[11] = 0;
	out->insert(out->end(), pkt, pkt + sizeof(pkt));
}

void StreamGenerator::WritePes(uint16_t pid, uint8_t streamId, const Bytes &data, int64_t pts, bool randomAccess, Bytes *out) {
	Bytes pes = { 0x00, 0x00, 0x01, streamId };
	size_t pesLength = 3 + 5 + data.size();
	// Video PES packets may leave the length 0, unbounded.
	Put16(pes, pesLength <= 0xFFFF ? (uint32_t)pesLength : 0);
	pes.push_back(0x84);  // data_alignment_indicator
	pes.push_back(0x80);  // PTS only
	pes.push_back(5);
	pes.push_back((uint8_t)(0x21 | ((pts >> 29) & 0x0E)));
	Put16(pes, (uint32_t)(((pts >> 14) & 0xFFFE) | 1));
	Put16(pes, (uint32_t)(((pts << 1) & 0xFFFE) | 1));
	Append(pes, data);
	mux_.Packetize(pid, pes, true, -1, out, randomAccess);
}

void StreamGenerator::NextFrame(Bytes *out) {
	bool idr = frame_ % TDmb::IDR_INTERVAL == 0;
	int64_t pcr = clockStart_ + (int64_t)frame_ * (90000 / TDmb::VIDEO_FPS);
	int64_t pts = pcr + PTS_DELAY;

	if (frame_ % TABLE_INTERVAL_FRAMES == 0) {
		WriteTables(out);
		WriteEitBit(out);
	}

	// An access unit delimiter, the parameter sets before an IDR picture, and the picture.
	static const uint8_t startCode[4] = { 0, 0, 0, 1 };
	Bytes au(startCode, startCode + 4);
	au.push_back(0x09);
	au.push_back(idr ? 0x10 : 0x30);  // primary_pic_type: I, or I and P
	if (idr) {
		au.insert(au.end(), startCode, startCode + 4);
		Append(au, encoder_.Sps());
		au.insert(au.end(), startCode, startCode + 4);
		Append(au, encoder_.Pps());
	}
	TDmb::DrawPicture(pattern_, frame_, &pic_);
	encoder_.Encode(pic_, idr, &au);
	WritePcr(pcr, out);
	WritePes(PID_VIDEO, 0xE0, au, pts, idr, out);

	// The audio frames that start before the next picture.
	const Bytes silence = SilentAacFrame();
	while ((int64_t)audioFrame_ * AUDIO_FRAME_TICKS < (int64_t)(frame_ + 1) * (90000 / TDmb::VIDEO_FPS)) {
		WritePes(PID_AUDIO, 0xC0, silence, clockStart_ + (int64_t)audioFrame_ * AUDIO_FRAME_TICKS + PTS_DELAY, true, out);
		audioFrame_++;
	}

	frame_++;
}

}  // namespace OneSeg
