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
#include <cstdio>
#include <cstring>
#include <string>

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
	// The data carousel of the data broadcast.
	PID_DATA = 0x0187,
	PID_SUBTITLES = 0x0185,
	// Broadcasts carry the PCR on a PID of its own.
	PID_PCR = 0x01FF,
};

// 1024 samples at 24 kHz, in 90 kHz ticks.
static const int AUDIO_FRAME_TICKS = 3840;
static const int64_t PTS_DELAY = 45000;
// The global gain of a channel with a tone: its one line is then 2^((TONE_GAIN - 100) / 4), and the
// tone's peak 1/1024 of that, 4096 or an eighth of full scale.
static const int TONE_GAIN = 188;
// The PSI tables go out three times a second: a scan stays on a channel for about a second, and the
// app gives up on the EIT and the BIT after one.
static const uint32_t TABLE_INTERVAL_FRAMES = 5;

// The data broadcast's entry component. The app starts at arib-dc://-1.-1.-1/80/0000/startup.bml:
// this component, module 0, the resource startup.bml.
static const uint8_t DATA_COMPONENT_TAG = 0x80;
// The most a DDB section's block can hold: 4096 bytes less the section's and the message's headers
// and the CRC.
static const uint16_t DDB_BLOCK_SIZE = 4066;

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
	{ 21, 0x7C01, 0x0381, 1, "TV 1", false, false, false },
	{ 24, 0x7C02, 0x0581, 2, "TV 2 (audio)", false, false, true },
	{ 27, 0x7C03, 0x0781, 3, "TV 3 (captions)", false, true, false },
	{ 30, 0x7C04, 0x0981, 4, "TV 4 (data)", true, false, false },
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

// Where the scalefactor bands of a long window start at 24 kHz (ISO/IEC 14496-3), up to bin 108.
static const int SWB_OFFSETS_24K[] = { 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 52, 60, 68, 76, 84, 92, 100, 108 };

Bytes AacFrame(int leftBin, int rightBin, bool dualMono) {
	// The raw data block (ISO/IEC 14496-3): a CPE, or for dual mono a PCE and two SCEs, then END.
	// A channel with no tone has max_sfb 0, so no spectral data. One with a tone has a single line:
	// bin k sounds at (k + 0.5) * 24000 / 2048 Hz, and the same value in every frame overlaps into a
	// steady tone.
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
	auto putIcs = [&](int bin) {
		int sfb = 0;
		while (bin != 0 && SWB_OFFSETS_24K[sfb + 1] <= bin) {
			sfb++;
		}
		put(8, bin != 0 ? TONE_GAIN : 100);  // global_gain
		put(1, 0);  // ics_reserved_bit
		put(2, 0);  // window_sequence: ONLY_LONG
		put(1, 0);  // window_shape
		put(6, bin != 0 ? sfb + 1 : 0);  // max_sfb
		put(1, 0);  // predictor_data_present
		if (bin != 0) {
			// Sections: codebook 0 (all zero) up to the tone's band, then codebook 1 for it.
			if (sfb > 0) {
				put(4, 0);
				put(5, sfb);
			}
			put(4, 1);
			put(5, 1);
			put(1, 0);  // its scalefactor: the global gain (a difference of 0)
		}
		put(1, 0);  // pulse_data_present
		put(1, 0);  // tns_data_present
		put(1, 0);  // gain_control_data_present
		if (bin != 0) {
			// Codebook 1 codes four values at a time, each -1, 0 or 1: 0 for four zeros, and these for
			// a single 1 in each place.
			static const uint8_t oneAt[4] = { 0x10, 0x13, 0x16, 0x14 };
			for (int i = SWB_OFFSETS_24K[sfb]; i < SWB_OFFSETS_24K[sfb + 1]; i += 4) {
				if (bin >= i && bin < i + 4) {
					put(5, oneAt[bin - i]);
				} else {
					put(1, 0);
				}
			}
		}
	};
	if (dualMono) {
		// Dual mono as ARIB STD-B32 has it: channel configuration 0, and a PCE in every frame with
		// two single channel elements at the front.
		put(3, 5);  // ID_PCE
		put(4, 0);  // element_instance_tag
		put(2, 1);  // object_type: AAC LC
		put(4, 6);  // sampling_frequency_index: 24 kHz
		put(4, 2);  // num_front_channel_elements
		put(4, 0);  // num_side_channel_elements
		put(4, 0);  // num_back_channel_elements
		put(2, 0);  // num_lfe_channel_elements
		put(3, 0);  // num_assoc_data_elements
		put(4, 0);  // num_valid_cc_elements
		put(3, 0);  // no mono, stereo or matrix mixdown
		for (int tag = 0; tag < 2; tag++) {
			put(1, 0);  // front_element_is_cpe
			put(4, tag);  // front_element_tag_select
		}
		if (bits) {
			put(8 - bits, 0);  // byte_alignment
		}
		put(8, 0);  // comment_field_bytes
		for (int tag = 0; tag < 2; tag++) {
			put(3, 0);  // ID_SCE
			put(4, tag);  // element_instance_tag
			putIcs(tag == 0 ? leftBin : rightBin);
		}
	} else {
		put(3, 1);  // ID_CPE
		put(4, 0);  // element_instance_tag
		put(1, 0);  // common_window
		putIcs(leftBin);
		putIcs(rightBin);
	}
	put(3, 7);  // ID_END
	if (bits) {
		put(8 - bits, 0);
	}

	const int length = 7 + (int)raw.size();
	const int channelConfig = dualMono ? 0 : 2;
	Bytes f = {
		0xFF, 0xF9,  // syncword, MPEG-2 (the PSP skips MPEG-4 headers in a recording), layer 0, no CRC
		(uint8_t)((1 << 6) | (6 << 2) | (channelConfig >> 2)),  // AAC LC, 24 kHz
		(uint8_t)(((channelConfig & 3) << 6) | (length >> 11)),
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
static Bytes NumberedSection(uint8_t tableId, uint16_t extension, const Bytes &body, uint8_t number, uint8_t last, bool privateIndicator = true) {
	Bytes s = TDmb::PsiSection(tableId, privateIndicator, extension, body);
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
	const char *name = info_.name;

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
	// The data_component_descriptor of the data broadcast (ARIB STD-B10): data_component_id 0x000D,
	// BML for 1seg (profile C), and its additional_arib_bxml_info.
	Bytes dataComponent;
	Put16(dataComponent, 0x000D);
	// transmission_format 0 (data carousel), entry_point_flag, auto_start_flag, document_resolution
	// 0 (the browser's default).
	dataComponent.push_back(0x30);
	// No XML, default_version_flag 0, reserved. The app only takes the data broadcast if the BML
	// version follows and is 12 (oneseg_sdk, the function that collects the PMT's data components).
	dataComponent.push_back(0x0F);
	Put16(dataComponent, 12);  // bml_major_version
	Put16(dataComponent, 0);  // bml_minor_version
	// additional_arib_carousel_info: data_event_id 0, no event section, nothing on demand, nothing
	// to store.
	dataComponent.push_back(0x07);
	dataComponent.push_back(0x1F);
	struct { uint8_t type; uint16_t pid; uint8_t componentTag; } streams[] = {
		{ 0x1B, PID_VIDEO, 0x81 },  // H.264
		{ 0x0F, PID_AUDIO, 0x83 },  // AAC with ADTS
		{ 0x0D, PID_DATA, DATA_COMPONENT_TAG },  // DSM-CC sections: the data carousel
		{ 0x06, PID_SUBTITLES, 0x87 },  // PES private data: subtitles
	};
	for (auto &st : streams) {
		if ((st.pid == PID_DATA && !info_.dataBroadcast) || (st.pid == PID_SUBTITLES && !info_.subtitles)) {
			continue;
		}
		pmt.push_back(st.type);
		Put16(pmt, 0xE000 | st.pid);
		Bytes desc = Descriptor(0x52, { st.componentTag });  // stream_identifier_descriptor
		if (st.pid == PID_DATA) {
			Append(desc, Descriptor(0xFD, dataComponent));
		} else if (st.pid == PID_SUBTITLES) {
			// data_component_id 0x0012 (captions), and additional_arib_caption_info: DMF 0 (shown
			// as soon as received), reserved, timing 01 (synchronised with the PTS).
			Append(desc, Descriptor(0xFD, { 0x00, 0x12, 0x0D }));
		}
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

// The page the data broadcast shows, in Shift_JIS (only ASCII here). The browser lays out a 240x480
// page, like the app's own waiting document, and breaks lines anywhere, so each line is a paragraph
// of its own.
static const char *const startupBml =
	"<?xml version=\"1.0\" encoding=\"Shift_JIS\"?>\n"
	"<!DOCTYPE html PUBLIC \"-//ARIB//DTD XHTML BML 12.0//JA\" \"http://www.arib.or.jp/B24/DTD/bml_12_0.dtd\">\n"
	"<?bml bml-version=\"12.0\"?>\n"
	"<html>\n"
	"<head>\n"
	"<title>PPSSPP data broadcast</title>\n"
	"</head>\n"
	"<body style=\"background-color:#000080\">\n"
	"<div style=\"left:0px;top:0px;width:240px;height:480px;background-color:#000080\">\n"
	"<p style=\"left:8px;top:8px;width:224px;height:24px;color:#ffff00;font-size:20px\">PPSSPP Tv 4 data</p>\n"
	"<p style=\"left:8px;top:48px;width:224px;height:20px;color:#ffffff;font-size:16px\">This page comes from</p>\n"
	"<p style=\"left:8px;top:72px;width:224px;height:20px;color:#ffffff;font-size:16px\">the data broadcast</p>\n"
	"<p style=\"left:8px;top:96px;width:224px;height:20px;color:#ffffff;font-size:16px\">of channel 4.</p>\n"
	"<p style=\"left:8px;top:144px;width:224px;height:20px;color:#ffffff;font-size:16px\">Press R to close it.</p>\n"
	"</div>\n"
	"</body>\n"
	"</html>\n";

// Module 0 of the carousel. The app takes a module without a type_descriptor as a MIME multipart
// entity (ARIB STD-B24), whose first part must be an application/X-arib-resourceList. That lists
// each resource: its name, and where its body starts in the module and how long it is.
static Bytes DataModule() {
	struct Resource { const char *name; const char *type; const char *body; };
	const Resource resources[] = {
		{ "startup.bml", "text/X-arib-bml; charset=\"Shift_JIS\"", startupBml },
	};
	const int count = (int)(sizeof(resources) / sizeof(resources[0]));
	const std::string boundary = "PPSSPP-module-boundary";

	// The parts after the list, with their offsets from the start of the first of them.
	std::string parts;
	std::vector<size_t> headerStart, bodyStart, bodySize;
	for (const Resource &r : resources) {
		parts += "--" + boundary + "\r\n";
		headerStart.push_back(parts.size());
		parts += std::string("Content-Type: ") + r.type + "\r\n";
		parts += std::string("Content-Location: ") + r.name + "\r\n\r\n";
		bodyStart.push_back(parts.size());
		bodySize.push_back(strlen(r.body));
		parts += r.body;
		parts += "\r\n";
	}
	parts += "--" + boundary + "--\r\n";

	const std::string head = "Content-Type: multipart/mixed; boundary=\"" + boundary + "\"\r\n\r\n";
	size_t listSize = 1;
	for (const Resource &r : resources) {
		listSize += 14 + strlen(r.name);
	}
	const std::string listHeader = "--" + boundary + "\r\n"
		"Content-Type: application/X-arib-resourceList\r\n"
		"Content-Length: " + std::to_string(listSize) + "\r\n\r\n";
	const size_t partsStart = head.size() + listHeader.size() + listSize + 2;

	// Each entry: its length, the offset of the part's headers, their length less 2 (the app
	// takes the body to start at the sum plus 2), the body's size, 16 bits the app ignores, and
	// the name.
	Bytes list;
	list.push_back((uint8_t)count);
	for (int i = 0; i < count; i++) {
		const size_t nameLength = strlen(resources[i].name);
		list.push_back((uint8_t)(13 + nameLength));
		const uint32_t offset = (uint32_t)(partsStart + headerStart[i]);
		Put16(list, offset >> 16);
		Put16(list, offset);
		Put16(list, (uint32_t)(bodyStart[i] - headerStart[i] - 2));
		Put16(list, (uint32_t)(bodySize[i] >> 16));
		Put16(list, (uint32_t)bodySize[i]);
		Put16(list, 0);
		list.push_back((uint8_t)nameLength);
		list.insert(list.end(), resources[i].name, resources[i].name + nameLength);
	}

	Bytes module(head.begin(), head.end());
	module.insert(module.end(), listHeader.begin(), listHeader.end());
	Append(module, list);
	module.push_back('\r');
	module.push_back('\n');
	module.insert(module.end(), parts.begin(), parts.end());
	return module;
}

// The DSM-CC message header of a DII or DDB (ISO/IEC 13818-6): protocol 0x11, type 0x03 (download),
// the message ID, the transaction or download ID, no adaptation, the length of what follows.
static void DsmccHeader(Bytes &b, uint16_t messageId, uint32_t id, size_t length) {
	b.push_back(0x11);
	b.push_back(0x03);
	Put16(b, messageId);
	Put16(b, id >> 16);
	Put16(b, id);
	b.push_back(0xFF);
	b.push_back(0);
	Put16(b, (uint32_t)length);
}

// The data carousel (ARIB STD-B24 volume 3): a DII announcing module 0, and the module's blocks in
// DDBs.
void StreamGenerator::WriteCarousel(Bytes *out) {
	static const Bytes module = DataModule();
	const uint32_t transactionId = 0x80000002;
	// The top 4 bits are the data_event_id, 0 as in the PMT.
	const uint32_t downloadId = 0x00000001;
	const uint8_t moduleVersion = 0;
	const int blocks = (int)((module.size() + DDB_BLOCK_SIZE - 1) / DDB_BLOCK_SIZE);

	Bytes dii;
	Put16(dii, downloadId >> 16);
	Put16(dii, downloadId);
	Put16(dii, DDB_BLOCK_SIZE);
	dii.push_back(0);  // windowSize
	dii.push_back(0);  // ackPeriod
	Put16(dii, 0);  // tCDownloadWindow
	Put16(dii, 0);
	Put16(dii, 0);  // tCDownloadScenario
	Put16(dii, 0);
	// compatibilityDescriptor: its length, and a descriptorCount of 0. The app always skips both,
	// so the count can't be left out.
	Put16(dii, 2);
	Put16(dii, 0);
	Put16(dii, 1);  // numberOfModules
	Put16(dii, 0);  // moduleId
	Put16(dii, (uint32_t)(module.size() >> 16));
	Put16(dii, (uint32_t)module.size());
	dii.push_back(moduleVersion);
	dii.push_back(0);  // no moduleInfo: no type_descriptor, so a multipart entity
	Put16(dii, 0);  // no privateData
	Bytes diiMessage;
	DsmccHeader(diiMessage, 0x1002, transactionId, dii.size());
	Append(diiMessage, dii);
	mux_.WriteSection(PID_DATA, TDmb::PsiSection(0x3B, false, transactionId & 0xFFFF, diiMessage), out);

	for (int block = 0; block < blocks; block++) {
		const size_t start = (size_t)block * DDB_BLOCK_SIZE;
		const size_t size = std::min((size_t)DDB_BLOCK_SIZE, module.size() - start);
		Bytes ddb;
		Put16(ddb, 0);  // moduleId
		ddb.push_back(moduleVersion);
		ddb.push_back(0xFF);
		Put16(ddb, (uint32_t)block);
		ddb.insert(ddb.end(), module.begin() + start, module.begin() + start + size);
		Bytes ddbMessage;
		DsmccHeader(ddbMessage, 0x1003, downloadId, ddb.size());
		Append(ddbMessage, ddb);
		// The table_id_extension is the module ID, the version the module's, and the section
		// numbers the block's.
		mux_.WriteSection(PID_DATA, NumberedSection(0x3C, 0, ddbMessage, (uint8_t)block, (uint8_t)(blocks - 1), false), out);
	}
}

// CRC-16-CCITT, as data groups carry it (ARIB STD-B24): polynomial 0x1021, starting at 0.
static uint16_t Crc16(const uint8_t *data, size_t size) {
	uint16_t crc = 0;
	for (size_t i = 0; i < size; i++) {
		crc ^= (uint16_t)(data[i] << 8);
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
		}
	}
	return crc;
}

// A data group (ARIB STD-B24 volume 1 part 3): its ID and version, no links, the data, the CRC.
static Bytes DataGroup(uint8_t id, const Bytes &data) {
	Bytes g;
	g.push_back((uint8_t)(id << 2));  // data_group_version 0
	g.push_back(0);  // data_group_link_number
	g.push_back(0);  // last_data_group_link_number
	Put16(g, (uint32_t)data.size());
	Append(g, data);
	Put16(g, Crc16(g.data(), g.size()));
	return g;
}

// The subtitles: once a second, the caption management data (one language, Japanese) and the
// current statement, a line that changes every 5 seconds. A new statement goes out in the other
// group set (A, IDs 0x00 to 0x08, or B, 0x20 to 0x28), which is how a receiver tells it from a
// repeat.
void StreamGenerator::WriteSubtitles(int64_t pts, Bytes *out) {
	const uint32_t seconds = frame_ / TDmb::VIDEO_FPS;
	const uint32_t line = seconds / 5;
	const uint8_t groupSet = (line & 1) ? 0x20 : 0x00;

	Bytes management;
	management.push_back(0x3F);  // TMD 00 (free), reserved
	management.push_back(1);  // num_languages
	management.push_back(0x10);  // language_tag 0, reserved, DMF 0000
	management.push_back('j');
	management.push_back('p');
	management.push_back('n');
	management.push_back(0x00);  // Format, TCS 00 (8-bit code), rollup_mode 0
	management.push_back(0);  // no data units
	management.push_back(0);
	management.push_back(0);

	// The text, in the ARIB 8-bit code: CS clears the screen, then full-width characters from the
	// Kanji set (JIS X 0208) in GR, that is with the top bit set and the line's number. The app's
	// decoder takes any two bytes from 0xA1 up as one such character (oneseg_sdk, the statement
	// body decoder). A line holds about 16 characters.
	Bytes unit = {
		0x0C,       // CS: clear screen
		0xA3, 0xC3, // Ｃ
		0xA3, 0xC1, // Ａ
		0xA3, 0xD0, // Ｐ
		0xA3, 0xD4, // Ｔ
		0xA3, 0xC9, // Ｉ
        0x83,       // YLF: yellow foreground
		0xA3, 0xCF, // Ｏ
		0xA3, 0xCE, // Ｎ
        0x87,       // WHF: white foreground
		0xA1, 0xDD  // －
	};
	char number[16];
	snprintf(number, sizeof(number), "%u", line + 1);
	for (const char *c = number; *c; c++) {
		// Row 3 has the digits at their ASCII positions.
		unit.push_back(0xA3);
		unit.push_back((uint8_t)(*c | 0x80));
	}
	Bytes statement;
	statement.push_back(0x3F);  // TMD 00, reserved
	const uint32_t loopLength = 5 + (uint32_t)unit.size();
	statement.push_back((uint8_t)(loopLength >> 16));
	Put16(statement, loopLength);
	statement.push_back(0x1F);  // unit_separator
	statement.push_back(0x20);  // data_unit_parameter: statement body
	statement.push_back((uint8_t)(unit.size() >> 16));
	Put16(statement, (uint32_t)unit.size());
	Append(statement, unit);

	for (const Bytes &group : { DataGroup(groupSet, management), DataGroup(groupSet + 1, statement) }) {
		// A synchronised PES data packet: data_identifier 0x80, private_stream_id 0xFF, no header.
		Bytes data = { 0x80, 0xFF, 0xF0 };
		Append(data, group);
		WritePes(PID_SUBTITLES, 0xBD, data, pts, false, out);
	}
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
		if (info_.dataBroadcast) {
			WriteCarousel(out);
		}
	}
	if (info_.subtitles && frame_ % TDmb::VIDEO_FPS == 0) {
		WriteSubtitles(pts, out);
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
	// Silence, or with dual mono a low tone as the main sound (left) and a high one as the second
	// (right).
	const Bytes audio = info_.dualAudio ? AacFrame(37, 75, true) : AacFrame(0, 0, false);
	while ((int64_t)audioFrame_ * AUDIO_FRAME_TICKS < (int64_t)(frame_ + 1) * (90000 / TDmb::VIDEO_FPS)) {
		WritePes(PID_AUDIO, 0xC0, audio, clockStart_ + (int64_t)audioFrame_ * AUDIO_FRAME_TICKS + PTS_DELAY, true, out);
		audioFrame_++;
	}

	frame_++;
}

}  // namespace OneSeg
