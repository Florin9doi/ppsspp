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

// The T-DMB tuner (usbdmb.prx, library sceUsbDmb). The emulated tuner receives the synthetic
// broadcast from Core/HW/TDmb.cpp. How the driver and the one app that uses it work is in
// docs/sceUsbDmb.md.

#include <cstring>
#include <memory>
#include <vector>

#include "Common/Serialize/Serializer.h"
#include "Common/Serialize/SerializeFuncs.h"
#include "Core/CoreTiming.h"
#include "Core/HLE/ErrorCodes.h"
#include "Core/HLE/FunctionWrappers.h"
#include "Core/HLE/HLE.h"
#include "Core/HLE/sceKernelThread.h"
#include "Core/HLE/sceUsbDmb.h"
#include "Core/HW/TDmb.h"
#include "Core/MemMap.h"
#include "Core/MemMapHelpers.h"

enum {
	// What sceUsbDmbConstruct's mode selects: the data of a sub-channel, or the FIC.
	DMB_MODE_STREAM = 1,

	// The receive buffers the app queues: a link to the next, a flags word, two words the driver
	// copies from the USB transfer, and the data.
	DMB_NODE_NEXT = 0x00,
	DMB_NODE_FLAGS = 0x04,
	DMB_NODE_DATA = 0x10,
	DMB_NODE_DATA_SIZE = 0x200,
	// Set on the first buffer filled after data was dropped for lack of a free one.
	DMB_NODE_FLAG_DROPPED = 1,

	// One FIC frame per 96 ms in mode I.
	DMB_FIC_INTERVAL_US = 96000,
	// About 1 Mbit/s of transport stream.
	DMB_STREAM_INTERVAL_US = 4000,

	// The tuner's firmware version, as the about box shows it (major.minor).
	DMB_FIRMWARE_VERSION = 0x0105,
};

static bool driverStarted = false;
static bool constructed = false;
static u32 mode = 0;
static u32 frequency = 0;
static u32 constructArg2 = 0;
static u32 constructArg3 = 0;
static SceUID dataCallback = 0;
static SceUID otherCallback = 0;

static u32 freeHead = 0;
static u32 freeTail = 0;
static u32 doneHead = 0;
static u32 doneTail = 0;
static u32 doneCount = 0;
static bool dropped = false;
static u32 frameCount = 0;
static std::vector<u8> pending;
// When the stream started, which its frame clock counts from.
static u64 streamStartUs = 0;
// TV only, and not saved: rebuilt from frameCount, starting again with an IDR picture.
static std::unique_ptr<TDmb::StreamGenerator> stream;

static int deliverEvent = -1;

static void ScheduleDelivery() {
	int intervalUs = mode == DMB_MODE_STREAM ? DMB_STREAM_INTERVAL_US : DMB_FIC_INTERVAL_US;
	CoreTiming::ScheduleEvent(usToCycles(intervalUs), deliverEvent, 0);
}

// Appends the next chunk of the broadcast to pending, or returns false if there's no signal or not
// enough data yet to fill a buffer.
static bool Receive() {
	const TDmb::Ensemble *ensemble = TDmb::FindEnsemble(frequency);
	if (!ensemble) {
		return false;
	}
	if (mode != DMB_MODE_STREAM) {
		std::vector<u8> fic;
		TDmb::BuildFicFrame(*ensemble, 0, frameCount++, &fic);
		// One FIC frame per buffer, at its start.
		fic.resize(DMB_NODE_DATA_SIZE, 0);
		pending.insert(pending.end(), fic.begin(), fic.end());
		return true;
	}

	const TDmb::Service *service = TDmb::FindService(frequency, constructArg2);
	if (!service) {
		return false;
	}
	const u64 elapsedUs = CoreTiming::GetGlobalTimeUs() - streamStartUs;
	if (service->IsRadio()) {
		// The audio frames that are due by now. There's nothing to fill the buffer up with.
		while ((u64)frameCount * TDmb::RADIO_FRAME_US <= elapsedUs) {
			TDmb::BuildRadioFrame(*service, frameCount++, &pending);
		}
		return pending.size() >= DMB_NODE_DATA_SIZE;
	}
	if (!stream) {
		stream.reset(new TDmb::StreamGenerator(*service, frameCount));
	}
	// The frames that are due by now, then null packets to fill the buffer.
	while ((u64)stream->Frame() * 1000000 / TDmb::VIDEO_FPS <= elapsedUs) {
		stream->NextFrame(&pending);
	}
	frameCount = stream->Frame();
	while (pending.size() < DMB_NODE_DATA_SIZE) {
		u8 packet[188];
		memset(packet, 0xFF, sizeof(packet));
		packet[0] = 0x47;
		packet[1] = 0x1F;
		packet[2] = 0xFF;
		packet[3] = 0x10;
		pending.insert(pending.end(), packet, packet + sizeof(packet));
	}
	return true;
}

static void DeliverNode() {
	if (pending.size() < DMB_NODE_DATA_SIZE && !Receive()) {
		return;
	}
	if (!freeHead) {
		// The driver drops the transfer and flags the next buffer it fills.
		dropped = true;
		pending.erase(pending.begin(), pending.begin() + DMB_NODE_DATA_SIZE);
		return;
	}

	u32 node = freeHead;
	if (!Memory::IsValidRange(node, DMB_NODE_DATA + DMB_NODE_DATA_SIZE)) {
		ERROR_LOG(Log::HLE, "UsbDmb: bad buffer %08x in the free list, dropping it", node);
		freeHead = freeTail = 0;
		return;
	}
	freeHead = Memory::ReadUnchecked_U32(node + DMB_NODE_NEXT);
	if (!freeHead) {
		freeTail = 0;
	}
	Memory::WriteUnchecked_U32(0, node + DMB_NODE_NEXT);
	Memory::WriteUnchecked_U32(dropped ? DMB_NODE_FLAG_DROPPED : 0, node + DMB_NODE_FLAGS);
	Memory::WriteUnchecked_U32(0, node + 0x08);
	Memory::WriteUnchecked_U32(0, node + 0x0C);
	Memory::Memcpy(node + DMB_NODE_DATA, pending.data(), DMB_NODE_DATA_SIZE, "UsbDmbData");
	pending.erase(pending.begin(), pending.begin() + DMB_NODE_DATA_SIZE);
	dropped = false;

	if (doneTail) {
		Memory::WriteUnchecked_U32(node, doneTail + DMB_NODE_NEXT);
	} else {
		doneHead = node;
	}
	doneTail = node;
	doneCount++;

	if (dataCallback > 0) {
		__KernelNotifyCallback(dataCallback, doneCount);
	}
}

static void UsbDmbDeliver(u64 userdata, int cyclesLate) {
	if (!constructed) {
		return;
	}
	DeliverNode();
	ScheduleDelivery();
}

void __UsbDmbInit() {
	driverStarted = false;
	constructed = false;
	mode = 0;
	frequency = 0;
	constructArg2 = 0;
	constructArg3 = 0;
	dataCallback = 0;
	otherCallback = 0;
	freeHead = freeTail = doneHead = doneTail = 0;
	doneCount = 0;
	dropped = false;
	frameCount = 0;
	pending.clear();
	streamStartUs = 0;
	stream.reset();
	deliverEvent = CoreTiming::RegisterEvent("UsbDmbDeliver", &UsbDmbDeliver);
}

void __UsbDmbDoState(PointerWrap &p) {
	auto s = p.Section("sceUsbDmb", 1, 1);
	if (!s) {
		__UsbDmbInit();
		return;
	}
	Do(p, driverStarted);
	Do(p, constructed);
	Do(p, mode);
	Do(p, frequency);
	Do(p, constructArg2);
	Do(p, constructArg3);
	Do(p, dataCallback);
	Do(p, otherCallback);
	Do(p, freeHead);
	Do(p, freeTail);
	Do(p, doneHead);
	Do(p, doneTail);
	Do(p, doneCount);
	Do(p, dropped);
	Do(p, frameCount);
	Do(p, pending);
	Do(p, streamStartUs);
	Do(p, deliverEvent);
	stream.reset();
	CoreTiming::RestoreRegisterEvent(deliverEvent, "UsbDmbDeliver", &UsbDmbDeliver);
}

void __UsbDmbShutdown() {
	pending.clear();
	stream.reset();
}

void __UsbDmbDriverStarted(bool started) {
	driverStarted = started;
	if (!started && constructed) {
		constructed = false;
		CoreTiming::UnscheduleEvent(deliverEvent, 0);
	}
}

static bool IsCallback(SceUID uid) {
	u32 error;
	return kernelObjects.Get<PSPCallback>(uid, error) != nullptr;
}

static int CheckConnected() {
	// The tuner counts as plugged in whenever its driver runs.
	if (!driverStarted) {
		return SCE_ERROR_USBDMB_NOT_STARTED;
	}
	return 0;
}

// Tunes to a frequency (kHz) and starts delivering into the queued buffers: the sub-channel's
// data in mode 1 (a transport stream for TV, audio frames for radio), otherwise the FIC. The driver notifies dataCb after each buffer.
static u32 sceUsbDmbConstruct(u32 constructMode, u32 freq, u32 arg2, u32 arg3, u32 dataCb, u32 otherCb) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (((int)dataCb > 0 && !IsCallback(dataCb)) || ((int)otherCb > 0 && !IsCallback(otherCb))) {
		return hleLogError(Log::HLE, SCE_ERROR_USBDMB_INVALID_CALLBACK);
	}

	mode = constructMode & 0xFF;
	frequency = freq;
	constructArg2 = arg2 & 0xFF;
	constructArg3 = arg3 & 0xFF;
	dataCallback = dataCb;
	otherCallback = otherCb;
	// The driver forgets the buffers it held: the app queues them all again after Construct, and
	// keeping them would link the list into a loop.
	freeHead = freeTail = doneHead = doneTail = 0;
	doneCount = 0;
	dropped = false;
	frameCount = 0;
	pending.clear();
	stream.reset();
	streamStartUs = CoreTiming::GetGlobalTimeUs();

	CoreTiming::UnscheduleEvent(deliverEvent, 0);
	constructed = true;
	ScheduleDelivery();
	return hleLogInfo(Log::HLE, 0, "%s", TDmb::FindEnsemble(freq) ? "ensemble found" : "no signal");
}

static int sceUsbDmbDestruct() {
	if (!constructed) {
		return hleLogError(Log::HLE, SCE_ERROR_USBDMB_NOT_CONSTRUCTED);
	}
	constructed = false;
	CoreTiming::UnscheduleEvent(deliverEvent, 0);
	pending.clear();
	stream.reset();
	return hleLogInfo(Log::HLE, 0);
}

// Appends a list of buffers (linked through their first word) to the free list.
static int sceUsbDmbPutPacketBuffer(u32 listAddr) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!listAddr) {
		return hleLogError(Log::HLE, SCE_ERROR_USBDMB_INVALID_POINTER);
	}
	u32 last = listAddr;
	int count = 1;
	while (true) {
		if (!Memory::IsValidRange(last, DMB_NODE_DATA + DMB_NODE_DATA_SIZE)) {
			return hleLogError(Log::HLE, SCE_ERROR_USBDMB_INVALID_POINTER, "bad buffer %08x", last);
		}
		u32 next = Memory::ReadUnchecked_U32(last + DMB_NODE_NEXT);
		if (!next) {
			break;
		}
		last = next;
		count++;
	}
	if (freeTail) {
		Memory::WriteUnchecked_U32(listAddr, freeTail + DMB_NODE_NEXT);
	} else {
		freeHead = listAddr;
	}
	freeTail = last;
	return hleLogDebug(Log::HLE, 0, "%d buffers", count);
}

// Hands over the filled buffers as a list, and returns how many there are.
static int sceUsbDmbGetPacketBuffer(u32 outAddr) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!Memory::IsValidRange(outAddr, 4)) {
		return hleLogError(Log::HLE, SCE_ERROR_USBDMB_INVALID_POINTER);
	}
	Memory::WriteUnchecked_U32(doneHead, outAddr);
	int count = doneCount;
	doneHead = doneTail = 0;
	doneCount = 0;
	return hleLogDebug(Log::HLE, count);
}

// USB command 0x09: the tuner's firmware version.
static int sceUsbDmbGetFirmwareVersion(u32 outAddr) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!Memory::IsValidRange(outAddr, 2)) {
		return hleLogError(Log::HLE, SCE_ERROR_USBDMB_INVALID_POINTER);
	}
	Memory::WriteUnchecked_U16(DMB_FIRMWARE_VERSION, outAddr);
	return hleLogInfo(Log::HLE, 0);
}

// USB command 0xFD: the demodulator's reception status (26 bytes, big endian fields).
static int sceUsbDmbGetSignalInfo(u32 bufAddr, u32 size) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!Memory::IsValidRange(bufAddr, size)) {
		return hleLogError(Log::HLE, SCE_ERROR_USBDMB_INVALID_POINTER);
	}
	u8 info[26]{};
	bool signal = constructed && TDmb::FindEnsemble(frequency) != nullptr;
	// 7-9: bits counted for the BER, 11-13: bit errors.
	info[8] = 0x27;
	info[9] = 0x10;
	if (!signal) {
		info[11] = 0x01;
	}
	// 18-21: a noise figure, smaller is better. The app shows about 23 dB for 50, 9 dB past 90000.
	u32 noise = signal ? 50 : 100000;
	info[18] = noise >> 24;
	info[19] = noise >> 16;
	info[20] = noise >> 8;
	info[21] = noise;
	// 23-25: the AGC gains. The app's RSSI is 26 minus their weighted sum: about -50 dBm here.
	info[23] = 0x24;
	info[24] = 0x50;
	info[25] = signal ? 0x5A : 0xC0;
	Memory::Memcpy(bufAddr, info, std::min(size, (u32)sizeof(info)), "UsbDmbSignal");
	return hleLogDebug(Log::HLE, 0);
}

// The NIDs are those of the 6.60 usbdmb.prx. Only the first six are used by the T-DMB app; what
// the others do, as far as the driver shows, is in docs/sceUsbDmb.md.
const HLEFunction sceUsbDmb[] = {
	{0x247DA6B0, &WrapU_UUUUUU<sceUsbDmbConstruct>,       "sceUsbDmbConstruct",        'x', "xxxxxx"},
	{0x48FC3564, &WrapI_V<sceUsbDmbDestruct>,             "sceUsbDmbDestruct",         'i', ""      },
	{0xD40F38FC, &WrapI_U<sceUsbDmbPutPacketBuffer>,      "sceUsbDmbPutPacketBuffer",  'i', "x"     },
	{0x9E658527, &WrapI_U<sceUsbDmbGetPacketBuffer>,      "sceUsbDmbGetPacketBuffer",  'i', "x"     },
	{0x5E5E8E1F, &WrapI_U<sceUsbDmbGetFirmwareVersion>,   "sceUsbDmbGetFirmwareVersion", 'i', "x"   },
	{0x62EBF14A, &WrapI_UU<sceUsbDmbGetSignalInfo>,       "sceUsbDmbGetSignalInfo",    'i', "xx"    },
	{0xA578EA4F, nullptr,                                 "sceUsbDmb_A578EA4F",        '?', ""      },
	{0x3F8DBB02, nullptr,                                 "sceUsbDmb_3F8DBB02",        '?', ""      },
	{0x5D17EDA7, nullptr,                                 "sceUsbDmb_5D17EDA7",        '?', ""      },
	{0x4FA5500C, nullptr,                                 "sceUsbDmb_4FA5500C",        '?', ""      },
	{0x74151936, nullptr,                                 "sceUsbDmb_74151936",        '?', ""      },
	{0x1806F585, nullptr,                                 "sceUsbDmb_1806F585",        '?', ""      },
	{0x7AC04917, nullptr,                                 "sceUsbDmb_7AC04917",        '?', ""      },
	{0x89A28C61, nullptr,                                 "sceUsbDmb_89A28C61",        '?', ""      },
	{0xD3DBD48B, nullptr,                                 "sceUsbDmb_D3DBD48B",        '?', ""      },
	{0x19B8E864, nullptr,                                 "sceUsbDmb_19B8E864",        '?', ""      },
	{0x1127DF8E, nullptr,                                 "sceUsbDmb_1127DF8E",        '?', ""      },
	{0xA7D6F145, nullptr,                                 "sceUsbDmb_A7D6F145",        '?', ""      },
	{0x49C720C7, nullptr,                                 "sceUsbDmb_49C720C7",        '?', ""      },
	{0xA0B31495, nullptr,                                 "sceUsbDmb_A0B31495",        '?', ""      },
	{0x9858B28F, nullptr,                                 "sceUsbDmb_9858B28F",        '?', ""      },
	{0xF5E1D17A, nullptr,                                 "sceUsbDmb_F5E1D17A",        '?', ""      },
	{0x9E84294B, nullptr,                                 "sceUsbDmb_9E84294B",        '?', ""      },
	{0xA3A3E9A5, nullptr,                                 "sceUsbDmb_A3A3E9A5",        '?', ""      },
	{0x04BE645D, nullptr,                                 "sceUsbDmb_04BE645D",        '?', ""      },
	{0xB354DB59, nullptr,                                 "sceUsbDmb_B354DB59",        '?', ""      },
	{0xD1345A20, nullptr,                                 "sceUsbDmb_D1345A20",        '?', ""      },
};

void Register_sceUsbDmb() {
	RegisterHLEModule("sceUsbDmb", ARRAY_SIZE(sceUsbDmb), sceUsbDmb);
}
