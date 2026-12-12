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

// The 1seg (ISDB-T) tuner (usb1seg.prx, library sceUsb1Seg), used by the XMB's 1Seg app.

#include <algorithm>
#include <cstring>
#include <memory>
#include <vector>

#include "Common/Serialize/Serializer.h"
#include "Common/Serialize/SerializeFuncs.h"
#include "Core/CoreTiming.h"
#include "Core/HLE/ErrorCodes.h"
#include "Core/HLE/FunctionWrappers.h"
#include "Core/HLE/HLE.h"
#include "Core/HLE/sceKernelModule.h"
#include "Core/HLE/sceKernelThread.h"
#include "Core/HLE/sceRtc.h"
#include "Core/HLE/sceUsb1Seg.h"
#include "Core/HW/OneSeg.h"
#include "Core/MemMap.h"
#include "Core/MemMapHelpers.h"
#include "ext/libkirk/AES.h"

enum {
	// The physical channels of the Japanese UHF band.
	ONESEG_MIN_CHANNEL = 13,
	ONESEG_MAX_CHANNEL = 62,
	// The app's key table holds this many entries.
	ONESEG_NUM_KEYS = 0x40,

	// What sceUsb1SegGetModule reports. See there.
	ONESEG_TUNER_MODULE = 3,

	// The receive buffers the app queues: a link to the next, flags, the time the packet arrived,
	// and the packet.
	ONESEG_NODE_NEXT = 0x00,
	// Bit 0: packets were dropped before this one, for want of a free buffer. We never drop any.
	ONESEG_NODE_FLAGS = 0x04,
	// sceKernelGetSystemTimeWide() when the packet arrived. The SDK's STC runs on it, and dates
	// the TOT by it: left at 0, the clock is off by the system time at tuning, the date by decades.
	ONESEG_NODE_TIME = 0x08,
	ONESEG_NODE_DATA = 0x10,
	ONESEG_NODE_SIZE = 0xD0,
	// A 188-byte TS packet and 4 more bytes, encrypted together. The app takes nonzero extra bytes
	// as a reception error.
	ONESEG_PACKET_SIZE = 0xC0,
	TS_PACKET_SIZE = 188,

	// Every 2 ms the tuner delivers what's been generated, at most this many packets (2.9 Mbit/s),
	// and at least one, a null packet if there's nothing else.
	ONESEG_DELIVERY_INTERVAL_US = 2000,
	ONESEG_MAX_PACKETS_PER_DELIVERY = 4,
};

// Where oneseg_core keeps its key table, from the start of its text. Its keys are not in PPSSPP:
// the emulated tuner reads the one the app chose from the app. The offset depends on the firmware:
// it is that of the 6.61 oneseg_core.prx, and other versions may keep the table elsewhere.
// ReadTableKey checks that entry 0 is zeros, so a mismatch is caught rather than read as keys.
static const char *const KEY_MODULE_NAME = "oneseg_core_module";
static const u32 KEY_TABLE_OFFSET = 0x6C648;

static bool driverStarted = false;
static bool constructed = false;
static u32 channel = 0;
static SceUID dataCallback = 0;
static SceUID otherCallback = 0;
// The session key the app encrypted with the table key, and the CBC chain, which runs on across
// all the packets of a session.
static u8 sessionKey[16]{};
static u8 iv[16]{};

static u32 freeHead = 0;
static u32 freeTail = 0;
static u32 doneHead = 0;
static u32 doneTail = 0;
static u32 doneCount = 0;
static u32 nullCount = 0;
// Generated 188-byte packets waiting for a buffer.
static std::vector<u8> pending;
// When the stream started, which its frame clock counts from, in emulated and broadcast time.
static u64 streamStartUs = 0;
static s64 broadcastStart = 0;
// Not saved: a loaded state starts the stream again.
static std::unique_ptr<OneSeg::StreamGenerator> stream;

static int deliverEvent = -1;

static void ScheduleDelivery() {
	CoreTiming::ScheduleEvent(usToCycles(ONESEG_DELIVERY_INTERVAL_US), deliverEvent, 0);
}

static void StartStream() {
	pending.clear();
	const OneSeg::ChannelInfo *info = OneSeg::FindChannel(channel);
	if (!info) {
		return;
	}
	PSPTimeval tv;
	__RtcTimeOfDay(&tv);
	broadcastStart = tv.tv_sec;
	streamStartUs = CoreTiming::GetGlobalTimeUs();
	stream.reset(new OneSeg::StreamGenerator(*info, broadcastStart, (int64_t)(streamStartUs * 9 / 100)));
}

// Generates the frames that are due by now. False if there's no signal.
static bool Receive() {
	if (!stream) {
		StartStream();
		if (!stream) {
			return false;
		}
	}
	u64 elapsedUs = CoreTiming::GetGlobalTimeUs() - streamStartUs;
	while ((u64)stream->Frame() * 1000000 / TDmb::VIDEO_FPS <= elapsedUs) {
		stream->NextFrame(&pending);
	}
	// With no buffers to fill, the tuner drops what it receives.
	if (pending.size() > TS_PACKET_SIZE * 4096) {
		pending.clear();
	}
	return true;
}

// The next 192 bytes the tuner receives, before encryption.
static void NextPacket(u8 *packet) {
	memset(packet, 0, ONESEG_PACKET_SIZE);
	if (pending.size() >= TS_PACKET_SIZE) {
		memcpy(packet, pending.data(), TS_PACKET_SIZE);
		pending.erase(pending.begin(), pending.begin() + TS_PACKET_SIZE);
		return;
	}
	memset(packet, 0xFF, TS_PACKET_SIZE);
	packet[0] = 0x47;
	packet[1] = 0x1F;
	packet[2] = 0xFF;
	packet[3] = 0x10 | (nullCount & 0xF);
	nullCount++;
}

static void Encrypt(u8 *data, int size) {
	AES_ctx ctx;
	AES_set_key(&ctx, sessionKey, 128);
	for (int i = 0; i < size; i += 16) {
		for (int j = 0; j < 16; j++) {
			data[i + j] ^= iv[j];
		}
		AES_encrypt(&ctx, data + i, data + i);
		memcpy(iv, data + i, 16);
	}
}

static void DeliverNode() {
	u32 node = freeHead;
	if (!Memory::IsValidRange(node, ONESEG_NODE_SIZE)) {
		ERROR_LOG(Log::HLE, "Usb1Seg: bad buffer %08x in the free list, dropping it", node);
		freeHead = freeTail = 0;
		return;
	}
	freeHead = Memory::ReadUnchecked_U32(node + ONESEG_NODE_NEXT);
	if (!freeHead) {
		freeTail = 0;
	}

	u8 packet[ONESEG_PACKET_SIZE];
	NextPacket(packet);
	Encrypt(packet, ONESEG_PACKET_SIZE);
	Memory::Memset(node, 0, ONESEG_NODE_DATA, "Usb1SegNode");
	Memory::WriteUnchecked_U64(CoreTiming::GetGlobalTimeUsScaled(), node + ONESEG_NODE_TIME);
	Memory::Memcpy(node + ONESEG_NODE_DATA, packet, ONESEG_PACKET_SIZE, "Usb1SegData");

	if (doneTail) {
		Memory::WriteUnchecked_U32(node, doneTail + ONESEG_NODE_NEXT);
	} else {
		doneHead = node;
	}
	doneTail = node;
	doneCount++;

	if (dataCallback > 0) {
		__KernelNotifyCallback(dataCallback, doneCount);
	}
}

static void Usb1SegDeliver(u64 userdata, int cyclesLate) {
	if (!constructed) {
		return;
	}
	if (!Receive()) {
		ScheduleDelivery();
		return;
	}
	int count = 0;
	while (freeHead && (count == 0 || (count < ONESEG_MAX_PACKETS_PER_DELIVERY && pending.size() >= TS_PACKET_SIZE))) {
		DeliverNode();
		count++;
	}
	ScheduleDelivery();
}

void __Usb1SegInit() {
	driverStarted = false;
	constructed = false;
	channel = 0;
	dataCallback = 0;
	otherCallback = 0;
	memset(sessionKey, 0, sizeof(sessionKey));
	memset(iv, 0, sizeof(iv));
	freeHead = freeTail = doneHead = doneTail = 0;
	doneCount = 0;
	nullCount = 0;
	pending.clear();
	streamStartUs = 0;
	broadcastStart = 0;
	stream.reset();
	deliverEvent = CoreTiming::RegisterEvent("Usb1SegDeliver", &Usb1SegDeliver);
}

void __Usb1SegDoState(PointerWrap &p) {
	auto s = p.Section("sceUsb1Seg", 1, 1);
	if (!s) {
		__Usb1SegInit();
		return;
	}
	Do(p, driverStarted);
	Do(p, constructed);
	Do(p, channel);
	Do(p, dataCallback);
	Do(p, otherCallback);
	DoArray(p, sessionKey, sizeof(sessionKey));
	DoArray(p, iv, sizeof(iv));
	Do(p, freeHead);
	Do(p, freeTail);
	Do(p, doneHead);
	Do(p, doneTail);
	Do(p, doneCount);
	Do(p, nullCount);
	Do(p, pending);
	Do(p, deliverEvent);
	stream.reset();
	CoreTiming::RestoreRegisterEvent(deliverEvent, "Usb1SegDeliver", &Usb1SegDeliver);
}

void __Usb1SegShutdown() {
	pending.clear();
	stream.reset();
}

void __Usb1SegDriverStarted(bool started) {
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
		return SCE_ERROR_USB1SEG_NOT_STARTED;
	}
	return 0;
}

// Reads table key keyIndex from the app. Entry 0 is all zeros, which no real key is.
static bool ReadTableKey(int keyIndex, u8 key[16]) {
	u32 text = __KernelFindModuleTextAddr(KEY_MODULE_NAME);
	if (!text) {
		return false;
	}
	u32 table = text + KEY_TABLE_OFFSET;
	if (!Memory::IsValidRange(table, ONESEG_NUM_KEYS * 16)) {
		return false;
	}
	static const u8 zeros[16]{};
	if (memcmp(Memory::GetPointerUnchecked(table), zeros, 16) != 0) {
		return false;
	}
	memcpy(key, Memory::GetPointerUnchecked(table + keyIndex * 16), 16);
	return true;
}

// Tunes to a physical channel and starts delivering. encKey is a key index and a 16-byte session
// key encrypted with that table key, which the packets are then CBC-encrypted with.
static int sceUsb1SegConstruct(u32 ch, u32 encKeyAddr, u32 dataCb, u32 otherCb) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (ch < ONESEG_MIN_CHANNEL || ch > ONESEG_MAX_CHANNEL) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_ARGUMENT, "bad channel");
	}
	if (!Memory::IsValidRange(encKeyAddr, 17)) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_POINTER);
	}
	int keyIndex = Memory::ReadUnchecked_U8(encKeyAddr);
	if (keyIndex >= ONESEG_NUM_KEYS) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_ARGUMENT, "bad key index");
	}
	if (((int)dataCb > 0 && !IsCallback(dataCb)) || ((int)otherCb > 0 && !IsCallback(otherCb))) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_CALLBACK);
	}

	u8 tableKey[16];
	if (!ReadTableKey(keyIndex, tableKey)) {
		ERROR_LOG(Log::HLE, "Usb1Seg: no key table at the 6.61 offset in %s (another firmware?), the stream won't decrypt", KEY_MODULE_NAME);
		memset(tableKey, 0, sizeof(tableKey));
	}
	AES_ctx ctx;
	AES_set_key(&ctx, tableKey, 128);
	AES_decrypt(&ctx, Memory::GetPointerUnchecked(encKeyAddr + 1), sessionKey);
	memcpy(iv, sessionKey, sizeof(iv));

	channel = ch;
	dataCallback = dataCb;
	otherCallback = otherCb;
	// The driver forgets the buffers it held: the app queues them all again after Construct, and
	// keeping them would link the list into a loop.
	freeHead = freeTail = doneHead = doneTail = 0;
	doneCount = 0;
	nullCount = 0;
	stream.reset();
	pending.clear();

	CoreTiming::UnscheduleEvent(deliverEvent, 0);
	constructed = true;
	ScheduleDelivery();
	return hleLogInfo(Log::HLE, 0, "channel %d, key %d of the table in %08x", ch, keyIndex, __KernelFindModuleTextAddr(KEY_MODULE_NAME));
}

static int sceUsb1SegDestruct() {
	constructed = false;
	CoreTiming::UnscheduleEvent(deliverEvent, 0);
	pending.clear();
	stream.reset();
	return hleLogInfo(Log::HLE, 0);
}

// Appends a list of buffers (linked through their first word) to the free list.
static int sceUsb1SegPutPacketBuffer(u32 listAddr) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!listAddr) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_POINTER);
	}
	u32 last = listAddr;
	int count = 1;
	while (true) {
		if (!Memory::IsValidRange(last, ONESEG_NODE_SIZE)) {
			return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_POINTER, "bad buffer %08x", last);
		}
		u32 next = Memory::ReadUnchecked_U32(last + ONESEG_NODE_NEXT);
		if (!next) {
			break;
		}
		last = next;
		count++;
	}
	if (freeTail) {
		Memory::WriteUnchecked_U32(listAddr, freeTail + ONESEG_NODE_NEXT);
	} else {
		freeHead = listAddr;
	}
	freeTail = last;
	return hleLogDebug(Log::HLE, 0, "%d buffers", count);
}

// Hands over the filled buffers as a list, and returns how many there are.
static int sceUsb1SegGetPacketBuffer(u32 outAddr) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!Memory::IsValidRange(outAddr, 4)) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_POINTER);
	}
	Memory::WriteUnchecked_U32(doneHead, outAddr);
	int count = doneCount;
	doneHead = doneTail = 0;
	doneCount = 0;
	return hleLogDebug(Log::HLE, count);
}

// USB command 0x04: sweeps the band and reports which channels have a signal.
static int sceUsb1SegScanCh(u32 outAddr) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!Memory::IsValidRange(outAddr, 8)) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_POINTER);
	}
	// Bit (channel - 1) of a 64-bit value for each channel with a signal.
	uint64_t onAir = OneSeg::ChannelsOnAir();
	Memory::WriteUnchecked_U32((u32)onAir, outAddr);
	Memory::WriteUnchecked_U32((u32)(onAir >> 32), outAddr + 4);
	return hleLogInfo(Log::HLE, 0);
}

// USB command 0x08: one byte identifying the tuner module. oneseg_core knows modules 2 and 3, which
// report their reception status (sceUsb1SegGetDebug) differently, and asks for no status at all from
// any other.
static int sceUsb1SegGetModule(u32 outAddr) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!Memory::IsValidRange(outAddr, 1)) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_POINTER);
	}
	Memory::WriteUnchecked_U8(ONESEG_TUNER_MODULE, outAddr);
	return hleLogInfo(Log::HLE, 0);
}

// USB command 0x0A: the tuner's firmware version, two bytes.
static int sceUsb1SegGetFirmVer(u32 outAddr) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!Memory::IsValidRange(outAddr, 2)) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_POINTER);
	}
	Memory::WriteUnchecked_U8(1, outAddr);
	Memory::WriteUnchecked_U8(0, outAddr + 1);
	return hleLogInfo(Log::HLE, 0);
}

// USB command 0xFF: the reception status, 18 bytes from module 3. As oneseg_core reads them (bytes
// big-endian): 3 is the sync state, which has to be 8 or 9 for a lock (9: TS output). 5 to 7 are the
// TMCC. 8 to 10 and 11 to 12 are bit error counts, over a period sceUsb1SegSetBPER sets. 13 to 14
// are a raw C/N, which a table turns into 0 to 40 dB, smaller for a better signal.
static int sceUsb1SegGetDebug(u32 outAddr, u32 len) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	if (!Memory::IsValidRange(outAddr, len)) {
		return hleLogError(Log::HLE, SCE_ERROR_USB1SEG_INVALID_POINTER);
	}
	u8 status[18]{};
	if (constructed && OneSeg::FindChannel(channel)) {
		status[3] = 9;
		// About 25.6 dB, no bit errors.
		status[13] = 0x03;
		status[14] = 0xE0;
	}
	Memory::Memset(outAddr, 0, len, "Usb1SegDebug");
	Memory::Memcpy(outAddr, status, std::min(len, (u32)sizeof(status)), "Usb1SegDebug");
	return hleLogDebug(Log::HLE, 0);
}

// USB command 0x05.
static int sceUsb1SegInitTuner() {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	return hleLogInfo(Log::HLE, 0);
}

// Turns on the clock generator's output for the tuner.
static int sceUsb1Seg_00CC60F7() {
	return hleLogInfo(Log::HLE, 0);
}

// USB command 0xFC, with one byte.
static int sceUsb1SegSetBPER(u32 value) {
	int error = CheckConnected();
	if (error) {
		return hleLogError(Log::HLE, error);
	}
	return hleLogInfo(Log::HLE, 0);
}

// The NIDs are those of the 6.60 usb1seg.prx. The 1Seg app uses the first eleven.
const HLEFunction sceUsb1Seg[] = {
	{0x4B8C03AA, &WrapI_UUUU<sceUsb1SegConstruct>,        "sceUsb1SegConstruct",       'i', "xxxx"  },
	{0xC7AA1922, &WrapI_V<sceUsb1SegDestruct>,            "sceUsb1SegDestruct",        'i', ""      },
	{0x56B86184, &WrapI_U<sceUsb1SegPutPacketBuffer>,     "sceUsb1SegPutPacketBuffer", 'i', "x"     },
	{0x669FC183, &WrapI_U<sceUsb1SegGetPacketBuffer>,     "sceUsb1SegGetPacketBuffer", 'i', "x"     },
	{0x160E316E, &WrapI_U<sceUsb1SegScanCh>,              "sceUsb1SegScanCh",          'i', "x"     },
	{0x7E86A44C, &WrapI_U<sceUsb1SegGetModule>,           "sceUsb1SegGetModule",       'i', "x"     },
	{0x6B12C11E, &WrapI_U<sceUsb1SegGetFirmVer>,          "sceUsb1SegGetFirmVer",      'i', "x"     },
	{0x504E176E, &WrapI_UU<sceUsb1SegGetDebug>,           "sceUsb1SegGetDebug",        'i', "xx"    },
	{0xCE74BB4B, &WrapI_V<sceUsb1SegInitTuner>,           "sceUsb1SegInitTuner",       'i', ""      },
	{0x00CC60F7, &WrapI_V<sceUsb1Seg_00CC60F7>,           "sceUsb1Seg_00CC60F7",       'i', ""      },
	{0x795EBEB0, &WrapI_U<sceUsb1SegSetBPER>,             "sceUsb1SegSetBPER",         'i', "x"     },
	{0xF565757F, nullptr,                                 "sceUsb1SegGetPacketBufferBlocking", '?', "" },
	{0xFF784FF5, nullptr,                                 "sceUsb1Seg_FF784FF5",       '?', ""      },
	{0x10621E6B, nullptr,                                 "sceUsb1Seg_10621E6B",       '?', ""      },
	{0x09F9D06D, nullptr,                                 "sceUsb1Seg_09F9D06D",       '?', ""      },
	{0x49FAA242, nullptr,                                 "sceUsb1Seg_49FAA242",       '?', ""      },
	{0xAA2BE2BD, nullptr,                                 "sceUsb1Seg_AA2BE2BD",       '?', ""      },
	{0xF3B241E5, nullptr,                                 "sceUsb1SegSetEncKey",       '?', ""      },
	{0x7A19BF9A, nullptr,                                 "sceUsb1SegSetDebug",        '?', ""      },
	{0x2BDB98AE, nullptr,                                 "sceUsb1SegSetPwm",          '?', ""      },
	{0xAF3E6BDE, nullptr,                                 "sceUsb1SegGetReg",          '?', ""      },
	{0x09201C1C, nullptr,                                 "sceUsb1SegSetReg",          '?', ""      },
	{0x0F4BA650, nullptr,                                 "sceUsb1SegEEPROMUpdate",    '?', ""      },
	{0xFF2F5FA7, nullptr,                                 "sceUsb1SegEEPROMParamChange", '?', ""    },
	{0xFB44E917, nullptr,                                 "sceUsb1SegEEPROMParamWrite", '?', ""     },
	{0x19C78CCA, nullptr,                                 "sceUsb1SegEEPROMParamRead", '?', ""      },
	{0xD3ED2AFE, nullptr,                                 "sceUsb1Seg_D3ED2AFE",       '?', ""      },
	{0x57475AF7, nullptr,                                 "sceUsb1Seg_57475AF7",       '?', ""      },
	{0xFDA28236, nullptr,                                 "sceUsb1SegChangeCh",        '?', ""      },
	{0xA9498C6C, nullptr,                                 "sceUsb1SegSetAntenna",      '?', ""      },
};

void Register_sceUsb1Seg() {
	RegisterHLEModule("sceUsb1Seg", ARRAY_SIZE(sceUsb1Seg), sceUsb1Seg);
}
