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

#include <cstring>

#include "Core/HLE/ErrorCodes.h"
#include "Core/HLE/HLE.h"
#include "Core/HLE/FunctionWrappers.h"
#include "Core/HLE/sceMgVideo.h"
#include "Core/MemMapHelpers.h"

// MagicGate video (mgvideo.prx), which protects the 1Seg app's recordings. The app reaches it
// through vshbridge.prx. The real one needs a MagicGate Memory Stick to authenticate with, so this
// accepts everything and leaves the data unencrypted. See docs/sceUsb1Seg.md.
//
// The names are from what the functions do, from disassembling mgvideo.prx and oneseg_core.prx.

// Arguments for a buffer are often pointers to one of these.
struct MgVideoBuffer {
	u32_le addr;
	u32_le size;
};

// The sizes of the files these buffers are saved as. The app accepts 0x4C to 0x4000 for the EKB
// and 0x11 to 0x1240 for the licence, and the list has to be this size.
static const u32 EKB_SIZE = 0x50;
static const u32 LICENCE_SIZE = 0x100;
static const u32 LICENCE_LIST_SIZE = 0x3EB0;

// The handles the app gets, in which -1 stands for none.
static const int TITLE_HANDLE = 1;
static const int CONTENT_HANDLE = 2;

// Clears the buffer and gives it the magic that the app checks for. All the version numbers in
// these are then 0, as they have to match each other.
static bool WriteBuffer(u32 bufferAddr, const char *magic, u32 size) {
	auto buffer = PSPPointer<MgVideoBuffer>::Create(bufferAddr);
	if (!buffer.IsValid() || buffer->size < size || !Memory::IsValidRange(buffer->addr, size)) {
		return false;
	}
	u8 *data = Memory::GetPointerWriteUnchecked(buffer->addr);
	memset(data, 0, size);
	memcpy(data, magic, 4);
	NotifyMemInfo(MemBlockFlags::WRITE, buffer->addr, size, "MgVideo");
	return true;
}

static int CopyData(u32 src, u32 dst, u32 size) {
	if (!Memory::IsValidRange(src, size) || !Memory::IsValidRange(dst, size)) {
		return hleLogError(Log::HLE, SCE_KERNEL_ERROR_ILLEGAL_ADDR);
	}
	if (src != dst) {
		Memory::Memcpy(dst, src, size, "MgVideo");
	}
	return hleLogDebug(Log::HLE, 0);
}

static int sceMgVideoOpen() {
	return hleLogInfo(Log::HLE, 0);
}

static int sceMgVideoClose() {
	return hleLogInfo(Log::HLE, 0);
}

// device is 0x20 for msstor0p1: and 0x10 for fatms0:, here and below.
static int sceMgVideoAuthenticate(u32 device) {
	return hleLogInfo(Log::HLE, 0);
}

static int sceMgVideoDeauthenticate(u32 device) {
	return hleLogInfo(Log::HLE, 0);
}

// The stick's enabling key block. Returns its size, also when there's no buffer for it yet.
static int sceMgVideoGetEkb(u32 device, u32 ekbAddr) {
	auto ekb = PSPPointer<MgVideoBuffer>::Create(ekbAddr);
	if (!ekb.IsValid()) {
		return hleLogError(Log::HLE, SCE_KERNEL_ERROR_ILLEGAL_ADDR);
	}
	if (ekb->addr != 0 && !WriteBuffer(ekbAddr, "EKB2", EKB_SIZE)) {
		return hleLogError(Log::HLE, SCE_KERNEL_ERROR_ILLEGAL_ADDR);
	}
	return hleLogInfo(Log::HLE, EKB_SIZE);
}

static u32 sceMgVideoInitLicenceList(u32 device, u32 index, u32 a2, u32 a3, u32 a4, u32 ekbAddr) {
	return hleLogInfo(Log::HLE, 0);
}

static int sceMgVideoVerifyLicenceList(u32 device, u32 index, u32 ekbAddr, u32 listAddr) {
	return hleLogInfo(Log::HLE, 0);
}

// keyInfo (0x90 bytes) goes in the recording's header: from 0x10 the IV, from 0x20 the key.
static int sceMgVideoCreateLicence(u32 device, u32 licenceAddr, u32 keyInfoAddr, u32 rightsAddr, u32 mode) {
	if (!Memory::IsValidRange(keyInfoAddr, 0x90)) {
		return hleLogError(Log::HLE, SCE_KERNEL_ERROR_ILLEGAL_ADDR);
	}
	Memory::Memset(keyInfoAddr, 0, 0x90, "MgVideo");
	return hleLogInfo(Log::HLE, 0);
}

// Makes the licence ready to be saved, and adds it to the list. Returns the licence's size.
static int sceMgVideoAddLicence(u32 device, u32 index, u32 title, u32 licenceAddr, u32 ekbAddr, u32 listAddr, u32 listEkbAddr) {
	if (!WriteBuffer(licenceAddr, "LICS", LICENCE_SIZE) || !WriteBuffer(listAddr, "MLST", LICENCE_LIST_SIZE)) {
		return hleLogError(Log::HLE, SCE_KERNEL_ERROR_ILLEGAL_ADDR);
	}
	return hleLogInfo(Log::HLE, LICENCE_SIZE);
}

// The app only uses bytes 0x1D and 0x1E of the information, the copying rights. These are the ones
// it records with.
static int sceMgVideoGetLicenceInfo(u32 device, u32 infoAddr, u32 infoSize, u32 licenceAddr, u32 mode) {
	if (infoSize < 0x20 || !Memory::IsValidRange(infoAddr, infoSize)) {
		return hleLogError(Log::HLE, SCE_KERNEL_ERROR_ILLEGAL_ADDR);
	}
	Memory::Memset(infoAddr, 0, infoSize, "MgVideo");
	Memory::WriteUnchecked_U8(0x0D, infoAddr + 0x1D);
	return hleLogInfo(Log::HLE, 0);
}

static u32 sceMgVideoOpenTitle(u32 device, u32 index, u32 title, u32 licenceAddr, u32 ekbAddr, u32 listAddr) {
	return hleLogInfo(Log::HLE, TITLE_HANDLE);
}

static int sceMgVideoCloseTitle(int handle) {
	return hleLogInfo(Log::HLE, 0);
}

static int sceMgVideoOpenContent(int titleHandle, u32 headerAddr, u32 headerSize, u32 type) {
	return hleLogInfo(Log::HLE, CONTENT_HANDLE);
}

static int sceMgVideoCloseContent(int handle) {
	return hleLogInfo(Log::HLE, 0);
}

static int sceMgVideoEncrypt(int handle, u32 src, u32 dst, u32 size, u32 offset, u32 ivAddr) {
	return CopyData(src, dst, size);
}

static int sceMgVideoDecrypt(int handle, u32 src, u32 dst, u32 size, u32 offset, u32 ivAddr) {
	return CopyData(src, dst, size);
}

// Append-only.
const HLEFunction sceMgVideo_driver[] = {
	{0x44B6C121, &WrapI_V<sceMgVideoOpen>,                "sceMgVideoOpen",              'i', ""        },
	{0xB593C4A9, &WrapI_V<sceMgVideoClose>,               "sceMgVideoClose",             'i', ""        },
	{0x7894CCE9, &WrapI_U<sceMgVideoAuthenticate>,        "sceMgVideoAuthenticate",      'i', "x"       },
	{0x62FF3C70, &WrapI_U<sceMgVideoDeauthenticate>,      "sceMgVideoDeauthenticate",    'i', "x"       },
	{0x85471E34, &WrapI_UU<sceMgVideoGetEkb>,             "sceMgVideoGetEkb",            'i', "xx"      },
	{0x37E95490, &WrapU_UUUUUU<sceMgVideoInitLicenceList>, "sceMgVideoInitLicenceList",  'i', "xxxxxx"  },
	{0xC189C37B, &WrapI_UUUU<sceMgVideoVerifyLicenceList>, "sceMgVideoVerifyLicenceList", 'i', "xxxx"   },
	{0x362459AD, &WrapI_UUUUU<sceMgVideoCreateLicence>,   "sceMgVideoCreateLicence",     'i', "xxxxx"   },
	{0xAC0757DF, &WrapI_UUUUUUU<sceMgVideoAddLicence>,    "sceMgVideoAddLicence",        'i', "xxxxxxx" },
	{0x2C046DAE, &WrapI_UUUUU<sceMgVideoGetLicenceInfo>,  "sceMgVideoGetLicenceInfo",    'i', "xxxxx"   },
	{0x8CFD3E08, &WrapU_UUUUUU<sceMgVideoOpenTitle>,      "sceMgVideoOpenTitle",         'i', "xxxxxx"  },
	{0x68E28BCE, &WrapI_I<sceMgVideoCloseTitle>,          "sceMgVideoCloseTitle",        'i', "i"       },
	{0x68908973, &WrapI_IUUU<sceMgVideoOpenContent>,      "sceMgVideoOpenContent",       'i', "ixxx"    },
	{0xAD6C48A0, &WrapI_I<sceMgVideoCloseContent>,        "sceMgVideoCloseContent",      'i', "i"       },
	{0xAFA4D611, &WrapI_IUUUUU<sceMgVideoEncrypt>,        "sceMgVideoEncrypt",           'i', "ixxxxx"  },
	{0x26A29916, &WrapI_IUUUUU<sceMgVideoDecrypt>,        "sceMgVideoDecrypt",           'i', "ixxxxx"  },
};

void Register_sceMgVideo_driver() {
	RegisterHLEModule("sceMgVideo_driver", ARRAY_SIZE(sceMgVideo_driver), sceMgVideo_driver);
}
