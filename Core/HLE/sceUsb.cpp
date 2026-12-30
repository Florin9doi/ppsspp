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

#include "Common/Serialize/Serializer.h"
#include "Common/Serialize/SerializeFuncs.h"
#include "Core/CoreTiming.h"
#include "Core/HLE/HLE.h"
#include "Core/HLE/ErrorCodes.h"
#include "Core/HLE/FunctionWrappers.h"
#include "Core/HLE/KernelWaitHelpers.h"
#include "Core/HLE/sceKernelInterrupt.h"
#include "Core/HLE/sceKernelMemory.h"
#include "Core/HLE/sceKernelModule.h"
#include "Core/HLE/sceKernelThread.h"
#include "Core/HLE/pspcm_manager.h"
#include "Core/HLE/sceUsb.h"
#include "Core/MemMapHelpers.h"
#include "Core/MIPS/MIPS.h"
#include "Core/Reporting.h"
#include <Thread/ThreadUtil.h>
#include <TimeUtil.h>

#include <atomic>
#include <deque>
#include <memory>
#include <algorithm>
#include <mutex>
#include <thread>
#include <vector>

#include <File/FileDescriptor.h>

// TODO: Map by driver name
static bool usbStarted = false;
// TODO: Check actual status
static bool usbConnected = true;
// TODO: Activation by product id
static bool usbActivated = false;

static int usbWaitTimer = -1;
static std::vector<SceUID> waitingThreads;
static Usbd::Config sceUsbConfig; // TODO: move in namespace
// Between sceUsbStart and sceUsbStop of the registered driver.
static bool usbDriverStarted = false;

// The link to the USB host (PCSX2), see pspcm_manager.h. Its socket thread only receives and queues.
// Everything that touches PSP memory or calls into the driver runs on the CPU thread, from UsbLinkPoll.
static void UsbLinkOnConnect(const PspLinkMessage &hello);
static void UsbLinkOnDisconnect();
static void UsbLinkOnMessage(PspLinkMessage &msg);

static std::unique_ptr<PspCmManager> usbLink;
static PspCmManager &UsbLink() {
	if (!usbLink) {
		usbLink = std::make_unique<PspCmManager>(
			[](const PspLinkMessage &hello) { UsbLinkOnConnect(hello); },
			[]() { UsbLinkOnDisconnect(); },
			[](PspLinkMessage &msg) { UsbLinkOnMessage(msg); });
	}
	return *usbLink;
}
static bool UsbLinkRunning() {
	return usbLink && usbLink->IsRunning();
}

static const int USB_LINK_POLL_US = 1000;
static const int USB_LINK_RETRY_US = 20;
static const int USB_LINK_MAX_ENDPOINTS = 16;
static const u32 USB_LINK_SPEED = 2; // what attach and configure get: 1 full speed, 2 high speed
// returnCode of a cancelled request, as usb.prx sets it: -1 for sceUsbbdReqCancel, -3 when all requests of an
// endpoint end (sceUsbbdReqCancelAll, detach, bus reset).
static const u32 USB_REQUEST_CANCELLED = (u32)-1;
static const u32 USB_REQUEST_ALL_CANCELLED = (u32)-3;
static int usbLinkEvent = -1;

// CPU thread only from here on.
// A host is connected and the driver attached. The session is the host's, see PspCmManager.
static bool usbLinkConnected = false;
static bool usbLinkConfigured = false;
static u16 usbLinkSession = 0;
static u32 usbControlReqAddr = 0;

// The receive requests of the driver, oldest first. On an OUT endpoint the host got a credit for each.
struct UsbRecvRequest {
	u32 addr;
	u32 credit;
};
static std::deque<UsbRecvRequest> usbPendingRecv[USB_LINK_MAX_ENDPOINTS];
static u32 usbNextCredit = 0;
// The send requests of the driver for each IN endpoint, oldest first. The oldest answers the host's token,
// usbInSent says how much of it went already (a request longer than the token goes in parts).
static std::deque<u32> usbInQueue[USB_LINK_MAX_ENDPOINTS];
static u32 usbInSent[USB_LINK_MAX_ENDPOINTS];
// The host's token: the most it takes, -1 if it hasn't asked.
static s64 usbInToken[USB_LINK_MAX_ENDPOINTS];

// The control request of the host that waits for the driver.
static bool usbCtrlPending = false;
static u16 usbCtrlId = 0;
static u8 usbCtrlSetup[8];
static std::vector<u8> usbCtrlData; // the data stage of a host to device request
enum UsbStatus {
	USB_STATUS_STOPPED      = 0x001,
	USB_STATUS_STARTED      = 0x002,
	USB_STATUS_DISCONNECTED = 0x010,
	USB_STATUS_CONNECTED    = 0x020,
	USB_STATUS_DEACTIVATED  = 0x100,
	USB_STATUS_ACTIVATED    = 0x200,
};

static int UsbCurrentState() {
	int state = 0;
	if (usbStarted) {
		state = USB_STATUS_STARTED
			| (usbConnected ? USB_STATUS_CONNECTED : USB_STATUS_DISCONNECTED)
			| (usbActivated ? USB_STATUS_ACTIVATED : USB_STATUS_DEACTIVATED);
	}
	return state;
}

static bool UsbMatchState(int state, u32 mode) {
	int match = state & UsbCurrentState();
	if (mode == 0) {
		return match == state;
	}
	return match != 0;
}

static void UsbSetTimeout(PSPPointer<int> timeout) {
	if (!timeout.IsValid() || usbWaitTimer == -1)
		return;

	// This should call __UsbWaitTimeout() later, unless we cancel it.
	CoreTiming::ScheduleEvent(usToCycles(*timeout), usbWaitTimer, __KernelGetCurThread());
}

static void UsbWaitExecTimeout(u64 userdata, int cycleslate) {
	u32 error;
	SceUID threadID = (SceUID)userdata;

	// The thread may have stopped waiting on USB since (for example, released), keeping the event.
	if (__KernelGetWaitID(threadID, WAITTYPE_USB, error) == 0 || error != 0) {
		HLEKernel::RemoveWaitingThread(waitingThreads, threadID);
		return;
	}

	PSPPointer<int> timeout = PSPPointer<int>::Create(__KernelGetWaitTimeoutPtr(threadID, error));
	if (timeout.IsValid())
		*timeout = 0;

	HLEKernel::RemoveWaitingThread(waitingThreads, threadID);
	__KernelResumeThreadFromWait(threadID, SCE_ERROR_USB_WAIT_TIMEOUT);
	__KernelReSchedule("wait timed out");
}

static void UsbUpdateState() {
	u32 error;
	bool wokeThreads = false;
	for (size_t i = 0; i < waitingThreads.size(); ++i) {
		SceUID threadID = waitingThreads[i];
		int state = __KernelGetWaitID(threadID, WAITTYPE_USB, error);
		// 0 means it's not in a USB wait anymore. Waits always have a nonzero state.
		if (error != 0 || state == 0)
			continue;

		u32 mode = __KernelGetWaitValue(threadID, error);
		if (UsbMatchState(state, mode)) {
			waitingThreads.erase(waitingThreads.begin() + i);
			--i;

			PSPPointer<int> timeout = PSPPointer<int>::Create(__KernelGetWaitTimeoutPtr(threadID, error));
			if (timeout.IsValid() && usbWaitTimer != -1) {
				// Remove any event for this thread.
				s64 cyclesLeft = CoreTiming::UnscheduleEvent(usbWaitTimer, threadID);
				if (cyclesLeft < 0)
					cyclesLeft = 0;
				*timeout = (int)cyclesToUs(cyclesLeft);
			}

			__KernelResumeThreadFromWait(threadID, UsbCurrentState());
			wokeThreads = true;
		}
	}

	if (wokeThreads)
		hleReSchedule("usb state change");
}

// Everything below runs on the CPU thread.

// The driver's functions (attach, configure, recvctl...) and the completions of its requests run in the USB
// controller's interrupt, as with usb.prx. Not on a thread: a completion which wakes a thread (sceKernelSetEventFlag)
// must still finish, B-Boy's driver queues its next receive after waking the reader. On a borrowed thread it was
// preempted there, and never resumed while the game polled. The number of the interrupt is not the PSP's, it only
// has to be one nothing else uses.
static const PSPInterrupt PSP_USB_INTR = (PSPInterrupt)57;

struct UsbIntrCall {
	u32 func;
	u32 args[3];
};
static std::deque<UsbIntrCall> usbIntrCalls;

class UsbIntrHandler : public IntrHandler {
public:
	UsbIntrHandler() : IntrHandler(PSP_USB_INTR) {}

	bool run(PendingInterrupt &pend) override {
		if (usbIntrCalls.empty()) {
			return false;
		}
		const UsbIntrCall call = usbIntrCalls.front();
		usbIntrCalls.pop_front();
		currentMIPS->pc = call.func;
		currentMIPS->r[MIPS_REG_A0] = call.args[0];
		currentMIPS->r[MIPS_REG_A1] = call.args[1];
		currentMIPS->r[MIPS_REG_A2] = call.args[2];
		return true;
	}

	void handleResult(PendingInterrupt &pend) override {
	}
};

// Calls made one after the other run in that order.
// inHle: called from an HLE function, the interrupt is taken when it returns.
static void UsbLinkCallDriver(u32 func, u32 arg0, u32 arg1, u32 arg2, bool inHle = false) {
	if (func == 0) {
		return;
	}
	usbIntrCalls.push_back({ func, { arg0, arg1, arg2 } });
	__TriggerInterrupt(inHle ? PSP_INTR_HLE : PSP_INTR_IMMEDIATE, PSP_USB_INTR);
}

static void UsbLinkSend(PspLinkType type, u8 endpoint, const std::vector<u8> &payload = {}) {
	UsbLink().Send(type, endpoint, usbLinkSession, payload);
}

static void PutU16(std::vector<u8> &out, u32 value) {
	out.push_back(value & 0xff);
	out.push_back((value >> 8) & 0xff);
}

static void PutU32(std::vector<u8> &out, u32 value) {
	for (int i = 0; i < 4; i++) {
		out.push_back((value >> (8 * i)) & 0xff);
	}
}

static u32 GetU32(const std::vector<u8> &in, size_t pos) {
	return in[pos] | (in[pos + 1] << 8) | (in[pos + 2] << 16) | ((u32)in[pos + 3] << 24);
}

// Finishes a request of the driver and calls its completion function.
// inHle: called from an HLE function, where the call is queued instead of made directly.
static void UsbLinkComplete(u32 reqAddr, u32 transmitted, u32 returnCode, bool inHle) {
	auto req = PSPPointer<UsbdDeviceRequest>::Create(reqAddr);
	if (!req.IsValid()) {
		return;
	}
	req->transmitted = transmitted;
	req->returnCode = returnCode;
	req.NotifyWrite("UsbLinkComplete");
	UsbLinkCallDriver(req->onComplete_func, reqAddr, 0, 0, inHle);
}

// Forgets the requests without completing them: after a loaded state they belong to another time.
static void UsbLinkForget() {
	for (int i = 0; i < USB_LINK_MAX_ENDPOINTS; ++i) {
		usbPendingRecv[i].clear();
		usbInQueue[i].clear();
		usbInSent[i] = 0;
		usbInToken[i] = -1;
	}
	usbCtrlPending = false;
	usbCtrlData.clear();
}

// The end of a session (detach, bus reset): every waiting request completes as cancelled.
static void UsbLinkCancelAll(bool inHle) {
	// Taken out first: a completion function may queue new requests, those are for the next session.
	std::vector<u32> cancelled;
	for (int i = 0; i < USB_LINK_MAX_ENDPOINTS; ++i) {
		for (const UsbRecvRequest &r : usbPendingRecv[i]) {
			cancelled.push_back(r.addr);
		}
		for (u32 addr : usbInQueue[i]) {
			cancelled.push_back(addr);
		}
	}
	UsbLinkForget();
	for (u32 addr : cancelled) {
		UsbLinkComplete(addr, 0, USB_REQUEST_ALL_CANCELLED, inHle);
	}
}

// Tells the host about a receive request of an OUT endpoint: it may send one transfer of up to its size.
static void UsbLinkSendCredit(int endpoint, const UsbRecvRequest &r) {
	auto req = PSPPointer<UsbdDeviceRequest>::Create(r.addr);
	std::vector<u8> payload;
	PutU32(payload, r.credit);
	PutU32(payload, req.IsValid() ? req->size : 0);
	UsbLinkSend(PspLinkType::CREDIT, (u8)endpoint, payload);
}

// A transfer from the host goes into exactly the request its credit was for, never into two.
static void UsbLinkOnOut(const PspLinkMessage &msg) {
	const int endpoint = msg.endpoint & 0xf;
	if (endpoint == 0 || msg.payload.size() < 4) {
		return;
	}
	const u32 credit = GetU32(msg.payload, 0);
	auto &pending = usbPendingRecv[endpoint];
	auto it = std::find_if(pending.begin(), pending.end(), [credit](const UsbRecvRequest &r) { return r.credit == credit; });
	if (it == pending.end()) {
		// Its request was cancelled while the transfer was on its way: lost, as on the bus.
		DEBUG_LOG(Log::HLE, "pspcm_manager: OUT for the cancelled credit %d dropped", credit);
		return;
	}
	const u32 reqAddr = it->addr;
	pending.erase(it);

	auto req = PSPPointer<UsbdDeviceRequest>::Create(reqAddr);
	if (!req.IsValid()) {
		return;
	}
	u32 size = (u32)msg.payload.size() - 4;
	if (size > req->size) {
		WARN_LOG(Log::HLE, "pspcm_manager: OUT of %d bytes for a request of %d, cut", size, req->size);
		size = req->size;
	}
	const bool valid = size == 0 || Memory::IsValidRange(req->data, size);
	if (valid && size > 0) {
		Memory::Memcpy(req->data, msg.payload.data() + 4, size, "UsbbdReqRecv");
	}
	UsbLinkComplete(reqAddr, valid ? size : 0, valid ? 0 : SCE_KERNEL_ERROR_ILLEGAL_ADDR, false);
}

// Answers the host's token with the oldest send request of the endpoint, or the next part of it.
// inHle: called from an HLE function, where the completion is queued instead of called directly.
static void UsbLinkServeIn(int endpoint, bool inHle) {
	while (usbInToken[endpoint] >= 0 && !usbInQueue[endpoint].empty()) {
		const u32 reqAddr = usbInQueue[endpoint].front();
		auto req = PSPPointer<UsbdDeviceRequest>::Create(reqAddr);
		const u32 size = req.IsValid() ? req->size : 0;
		if (!req.IsValid() || (size > 0 && !Memory::IsValidRange(req->data, size))) {
			usbInQueue[endpoint].pop_front();
			usbInSent[endpoint] = 0;
			UsbLinkComplete(reqAddr, 0, SCE_KERNEL_ERROR_ILLEGAL_ADDR, inHle);
			continue;
		}

		const u32 sent = usbInSent[endpoint];
		const u32 part = (u32)std::min<s64>(size - sent, usbInToken[endpoint]);
		std::vector<u8> payload(part);
		if (part > 0) {
			Memory::Memcpy(payload.data(), req->data + sent, part, "UsbbdReqSend");
		}
		// The USB address the host knows: the endpoint number plus the direction.
		UsbLinkSend(PspLinkType::IN_DATA, (u8)(endpoint | 0x80), payload);
		usbInToken[endpoint] = -1;
		usbInSent[endpoint] += part;
		if (usbInSent[endpoint] >= size) {
			usbInQueue[endpoint].pop_front();
			usbInSent[endpoint] = 0;
			UsbLinkComplete(reqAddr, size, 0, inHle);
		}
	}
}

// The answer to the control request that waits. Status 0 ok, 1 stall.
static void UsbLinkControlReply(u8 status, const u8 *data, u32 size) {
	std::vector<u8> payload;
	PutU16(payload, usbCtrlId);
	payload.push_back(status);
	if (size > 0) {
		payload.insert(payload.end(), data, data + size);
	}
	UsbLinkSend(PspLinkType::CONTROL_REPLY, 0, payload);
	usbCtrlPending = false;
	usbCtrlData.clear();
}

// The data stage of a host to device control request goes to the driver's receive request on endpoint 0.
static void UsbLinkServeControlRecv(bool inHle) {
	if (!usbCtrlPending || (usbCtrlSetup[0] & 0x80) != 0 || usbCtrlData.empty() || usbPendingRecv[0].empty()) {
		return;
	}
	const u32 reqAddr = usbPendingRecv[0].front().addr;
	usbPendingRecv[0].pop_front();
	auto req = PSPPointer<UsbdDeviceRequest>::Create(reqAddr);
	u32 size = 0;
	if (req.IsValid()) {
		size = std::min<u32>(req->size, (u32)usbCtrlData.size());
		if (size > 0 && !Memory::IsValidRange(req->data, size)) {
			size = 0;
		}
		if (size > 0) {
			Memory::Memcpy(req->data, usbCtrlData.data(), size, "UsbbdReqRecv");
		}
	}
	UsbLinkComplete(reqAddr, size, 0, inHle);
	UsbLinkControlReply(0, nullptr, 0);
}

static void UsbLinkOnControl(const PspLinkMessage &msg) {
	PspUsbDriver *drv = Usbd::getUsbDriver();
	if (msg.payload.size() < 10) {
		return;
	}
	if (usbCtrlPending) {
		WARN_LOG(Log::HLE, "pspcm_manager: control request %d replaced before the driver answered it", usbCtrlId);
	}
	usbCtrlId = msg.payload[0] | (msg.payload[1] << 8);
	memcpy(usbCtrlSetup, &msg.payload[2], sizeof(usbCtrlSetup));
	usbCtrlData.assign(msg.payload.begin() + 10, msg.payload.end());
	usbCtrlPending = true;

	if (usbControlReqAddr == 0) {
		u32 size = sizeof(DeviceRequest);
		u32 addr = kernelMemory.Alloc(size, false, "sceUsb");
		if (addr == 0 || addr == (u32)-1) {
			ERROR_LOG(Log::HLE, "pspcm_manager: no memory for the control request");
			UsbLinkControlReply(1, nullptr, 0);
			return;
		}
		usbControlReqAddr = addr;
	}
	if (drv->recvctl_func == 0) {
		UsbLinkControlReply(1, nullptr, 0);
		return;
	}
	Memory::Memcpy(usbControlReqAddr, usbCtrlSetup, sizeof(DeviceRequest), "UsbControlReq");

	const u8 requestType = usbCtrlSetup[0];
	INFO_LOG(Log::HLE, "pspcm_manager: control %d: %02x %02x, %d bytes of data", usbCtrlId, requestType, usbCtrlSetup[1], (int)usbCtrlData.size());
	UsbLinkCallDriver(drv->recvctl_func, requestType & 0x1f, 0, usbControlReqAddr);
	// Host to device without data: the driver has nothing to take, done. Otherwise its sceUsbbdReqSend (device
	// to host) or sceUsbbdReqRecv (the data of host to device) on endpoint 0 answers.
	if ((requestType & 0x80) == 0 && usbCtrlData.empty()) {
		UsbLinkControlReply(0, nullptr, 0);
	}
}

// usbpspcm.prx registers no descriptor tables (devp and confp are 0, only the interface string is there): the bus
// describes the device it was activated for. These are the descriptors of the product id 0x01cb, "PSP Type D" by
// Sony, with 3 endpoints: bulk IN 1, bulk OUT 2, interrupt IN 3.
static const u8 usbPspcmDevice[] = {
	18, 1, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x4c, 0x05, 0xcb, 0x01, 0x00, 0x01, 1, 2, 0, 1,
};
static const u8 usbPspcmConfig[] = {
	9, 2, 0x27, 0x00, 1, 1, 0, 0xc0, 0x01,                      // configuration
	9, 4, 0, 0, 3, 0xff, 0x01, 0xff, 3,                         // interface, string 3 is the driver's
	7, 5, 0x81, 0x02, 0x40, 0x00, 0x00,                         // bulk IN
	7, 5, 0x02, 0x02, 0x40, 0x00, 0x00,                         // bulk OUT
	7, 5, 0x83, 0x03, 0x08, 0x00, 0x08,                         // interrupt IN
};

static bool UsbReadGuest(u32 addr, void *out, u32 size) {
	if (addr == 0 || !Memory::IsValidRange(addr, size)) {
		return false;
	}
	Memory::Memcpy(out, addr, size, "UsbDescriptor");
	return true;
}

// Strings: 0 is the list of languages, the default string of the driver is the one of its interface.
// The manufacturer and product strings aren't in the driver, the bus gives them.
static bool UsbBuildStringDescriptor(const PspUsbDriver *drv, u32 index, std::vector<u8> &out) {
	if (index == 0) {
		out = { 4, 3, 0x09, 0x04 }; // English (United States)
		return true;
	}

	// The string of the interface of the built-in configuration.
	u8 ifaceString = 0;
	for (size_t pos = 9; pos + 9 <= sizeof(usbPspcmConfig) && usbPspcmConfig[pos] >= 2; pos += usbPspcmConfig[pos]) {
		if (usbPspcmConfig[pos + 1] == 4) {
			ifaceString = usbPspcmConfig[pos + 8];
			break;
		}
	}

	if (index == ifaceString && drv->str != 0) {
		u8 head[2];
		if (UsbReadGuest(drv->str, head, sizeof(head)) && head[1] == 3 && head[0] >= 2 && head[0] <= 0x40) {
			out.resize(head[0]);
			return UsbReadGuest(drv->str, out.data(), head[0]);
		}
		return false;
	}

	const char *text = nullptr;
	if (index == 1) {
		text = "Sony";
	} else if (index == 2) {
		text = "PSP Type D";
	}
	if (!text) {
		return false;
	}
	out = { 0, 3 };
	for (const char *c = text; *c; ++c) {
		out.push_back((u8)*c);
		out.push_back(0);
	}
	out[0] = (u8)out.size();
	return true;
}

// The answer to the host's HELLO: the version and the descriptors, strings in UTF-8 from index 1.
static std::vector<u8> UsbLinkHelloPayload(const PspUsbDriver *drv) {
	std::vector<u8> payload;
	PutU16(payload, PspCmManager::VERSION);
	PutU16(payload, 0);
	PutU16(payload, sizeof(usbPspcmDevice));
	payload.insert(payload.end(), usbPspcmDevice, usbPspcmDevice + sizeof(usbPspcmDevice));
	PutU16(payload, sizeof(usbPspcmConfig));
	payload.insert(payload.end(), usbPspcmConfig, usbPspcmConfig + sizeof(usbPspcmConfig));

	static const u32 stringCount = 3;
	payload.push_back(stringCount);
	for (u32 i = 1; i <= stringCount; i++) {
		std::vector<u8> desc;
		std::string text;
		if (UsbBuildStringDescriptor(drv, i, desc)) {
			for (size_t pos = 2; pos + 1 < desc.size() && pos + 1 < desc[0]; pos += 2) {
				const u16 c = desc[pos] | (desc[pos + 1] << 8);
				text.push_back(c < 0x80 ? (char)c : '?');
			}
		}
		payload.push_back((u8)text.size());
		payload.insert(payload.end(), text.begin(), text.end());
	}
	return payload;
}

static void UsbLinkOnConnect(const PspLinkMessage &hello) {
	PspUsbDriver *drv = Usbd::getUsbDriver();
	if (usbLinkConnected) {
		// The previous host was never seen leaving (or a loaded state had one).
		INFO_LOG(Log::HLE, "pspcm_manager: detaching the driver before the new connection");
		UsbLinkCancelAll(false);
		UsbLinkCallDriver(drv->detach_func, 0, 0, 0);
	}
	usbLinkSession = hello.session;
	usbLinkConnected = true;
	usbLinkConfigured = false;
	for (int i = 0; i < USB_LINK_MAX_ENDPOINTS; ++i) {
		usbInToken[i] = -1;
	}
	UsbLinkSend(PspLinkType::DEVICE_HELLO, 0, UsbLinkHelloPayload(drv));
	INFO_LOG(Log::HLE, "pspcm_manager: host connected (session %d), attaching the driver", usbLinkSession);
	UsbLinkCallDriver(drv->attach_func, USB_LINK_SPEED, 0, 0);
	// Receive requests the driver queued while no host was there.
	for (int i = 1; i < USB_LINK_MAX_ENDPOINTS; ++i) {
		for (const UsbRecvRequest &r : usbPendingRecv[i]) {
			UsbLinkSendCredit(i, r);
		}
	}
}

static void UsbLinkOnDisconnect() {
	PspUsbDriver *drv = Usbd::getUsbDriver();
	if (usbLinkConnected) {
		INFO_LOG(Log::HLE, "pspcm_manager: host disconnected, detaching the driver");
		usbLinkConnected = false;
		usbLinkConfigured = false;
		UsbLinkCancelAll(false);
		UsbLinkCallDriver(drv->detach_func, 0, 0, 0);
	}
}

static void UsbLinkOnMessage(PspLinkMessage &msg) {
	PspUsbDriver *drv = Usbd::getUsbDriver();
	if (!usbLinkConnected) {
		return;
	}
	if (msg.type == PspLinkType::RESET) {
		// A bus reset deconfigures the device, the cable stays in. The session is the new one before the
		// requests are cancelled: what their completion functions queue belongs to it.
		INFO_LOG(Log::HLE, "pspcm_manager: bus reset, session %d", msg.session);
		usbLinkSession = msg.session;
		usbLinkConfigured = false;
		UsbLinkCancelAll(false);
		UsbLinkCallDriver(drv->detach_func, 0, 0, 0);
		UsbLinkCallDriver(drv->attach_func, USB_LINK_SPEED, 0, 0);
		return;
	}
	if (msg.session != usbLinkSession) {
		DEBUG_LOG(Log::HLE, "pspcm_manager: message %02x of session %d dropped (now %d)", (int)msg.type, msg.session, usbLinkSession);
		return;
	}

	const int endpoint = msg.endpoint & 0xf;
	switch (msg.type) {
	case PspLinkType::CONFIGURE: {
		const u8 value = msg.payload.empty() ? 0 : msg.payload[0];
		INFO_LOG(Log::HLE, "pspcm_manager: configuration %d", value);
		if (value == 0) {
			if (usbLinkConfigured) {
				usbLinkConfigured = false;
				UsbLinkCancelAll(false);
				UsbLinkCallDriver(drv->detach_func, 0, 0, 0);
				UsbLinkCallDriver(drv->attach_func, USB_LINK_SPEED, 0, 0);
			}
		} else {
			// Setting a configuration also selects the alternate setting 0 of its interface.
			usbLinkConfigured = true;
			UsbLinkCallDriver(drv->configure_func, USB_LINK_SPEED, 0, 0);
			UsbLinkCallDriver(drv->intf_chang_func, 0, 0, 0); // interfaceNumber, alternateSetting, unk
		}
		break;
	}
	case PspLinkType::SET_INTERFACE:
		if (msg.payload.size() >= 2) {
			INFO_LOG(Log::HLE, "pspcm_manager: interface %d, alternate setting %d", msg.payload[0], msg.payload[1]);
			UsbLinkCallDriver(drv->intf_chang_func, msg.payload[0], msg.payload[1], 0);
		}
		break;
	case PspLinkType::CONTROL:
		UsbLinkOnControl(msg);
		break;
	case PspLinkType::DATA_OUT:
		UsbLinkOnOut(msg);
		break;
	case PspLinkType::IN_TOKEN:
		if (endpoint == 0 || msg.payload.size() < 4) {
			break;
		}
		if (usbInToken[endpoint] >= 0) {
			WARN_LOG(Log::HLE, "pspcm_manager: second IN token for endpoint %d", endpoint);
		}
		usbInToken[endpoint] = GetU32(msg.payload, 0);
		UsbLinkServeIn(endpoint, false);
		break;
	default:
		break;
	}
}

static void UsbLinkPoll(u64 userdata, int cyclesLate) {
	if (!usbLink) {
		return;
	}
	// The driver's functions borrow the current thread. This event can also run in the middle of a reschedule,
	// when that thread waits already: a wakeup during the call would be lost, and the thread would wait forever.
	// On the PSP these calls come from an interrupt, so not while the interrupts are off either.
	if (usbLink->IsRunning() && (__IsInInterrupt() || !__InterruptsEnabled() || KernelIsThreadWaiting(__KernelGetCurThread()))) {
		CoreTiming::ScheduleEvent(usToCycles(USB_LINK_RETRY_US), usbLinkEvent, 0);
		return;
	}
	usbLink->Poll();

	if (usbLink->IsRunning()) {
		CoreTiming::ScheduleEvent(std::max<s64>(usToCycles(USB_LINK_POLL_US) - cyclesLate, 1), usbLinkEvent, 0);
	}
}

static bool UsbLinkStart(bool scheduleEvent = true) {
	if (!UsbLink().Start()) {
		return false;
	}
	if (scheduleEvent && usbLinkEvent != -1) {
		CoreTiming::ScheduleEvent(usToCycles(USB_LINK_POLL_US), usbLinkEvent, 0);
	}
	return true;
}

static void UsbLinkStop() {
	if (usbLink) {
		usbLink->Stop();
	}
	usbLinkConnected = false;
	usbLinkConfigured = false;
	UsbLinkForget();
}


void __UsbInit() {
	usbStarted = false;
	usbConnected = true;
	usbActivated = false;
	waitingThreads.clear();

	usbWaitTimer = CoreTiming::RegisterEvent("UsbWaitTimeout", UsbWaitExecTimeout);
	__RegisterIntrHandler(PSP_USB_INTR, new UsbIntrHandler());
	usbIntrCalls.clear();
	usbLinkEvent = CoreTiming::RegisterEvent("UsbLinkPoll", UsbLinkPoll);
	memset(&sceUsbConfig, 0, sizeof(Usbd::Config));
	usbDriverStarted = false;
	usbControlReqAddr = 0;
	UsbLinkStop();
}
void __UsbShutdown() {
	UsbLinkStop();
}

void __UsbDoState(PointerWrap &p) {
	auto s = p.Section("sceUsb", 1, 4);
	if (!s)
		return;

	if (s >= 2) {
		Do(p, usbStarted);
		Do(p, usbConnected);
	} else {
		usbStarted = false;
		usbConnected = true;
	}
	Do(p, usbActivated);
	if (s >= 3) {
		Do(p, waitingThreads);
		Do(p, usbWaitTimer);
	} else {
		waitingThreads.clear();
		usbWaitTimer = -1;
	}
	CoreTiming::RestoreRegisterEvent(usbWaitTimer, "UsbWaitTimeout", UsbWaitExecTimeout);
	// The link itself (socket, queued packets) isn't part of a savestate, only what the guest was told.
	bool linkRunning = UsbLinkRunning();
	bool guestAttached = usbLinkConnected;
	if (s >= 4) {
		Do(p, usbLinkEvent);
		Do(p, linkRunning);
		Do(p, guestAttached);
		Do(p, sceUsbConfig.pspUsbDriver);
		Do(p, usbDriverStarted);
	} else {
		usbLinkEvent = -1;
		linkRunning = false;
		guestAttached = false;
		// Older states don't have the driver, so the one of this session stays.
		usbDriverStarted = usbStarted && sceUsbConfig.pspUsbDriver.name != 0;
	}
	CoreTiming::RestoreRegisterEvent(usbLinkEvent, "UsbLinkPoll", UsbLinkPoll);

	if (p.mode == PointerWrap::MODE_READ) {
		// The guest is back to the state it was saved in, but the host connection is from now.
		// Close it: the host connects again, and attach/configure/intf_chang run for the new one.
		if (UsbLinkRunning() && !linkRunning) {
			UsbLinkStop();
			if (usbLinkEvent != -1) {
				CoreTiming::RemoveEvent(usbLinkEvent);
			}
		} else if (UsbLinkRunning()) {
			UsbLink().DropClient();
		} else if (linkRunning && !UsbLinkStart(false)) {
			ERROR_LOG(Log::HLE, "pspcm_manager: can't listen for the host after loading");
		}
		UsbLink().ClearInbox();
		// The requests of the loaded state are not known: what the driver waits for comes after the next attach.
		UsbLinkForget();
		usbIntrCalls.clear();
		// The request buffer may not exist in the loaded memory.
		usbControlReqAddr = 0;
		// If the guest was attached, the next connection detaches it before attaching again.
		usbLinkConnected = guestAttached;
		usbLinkConfigured = false;
	}
}

static int sceUsbStart(const char* driverName, u32 argsSize, u32 argsPtr) {
	INFO_LOG(Log::HLE, "sceUsbStart(%s, size=%i, args=%08x)", driverName, argsSize, argsPtr);
	usbStarted = true;
	UsbUpdateState();

	if (Usbd::getUsbDriver()->name != NULL &&
			strcmp(driverName, (const char*)Memory::GetPointerOrException(Usbd::getUsbDriver()->name)) == 0) {
		usbDriverStarted = true;
		if (Usbd::getUsbDriver()->start_func != NULL) {
			u32 args[] = { argsSize, argsPtr };
			hleEnqueueCall(Usbd::getUsbDriver()->start_func, ARRAY_SIZE(args), args);
		}
	}

	return hleLogInfo(Log::HLE, 0);
}

static int sceUsbStop(const char* driverName, u32 argsSize, u32 argsPtr) {
	INFO_LOG(Log::HLE, "sceUsbStop(%s, size=%i, args=%08x)", driverName, argsSize, argsPtr);
	usbStarted = false;
	UsbUpdateState();

	if (Usbd::getUsbDriver()->name != NULL &&
		strcmp(driverName, (const char*)Memory::GetPointerOrException(Usbd::getUsbDriver()->name)) == 0) {
		usbDriverStarted = false;
		if (Usbd::getUsbDriver()->stop_func != NULL) {
			u32 args[] = { argsSize, argsPtr };
			hleEnqueueCall(Usbd::getUsbDriver()->stop_func, ARRAY_SIZE(args), args);
		}
	}

	return hleLogInfo(Log::HLE, 0);
}

static int sceUsbGetState() {
	int state = 0;
	if (!usbStarted) {
		state = 0x80243007;
	} else {
		state = UsbCurrentState();
	}
	return hleLogDebug(Log::HLE, state);
}

static int sceUsbActivate(u32 pid) {
	INFO_LOG(Log::HLE, "sceUsbActivate(0x%04x)", pid);
	usbActivated = true;

	// usbpspcm.prx: the driver is attached when the host connects, see UsbLinkOnConnect.
	const bool isPspcm = pid == 0x01cb;
	if (isPspcm && !UsbLinkRunning() && !UsbLinkStart()) {
		ERROR_LOG(Log::HLE, "pspcm_manager: can't listen for the host");
	}

	UsbUpdateState();

	return hleLogDebug(Log::HLE, 0);
}

static int sceUsbDeactivate() {
	INFO_LOG(Log::HLE, "sceUsbDeactivate()");
	usbActivated = false;
	UsbUpdateState();

	if (UsbLinkRunning()) {
		if (usbLinkConnected && Usbd::getUsbDriver()->detach_func != NULL) {
			UsbLinkCancelAll(true);
			UsbLinkCallDriver(Usbd::getUsbDriver()->detach_func, 0, 0, 0, true);
		}
		UsbLinkStop();
		if (usbLinkEvent != -1) {
			CoreTiming::RemoveEvent(usbLinkEvent);
		}
	}

	return hleLogDebug(Log::HLE, 0);
}

static int sceUsbWaitState(int state, u32 waitMode, u32 timeoutPtr) {
	hleEatCycles(10000);

	if (waitMode >= 2)
		return hleLogError(Log::HLE, SCE_KERNEL_ERROR_ILLEGAL_MODE, "invalid mode");
	if (state == 0)
		return hleLogError(Log::HLE, SCE_KERNEL_ERROR_EVF_ILPAT, "bad state");

	if (UsbMatchState(state, waitMode)) {
		return hleLogDebug(Log::HLE, UsbCurrentState());
	}

	// We'll have to wait as long as it takes.  Cleanup first, just in case.
	HLEKernel::RemoveWaitingThread(waitingThreads, __KernelGetCurThread());
	waitingThreads.push_back(__KernelGetCurThread());

	UsbSetTimeout(PSPPointer<int>::Create(timeoutPtr));
	__KernelWaitCurThread(WAITTYPE_USB, state, waitMode, timeoutPtr, false, "usb state waited");
	return hleLogDebug(Log::HLE, 0, "waiting");
}

static int sceUsbWaitStateCB(int state, u32 waitMode, u32 timeoutPtr) {
	ERROR_LOG_REPORT(Log::HLE, "UNIMPL sceUsbWaitStateCB(%i, %i, %08x)", state, waitMode, timeoutPtr);
	return 0;
}

static int sceUsbstorBootSetCapacity(u32 capacity) {
	// Called by the XMB (1.50, 2.60) and nothing else. Only matters for USB mass storage.
	return hleLogWarning(Log::HLE, 0, "unimplemented");
}

// Purpose unknown - JPCSP names it after its NID and returns 0.
static int sceUsb_8BFC3DE8(u32 arg) {
	return hleLogWarning(Log::sceMisc, 0, "UNIMPL");
}

const HLEFunction sceUsb[] =
{
	{0X8BFC3DE8, &WrapI_U<sceUsb_8BFC3DE8>,          "sceUsb_8BFC3DE8",                         'i', "x"  },
	{0XAE5DE6AF, &WrapI_CUU<sceUsbStart>,            "sceUsbStart",                             'i', "sxx"},
	{0XC2464FA0, &WrapI_CUU<sceUsbStop>,             "sceUsbStop",                              'i', "sxx"},
	{0XC21645A4, &WrapI_V<sceUsbGetState>,           "sceUsbGetState",                          'i', ""   },
	{0X4E537366, nullptr,                            "sceUsbGetDrvList",                        '?', ""   },
	{0X112CC951, nullptr,                            "sceUsbGetDrvState",                       '?', ""   },
	{0X586DB82C, &WrapI_U<sceUsbActivate>,           "sceUsbActivate",                          'i', "x"  },
	{0XC572A9C8, &WrapI_V<sceUsbDeactivate>,         "sceUsbDeactivate",                        'i', ""  },
	{0X5BE0E002, &WrapI_IUU<sceUsbWaitState>,        "sceUsbWaitState",                         'x', "xip"},
	{0X616F2B61, &WrapI_IUU<sceUsbWaitStateCB>,      "sceUsbWaitStateCB",                       'x', "xip"},
	{0X1C360735, nullptr,                            "sceUsbWaitCancel",                        '?', ""   },
};

const HLEFunction sceUsbstor[] =
{
	{0X60066CFE, nullptr,                            "sceUsbstorGetStatus",                     '?', ""   },
};

const HLEFunction sceUsbstorBoot[] =
{
	{0XE58818A8, &WrapI_U<sceUsbstorBootSetCapacity>,"sceUsbstorBootSetCapacity",               'i', "x"  },
	{0X594BBF95, nullptr,                            "sceUsbstorBootSetLoadAddr",               '?', ""   },
	{0X6D865ECD, nullptr,                            "sceUsbstorBootGetDataSize",               '?', ""   },
	{0XA1119F0D, nullptr,                            "sceUsbstorBootSetStatus",                 '?', ""   },
	{0X1F080078, nullptr,                            "sceUsbstorBootRegisterNotify",            '?', ""   },
	{0XA55C9E16, nullptr,                            "sceUsbstorBootUnregisterNotify",          '?', ""   },
};

PspUsbDriver* Usbd::getUsbDriver() {
	return &sceUsbConfig.pspUsbDriver;
}

static bool UsbbdIsQueued(u32 reqAddr) {
	for (int i = 0; i < USB_LINK_MAX_ENDPOINTS; ++i) {
		for (const UsbRecvRequest &r : usbPendingRecv[i]) {
			if (r.addr == reqAddr) {
				return true;
			}
		}
		if (std::find(usbInQueue[i].begin(), usbInQueue[i].end(), reqAddr) != usbInQueue[i].end()) {
			return true;
		}
	}
	return false;
}

// The checks of usb.prx on a request, the same for both directions. Returns 0 or the error.
static u32 UsbbdCheckRequest(const PSPPointer<UsbdDeviceRequest> &req) {
	// It has to be in RAM (cached, uncached or a kernel address). Checked even if the size is 0.
	static const u32 ramSegments = 0x00220202;
	if (((ramSegments >> (req->data >> 27)) & 1) == 0 || (req->size > 0 && !Memory::IsValidRange(req->data, req->size))) {
		return SCE_ERROR_USB_INVALID_ARGUMENT;
	}
	// The PSP looks at returnCode, which is positive while the request waits. Our queues know it even after
	// a disconnect or a loaded state.
	if (UsbbdIsQueued(req.ptr)) {
		return SCE_ERROR_USB_ALREADY;
	}
	if (req->size == 0 && req->isControlRequest == 0) {
		return SCE_ERROR_USB_INVALID_ARGUMENT;
	}
	return 0;
}

static int sceUsbbdReqSend(u32 usbDeviceReqAddr) {
	// All requests of the chain are checked before the first one is sent. They have to be for one endpoint.
	u32 firstEndpoint = 0;
	u32 checkAddr = usbDeviceReqAddr;
	for (int count = 0; count == 0 || (checkAddr != 0 && count < 16); ++count) {
		auto req = PSPPointer<UsbdDeviceRequest>::Create(checkAddr);
		if (!req.IsValid() || !Memory::IsValidRange(req->endpointPtr, sizeof(UsbEndpoint))) {
			return hleLogError(Log::HLE, SCE_ERROR_USB_INVALID_ARGUMENT, "bad request");
		}
		const u32 endpoint = ((const UsbEndpoint *)Memory::GetPointerUnchecked(req->endpointPtr))->endpointAddres;
		if (count == 0) {
			firstEndpoint = endpoint;
		} else if (endpoint != firstEndpoint) {
			return hleLogError(Log::HLE, SCE_ERROR_USB_INVALID_ARGUMENT, "chained requests for different endpoints");
		}
		const u32 error = UsbbdCheckRequest(req);
		if (error != 0) {
			return hleLogError(Log::HLE, error, "request %08x", checkAddr);
		}
		checkAddr = req->nextRequest;
	}

	// Requests can be chained through nextRequest. They're sent in order, and each one completes.
	u32 reqAddr = usbDeviceReqAddr;
	for (int count = 0; reqAddr != 0 && count < 16; ++count) {
		auto req = PSPPointer<UsbdDeviceRequest>::Create(reqAddr);
		req.NotifyRead("sceUsbbdReqSend");
		const u32 next = req->nextRequest;

		const UsbEndpoint *ep = (const UsbEndpoint *)Memory::GetPointerUnchecked(req->endpointPtr);
		const int endpoint = ep->endpointAddres & 0xf;
		const u32 size = req->size;
		DEBUG_LOG(Log::HLE, "sceUsbbdReqSend: ep=0x%02x, sz=0x%x", ep->endpointAddres, size);

		if (endpoint == 0) {
			// The data stage of the device to host control request that waits.
			if (usbCtrlPending && (usbCtrlSetup[0] & 0x80) != 0) {
				const u32 wLength = usbCtrlSetup[6] | (usbCtrlSetup[7] << 8);
				const u32 replySize = std::min(size, wLength);
				UsbLinkControlReply(0, replySize > 0 ? Memory::GetPointerUnchecked(req->data) : nullptr, replySize);
			} else {
				WARN_LOG(Log::HLE, "sceUsbbdReqSend: no control request waits for this reply");
			}
			UsbLinkComplete(reqAddr, size, 0, true);
		} else {
			// Waits for the host's token. It completes when it's sent.
			usbInQueue[endpoint].push_back(reqAddr);
			UsbLinkServeIn(endpoint, true);
		}
		reqAddr = next;
	}
	return hleNoLog(0);
}

static int sceUsbbdReqRecv(u32 usbDeviceReqAddr) {
	auto req = PSPPointer<UsbdDeviceRequest>::Create(usbDeviceReqAddr);
	if (!req.IsValid() || !Memory::IsValidRange(req->endpointPtr, sizeof(UsbEndpoint))) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_INVALID_ARGUMENT, "bad request");
	}
	req.NotifyRead("sceUsbbdReqRecv");

	const UsbEndpoint *ep = (const UsbEndpoint *)Memory::GetPointerUnchecked(req->endpointPtr);
	const int endpoint = ep->endpointAddres & 0xf;

	const u32 error = UsbbdCheckRequest(req);
	if (error != 0) {
		return hleLogError(Log::HLE, error, "request %08x", usbDeviceReqAddr);
	}

	if (endpoint == 0) {
		// The data stage of a host to device control request.
		usbPendingRecv[0].push_back({ usbDeviceReqAddr, 0 });
		UsbLinkServeControlRecv(true);
		return hleLogDebug(Log::HLE, 0, "control data, %d bytes", req->size);
	}

	// The host may send one transfer for it. Without a host, the credit goes out when one connects.
	const UsbRecvRequest r = { usbDeviceReqAddr, ++usbNextCredit };
	usbPendingRecv[endpoint].push_back(r);
	if (usbLinkConnected) {
		UsbLinkSendCredit(endpoint, r);
	}
	return hleLogDebug(Log::HLE, 0, "ep %d, %d bytes, credit %d", endpoint, req->size, r.credit);
}

// Takes a request back before it completed, it completes with the code (usb.prx calls its function at once). A receive
// request on an OUT endpoint takes its credit back. usb.prx returns 0x80243006 for a request in the middle of its
// transfer, which completes later: here a transfer is never in the middle.
static bool UsbbdCancel(u32 reqAddr, u32 code) {
	for (int i = 0; i < USB_LINK_MAX_ENDPOINTS; ++i) {
		auto &pending = usbPendingRecv[i];
		auto it = std::find_if(pending.begin(), pending.end(), [reqAddr](const UsbRecvRequest &r) { return r.addr == reqAddr; });
		if (it != pending.end()) {
			const u32 credit = it->credit;
			pending.erase(it);
			if (i != 0 && usbLinkConnected) {
				std::vector<u8> payload;
				PutU32(payload, credit);
				UsbLinkSend(PspLinkType::REVOKE, (u8)i, payload);
			}
			UsbLinkComplete(reqAddr, 0, code, true);
			return true;
		}
		auto &queue = usbInQueue[i];
		auto inIt = std::find(queue.begin(), queue.end(), reqAddr);
		if (inIt != queue.end()) {
			if (inIt == queue.begin()) {
				usbInSent[i] = 0;
			}
			queue.erase(inIt);
			UsbLinkComplete(reqAddr, 0, code, true);
			return true;
		}
	}
	return false;
}

static int sceUsbbdReqCancel(u32 usbDeviceReqAddr) {
	auto req = PSPPointer<UsbdDeviceRequest>::Create(usbDeviceReqAddr);
	if (!req.IsValid()) {
		return hleLogDebug(Log::HLE, 0, "no request");
	}
	if (req->endpointPtr == 0) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_INVALID_ARGUMENT, "no endpoint");
	}
	if (!UsbbdCancel(usbDeviceReqAddr, USB_REQUEST_CANCELLED)) {
		return hleLogDebug(Log::HLE, 0, "not waiting");
	}
	return hleLogInfo(Log::HLE, 0);
}

static int sceUsbbdReqCancelAll(u32 endpointAddr) {
	if (!Memory::IsValidRange(endpointAddr, sizeof(UsbEndpoint))) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_INVALID_ARGUMENT, "bad endpoint");
	}
	const int endpoint = ((const UsbEndpoint *)Memory::GetPointerUnchecked(endpointAddr))->endpointAddres & 0xf;
	std::vector<u32> requests;
	for (const UsbRecvRequest &r : usbPendingRecv[endpoint]) {
		requests.push_back(r.addr);
	}
	requests.insert(requests.end(), usbInQueue[endpoint].begin(), usbInQueue[endpoint].end());
	for (u32 addr : requests) {
		UsbbdCancel(addr, USB_REQUEST_ALL_CANCELLED);
	}
	return hleLogInfo(Log::HLE, 0, "%d cancelled", (int)requests.size());
}

// Whether the name belongs to the registered driver. usb.prx compares only the length of the registered name.
// It has a list of drivers, we have only the last one.
static bool UsbbdIsRegistered(u32 name) {
	const u32 registered = Usbd::getUsbDriver()->name;
	if (!Memory::IsValidNullTerminatedString(registered) || !Memory::IsValidNullTerminatedString(name)) {
		return false;
	}
	const char *registeredName = Memory::GetCharPointerUnchecked(registered);
	return strncmp(Memory::GetCharPointerUnchecked(name), registeredName, strlen(registeredName)) == 0;
}

static int sceUsbbdRegister(u32 usbDrvAddr) {
	INFO_LOG(Log::HLE, "sceUsbbdRegister(drv=%08x)", usbDrvAddr);
	auto usbDrv = PSPPointer<PspUsbDriver>::Create(usbDrvAddr);
	if (!usbDrv.IsValid() || !Memory::IsValidNullTerminatedString(usbDrv->name) || usbDrv->start_func == 0 || usbDrv->stop_func == 0) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_INVALID_ARGUMENT, "bad driver");
	}
	auto intf = PSPPointer<UsbInterface>::Create(usbDrv->intp);
	// The first interface number (negative: any) plus the number of interfaces, at most 8.
	if (!intf.IsValid() || std::max((int)intf->unk1, 0) + (s64)(int)intf->numInterfaces > 8) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_INVALID_ARGUMENT, "bad interface");
	}
	if (UsbbdIsRegistered(usbDrv->name)) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_ALREADY, "already registered");
	}
	sceUsbConfig.pspUsbDriver = *usbDrv;
	usbDriverStarted = false;
	usbDrv.NotifyRead("sceUsbbdRegister");
	INFO_LOG(Log::HLE, "sceUsbbdRegister name : %s", Memory::GetPointerOrException(Usbd::getUsbDriver()->name));
	return hleNoLog(0);
}

static int sceUsbbdUnregister(u32 usbDrvAddr) {
	INFO_LOG(Log::HLE, "sceUsbbdUnregister(drv=%08x)", usbDrvAddr);
	auto usbDrv = PSPPointer<PspUsbDriver>::Create(usbDrvAddr);
	if (!usbDrv.IsValid()) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_INVALID_ARGUMENT, "bad driver");
	}
	if (!UsbbdIsRegistered(usbDrv->name)) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_NOT_REGISTERED, "not registered");
	}
	if (usbDriverStarted) {
		return hleLogError(Log::HLE, SCE_ERROR_USB_BUSY, "still started");
	}
	memset(&sceUsbConfig.pspUsbDriver, 0, sizeof(PspUsbDriver));
	usbDrv.NotifyRead("sceUsbbdUnregister");
	return hleNoLog(0);
}

const HLEFunction sceUsbBus_driver[] =
{
	{0x23E51D8F, &WrapI_U<sceUsbbdReqSend>,          "sceUsbbdReqSend",                         'i', "x"  },
	{0x913EC15D, &WrapI_U<sceUsbbdReqRecv>,          "sceUsbbdReqRecv",                         'i', "x"  },
	{0x951A24CC, nullptr,                            "sceUsbbdClearFIFO",                       '?', ""   },
	{0xB1644BE7, &WrapI_U<sceUsbbdRegister>,         "sceUsbbdRegister",                        'i', "x"  },
	{0xC1E2A540, &WrapI_U<sceUsbbdUnregister>,       "sceUsbbdUnregister",                      'i', "x"  },
	{0xC5E53685, &WrapI_U<sceUsbbdReqCancelAll>,     "sceUsbbdReqCancelAll",                    'i', "x"  },
	{0xCC57EC9D, &WrapI_U<sceUsbbdReqCancel>,        "sceUsbbdReqCancel",                       'i', "x"  },
	{0xE65441C1, nullptr,                            "sceUsbbdStall",                           '?', ""   },
};

void Register_sceUsb()
{
	RegisterHLEModule("sceUsbstor", ARRAY_SIZE(sceUsbstor), sceUsbstor);
	RegisterHLEModule("sceUsbstorBoot", ARRAY_SIZE(sceUsbstorBoot), sceUsbstorBoot);
	RegisterHLEModule("sceUsb", ARRAY_SIZE(sceUsb), sceUsb);
	RegisterHLEModule("sceUsb_driver", ARRAY_SIZE(sceUsb), sceUsb);
	RegisterHLEModule("sceUsbBus_driver", ARRAY_SIZE(sceUsbBus_driver), sceUsbBus_driver);
}
