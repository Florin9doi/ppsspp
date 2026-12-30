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

#include <atomic>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include "Common/CommonTypes.h"

// The PSP link protocol, version 1: the PSP is a USB device of an emulated host (PCSX2) over TCP.
// Every message is an 8 byte header (type, endpoint, session, payload length, little endian) and the payload.
// What crosses the link is whole transfers, credits and events, never single USB packets:
//  - The host's HELLO is answered with the descriptors. One connection is one cable plugged in.
//  - The session numbers a USB session (bus reset to bus reset). The host picks it, in HELLO and RESET.
//    Messages of another session are dropped, that's how a reset discards what was in flight.
//  - DATA_OUT (host to PSP): each sceUsbbdReqRecv sends a CREDIT (id, size). The host sends one transfer per credit
//    (DATA_OUT with the credit id) and NAKs its guest while it has none. A transfer fills exactly one request.
//  - IN (PSP to host): the host sends an IN_TOKEN when its guest wants data, the oldest sceUsbbdReqSend of
//    that endpoint answers it (IN_DATA).
//  - Control requests carry an id, the reply names it.
//  - PING after 1 s without sending, a peer silent for 5 s is dead.
// The full description is devtools/pspcm/PROTOCOL.md in the PCSX2 tree.
enum class PspLinkType : u8 {
	// host to device
	HELLO = 0x01,
	RESET = 0x02,
	CONFIGURE = 0x03,
	SET_INTERFACE = 0x04,
	CONTROL = 0x05,
	DATA_OUT = 0x06,
	IN_TOKEN = 0x07,
	PING = 0x0E,
	PONG = 0x0F,
	// device to host
	DEVICE_HELLO = 0x81,
	BUSY = 0x82,
	PROTOCOL_ERROR = 0x83,
	CONTROL_REPLY = 0x85,
	CREDIT = 0x86,
	REVOKE = 0x87,
	IN_DATA = 0x88,
	DEVICE_PING = 0x8E,
	DEVICE_PONG = 0x8F,
};

struct PspLinkMessage {
	PspLinkType type = PspLinkType::PING;
	u8 endpoint = 0;
	u16 session = 0;
	std::vector<u8> payload;
};

// The TCP server the host connects to. The socket thread receives, checks HELLO's version, answers a second
// host with BUSY and PING with PONG by itself, and queues the rest. Poll() runs on the thread that owns the PSP
// (the CPU thread) and calls the functions for what was queued.
class PspCmManager {
public:
	static const u16 VERSION = 1;

	// hello: the host's HELLO, its version already checked.
	using ConnectFn = std::function<void(const PspLinkMessage &hello)>;
	using DisconnectFn = std::function<void()>;
	using MessageFn = std::function<void(PspLinkMessage &msg)>;

	PspCmManager(ConnectFn onConnect, DisconnectFn onDisconnect, MessageFn onMessage);
	~PspCmManager();

	// Listens and starts the socket thread.
	bool Start();
	// Closes everything, forgets what was queued.
	void Stop();
	bool IsRunning() const { return running_; }
	// Closes the connection of the host, if there is one. The host connects again.
	void DropClient() { DropClient(nullptr); }

	// Calls the functions for what the socket thread queued. CPU thread.
	void Poll();
	// Also forgets the connection Poll reported: nothing is sent until the next one.
	void ClearInbox();

	// To the host whose connection Poll reported last. Dropped if that one is gone: a new host never gets
	// what was meant for the old one. CPU thread.
	void Send(PspLinkType type, u8 endpoint, u16 session, const void *payload, u32 size);
	void Send(PspLinkType type, u8 endpoint, u16 session, const std::vector<u8> &payload) {
		Send(type, endpoint, session, payload.data(), (u32)payload.size());
	}

private:
	enum class MsgType { CONNECTED, DISCONNECTED, MESSAGE };
	struct Msg {
		MsgType type;
		u32 generation = 0;
		PspLinkMessage msg;
	};

	void Push(Msg &&msg);
	void Thread();
	bool SendOn(int sock, PspLinkType type, u8 endpoint, u16 session, const void *payload, u32 size);
	void DropClient(const char *reason);

	ConnectFn onConnect_;
	DisconnectFn onDisconnect_;
	MessageFn onMessage_;

	std::atomic<bool> running_{false};
	std::thread thread_;
	std::atomic<int> server_{-1};
	std::atomic<int> client_{-1};
	// Counts the connections, what belongs to one is never given to another.
	std::atomic<u32> generation_{0};
	// Whether the host of the current connection sent its HELLO (the CPU thread was told about it).
	std::atomic<bool> helloSeen_{false};
	// The connection Poll reported last, 0 for none (CPU thread).
	u32 pollGeneration_ = 0;
	std::atomic<double> lastSend_{0.0};
	std::atomic<double> lastRecv_{0.0};

	std::mutex sendMutex_;
	std::mutex mutex_;
	std::deque<Msg> inbox_;
};
