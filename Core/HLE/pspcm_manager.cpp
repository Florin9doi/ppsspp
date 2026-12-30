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
#include <cstring>
#include <string>

#include "Common/Log.h"
#include "Core/HLE/pspcm_manager.h"
#include "Common/TimeUtil.h"
#include <Thread/ThreadUtil.h>

#ifdef _WIN32
#include <WinSock2.h>
#include <Ws2tcpip.h>
#undef min
#undef max
#else
#include <sys/select.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <unistd.h>
#define closesocket close
#define SD_BOTH SHUT_RDWR
#endif

PspCmManager::PspCmManager(ConnectFn onConnect, DisconnectFn onDisconnect, MessageFn onMessage)
	: onConnect_(std::move(onConnect)), onDisconnect_(std::move(onDisconnect)), onMessage_(std::move(onMessage)) {
}

PspCmManager::~PspCmManager() {
	Stop();
}

static int StartServer() {
	struct addrinfo hints {};
	struct addrinfo* info;
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_STREAM;
	hints.ai_protocol = IPPROTO_TCP;

	if (getaddrinfo("127.0.0.1", "27015", &hints, &info) != 0)
	{
		ERROR_LOG(Log::HLE, "pspcm_manager: getaddrinfo error");
		return -1;
	}

	int server_socket = socket(info->ai_family, info->ai_socktype, info->ai_protocol);
	if (server_socket == -1)
	{
		ERROR_LOG(Log::HLE, "pspcm_manager: Error creating socket");
		freeaddrinfo(info);
		return -2;
	}

#ifndef _WIN32
	// The port stays in TIME_WAIT after a connection we closed, and the next bind would fail. Not on Windows,
	// where this would share the port with another listener instead.
	int reuse = 1;
	setsockopt(server_socket, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
#endif

	if (bind(server_socket, info->ai_addr, info->ai_addrlen) != 0)
	{
		ERROR_LOG(Log::HLE, "pspcm_manager: Error binding");
		freeaddrinfo(info);
		closesocket(server_socket);
		return -3;
	}
	freeaddrinfo(info);

	if (listen(server_socket, 10) != 0)
	{
		ERROR_LOG(Log::HLE, "pspcm_manager: Error listening");
		closesocket(server_socket);
		return -3;
	}

	return server_socket;
}

#ifdef MSG_NOSIGNAL
static const int SEND_FLAGS = MSG_NOSIGNAL; // a closed host must not raise SIGPIPE
#else
static const int SEND_FLAGS = 0;
#endif

static const u32 HEADER_SIZE = 8;
static const u32 MAX_PAYLOAD = 0x10000;
static const double PING_AFTER = 1.0;
static const double DEAD_AFTER = 5.0;

// Logs at most the first 32 bytes.
static std::string HexDump(const void *buf, size_t len) {
	char arr[3 * 32 + 4] = {};
	int pos = 0;
	for (size_t i = 0; i < len && i < 32; i++) {
		pos += snprintf(arr + pos, sizeof(arr) - pos, "%02x ", ((const unsigned char *)buf)[i]);
	}
	if (len > 32) {
		snprintf(arr + pos, sizeof(arr) - pos, "...");
	}
	return arr;
}

static bool SendAll(int sock, const u8 *data, size_t size) {
	while (size > 0) {
		int ret = (int)send(sock, (const char *)data, (int)size, SEND_FLAGS);
		if (ret <= 0) {
			return false;
		}
		data += ret;
		size -= ret;
	}
	return true;
}

bool PspCmManager::SendOn(int sock, PspLinkType type, u8 endpoint, u16 session, const void *payload, u32 size) {
	std::vector<u8> buf(HEADER_SIZE + size);
	buf[0] = (u8)type;
	buf[1] = endpoint;
	buf[2] = session & 0xff;
	buf[3] = session >> 8;
	for (int i = 0; i < 4; i++) {
		buf[4 + i] = (u8)(size >> (8 * i));
	}
	if (size > 0) {
		memcpy(buf.data() + HEADER_SIZE, payload, size);
	}
	std::lock_guard<std::mutex> guard(sendMutex_);
	if (!SendAll(sock, buf.data(), buf.size())) {
		return false;
	}
	lastSend_ = time_now_d();
	return true;
}

void PspCmManager::Send(PspLinkType type, u8 endpoint, u16 session, const void *payload, u32 size) {
	int client = client_;
	if (client < 0 || pollGeneration_ == 0 || pollGeneration_ != generation_) {
		DEBUG_LOG(Log::HLE, "pspcm_manager: no host, %02x dropped", (int)type);
		return;
	}
	if (type != PspLinkType::DEVICE_PING && type != PspLinkType::DEVICE_PONG) {
		DEBUG_LOG(Log::HLE, "pspcm_manager: >> %02x ep=%02x s=%d %d [%s]", (int)type, endpoint, session, size, HexDump(payload, size).c_str());
	}
	// A failure is seen by the socket thread, its receive ends.
	SendOn(client, type, endpoint, session, payload, size);
}

void PspCmManager::Push(Msg &&msg) {
	std::lock_guard<std::mutex> guard(mutex_);
	inbox_.push_back(std::move(msg));
}

// Closes the connection to the host, if there is one, and tells the CPU thread.
void PspCmManager::DropClient(const char *reason) {
	// Whoever closes the socket first takes it out of client_.
	int open = client_.exchange(-1);
	if (open >= 0) {
		if (reason) {
			INFO_LOG(Log::HLE, "pspcm_manager: closing the connection: %s", reason);
		}
		shutdown(open, SD_BOTH);
		closesocket(open);
		Msg msg{ MsgType::DISCONNECTED };
		msg.generation = generation_;
		Push(std::move(msg));
	}
}

static void ReadHeader(const u8 *p, PspLinkMessage &msg, u32 &size) {
	msg.type = (PspLinkType)p[0];
	msg.endpoint = p[1];
	msg.session = p[2] | (p[3] << 8);
	size = p[4] | (p[5] << 8) | (p[6] << 16) | ((u32)p[7] << 24);
}

static bool IsHostMessage(PspLinkType type) {
	switch (type) {
	case PspLinkType::RESET:
	case PspLinkType::CONFIGURE:
	case PspLinkType::SET_INTERFACE:
	case PspLinkType::CONTROL:
	case PspLinkType::DATA_OUT:
	case PspLinkType::IN_TOKEN:
		return true;
	default:
		return false;
	}
}

// Socket thread: nothing in here may touch PSP memory or the kernel.
void PspCmManager::Thread() {
	SetCurrentThreadName("PSLinkThread");

	std::vector<u8> stream;
	int streamOwner = -1;

	while (running_) {
		int server = server_;
		int client = client_;
		if (server < 0) {
			break;
		}
		if (client != streamOwner) {
			stream.clear();
			streamOwner = client;
		}

		fd_set readSet;
		FD_ZERO(&readSet);
		FD_SET(server, &readSet);
		int maxFd = server;
		if (client >= 0) {
			FD_SET(client, &readSet);
			maxFd = std::max(maxFd, client);
		}
		// A timeout for the pings, and so that a stop is noticed even if closing the sockets doesn't wake the select.
		struct timeval timeout = { 0, 100 * 1000 };
		int ready = select(maxFd + 1, &readSet, NULL, NULL, &timeout);
		if (!running_) {
			break;
		}
		if (ready < 0) {
			// A socket closed by a stop or a DropClient, or a real error.
			if (server_ < 0) {
				break;
			}
			if (client_ != client) {
				continue;
			}
			ERROR_LOG(Log::HLE, "pspcm_manager: select failed");
			DropClient("select failed");
			continue;
		}

		const double now = time_now_d();
		if (client >= 0 && client_ == client) {
			if (now - lastRecv_ > DEAD_AFTER) {
				DropClient("nothing from the host for 5 s");
				continue;
			}
			if (now - lastSend_ > PING_AFTER) {
				SendOn(client, PspLinkType::DEVICE_PING, 0, 0, nullptr, 0);
			}
		}

		if (ready > 0 && FD_ISSET(server, &readSet)) {
			int newClient = accept(server, NULL, NULL);
			if (newClient < 0) {
				if (running_) {
					ERROR_LOG(Log::HLE, "pspcm_manager: Error accepting");
				}
				break;
			}
			int noDelay = 1;
			setsockopt(newClient, IPPROTO_TCP, TCP_NODELAY, (const char *)&noDelay, sizeof(noDelay));
#if defined(SO_NOSIGPIPE)
			int noSigpipe = 1;
			setsockopt(newClient, SOL_SOCKET, SO_NOSIGPIPE, &noSigpipe, sizeof(noSigpipe));
#endif
			if (client_ >= 0 && now - lastRecv_ <= DEAD_AFTER) {
				// One cable: a second host waits until this one is gone.
				DEBUG_LOG(Log::HLE, "pspcm_manager: another host is connected, BUSY");
				SendOn(newClient, PspLinkType::BUSY, 0, 0, nullptr, 0);
				shutdown(newClient, SD_BOTH);
				closesocket(newClient);
				continue;
			}
			// The old host is dead (or there was none).
			DropClient("a new host replaces it");
			if (!running_) {
				closesocket(newClient);
				break;
			}
			helloSeen_ = false;
			lastRecv_ = now;
			lastSend_ = now;
			generation_++;
			client_ = newClient;
			INFO_LOG(Log::HLE, "pspcm_manager: host connected, waiting for its HELLO");
			continue;
		}

		if (ready <= 0 || client < 0 || !FD_ISSET(client, &readSet)) {
			continue;
		}

		u8 recvbuf[4096];
		int recvLen = recv(client, (char *)recvbuf, sizeof(recvbuf), 0);
		if (recvLen <= 0) {
			if (client_ == client) {
				ERROR_LOG(Log::HLE, "pspcm_manager: Connection closed (%d)", recvLen);
				DropClient();
			}
			continue;
		}
		lastRecv_ = now;
		stream.insert(stream.end(), recvbuf, recvbuf + recvLen);

		size_t pos = 0;
		bool failed = false;
		while (!failed && stream.size() - pos >= HEADER_SIZE) {
			Msg msg{ MsgType::MESSAGE };
			msg.generation = generation_;
			u32 size;
			ReadHeader(stream.data() + pos, msg.msg, size);
			if (size > MAX_PAYLOAD) {
				static const char text[] = "\0\0message too long";
				SendOn(client, PspLinkType::PROTOCOL_ERROR, 0, 0, text, sizeof(text) - 1);
				DropClient("message too long");
				failed = true;
				break;
			}
			if (stream.size() - pos < HEADER_SIZE + size) {
				break; // the rest comes later
			}
			msg.msg.payload.assign(stream.begin() + pos + HEADER_SIZE, stream.begin() + pos + HEADER_SIZE + size);
			pos += HEADER_SIZE + size;
			PspLinkMessage &m = msg.msg;

			if (!helloSeen_) {
				const u16 version = m.payload.size() >= 2 ? (m.payload[0] | (m.payload[1] << 8)) : 0;
				if (m.type != PspLinkType::HELLO || version != VERSION) {
					static const char text[] = "\x01\0expected HELLO version 1";
					SendOn(client, PspLinkType::PROTOCOL_ERROR, 0, 0, text, sizeof(text) - 1);
					DropClient("no HELLO of version 1");
					failed = true;
					break;
				}
				helloSeen_ = true;
				std::string name(m.payload.begin() + std::min<size_t>(4, m.payload.size()), m.payload.end());
				INFO_LOG(Log::HLE, "pspcm_manager: HELLO from '%s', session %d", name.c_str(), m.session);
				msg.type = MsgType::CONNECTED;
				Push(std::move(msg));
				continue;
			}

			switch (m.type) {
			case PspLinkType::PING:
				SendOn(client, PspLinkType::DEVICE_PONG, 0, 0, nullptr, 0);
				break;
			case PspLinkType::PONG:
				break;
			default:
				if (!IsHostMessage(m.type)) {
					static const char text[] = "\x02\0unexpected message";
					SendOn(client, PspLinkType::PROTOCOL_ERROR, 0, 0, text, sizeof(text) - 1);
					ERROR_LOG(Log::HLE, "pspcm_manager: unexpected message %02x", (int)m.type);
					DropClient("protocol error");
					failed = true;
					break;
				}
				DEBUG_LOG(Log::HLE, "pspcm_manager: << %02x ep=%02x s=%d %d [%s]", (int)m.type, m.endpoint, m.session, (int)m.payload.size(), HexDump(m.payload.data(), m.payload.size()).c_str());
				Push(std::move(msg));
				break;
			}
		}
		if (failed) {
			stream.clear();
		} else {
			stream.erase(stream.begin(), stream.begin() + pos);
		}
	}

	DropClient();
	INFO_LOG(Log::HLE, "pspcm_manager: PSLinkThread ended");
}

bool PspCmManager::Start() {
	if (thread_.joinable()) {
		thread_.join();
	}
	// Listening before the thread starts, so a stop can't miss the server socket.
	server_ = StartServer();
	if (server_ < 0) {
		return false;
	}
	running_ = true;
	thread_ = std::thread(&PspCmManager::Thread, this);
	return true;
}

void PspCmManager::Stop() {
	running_ = false;
	int client = client_.exchange(-1);
	if (client >= 0) {
		shutdown(client, SD_BOTH);
		closesocket(client);
	}
	int server = server_.exchange(-1);
	if (server >= 0) {
		shutdown(server, SD_BOTH);
		closesocket(server);
	}
	if (thread_.joinable()) {
		thread_.join();
	}
	ClearInbox();
}

void PspCmManager::ClearInbox() {
	std::lock_guard<std::mutex> guard(mutex_);
	inbox_.clear();
	pollGeneration_ = 0;
}

void PspCmManager::Poll() {
	std::deque<Msg> msgs;
	{
		std::lock_guard<std::mutex> guard(mutex_);
		msgs.swap(inbox_);
	}
	for (Msg &msg : msgs) {
		switch (msg.type) {
		case MsgType::CONNECTED:
			pollGeneration_ = msg.generation;
			onConnect_(msg.msg);
			break;
		case MsgType::DISCONNECTED:
			// Only a connection that was reported (its HELLO came) is ended.
			if (msg.generation == pollGeneration_) {
				pollGeneration_ = 0;
				onDisconnect_();
			}
			break;
		case MsgType::MESSAGE:
			if (msg.generation == pollGeneration_) {
				onMessage_(msg.msg);
			}
			break;
		}
	}
}
