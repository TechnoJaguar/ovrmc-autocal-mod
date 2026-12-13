// Receives the MotionSender's game-telemetry packets (DiRT Rally 2.0 or SRS API) on a UDP port and
// hands them to a callback: the "motion software" side of the rig simulator and of --demo.
// Header-only, plain Winsock.
#pragma once
#include <winsock2.h>
#include <ws2tcpip.h>

#include <atomic>
#include <functional>
#include <thread>

#include "motion_packets.h"

namespace ovrmc::wizard {

class UdpTelemetryListener {
public:
	~UdpTelemetryListener() { stop(); }

	// Binds 127.0.0.1:port. False if the port is taken (e.g. by real motion software).
	bool start(uint16_t port, std::function<void(const MotionCommand&)> onCommand) {
		stop();
		WSADATA data;
		if (WSAStartup(MAKEWORD(2, 2), &data) != 0) return false;
		wsa_ = true;
		socket_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
		if (socket_ == INVALID_SOCKET) return false;
		BOOL exclusive = TRUE;
		setsockopt(socket_, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&exclusive), sizeof(exclusive));
		sockaddr_in address{};
		address.sin_family = AF_INET;
		address.sin_port = htons(port);
		address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
		if (bind(socket_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
			closesocket(socket_);
			socket_ = INVALID_SOCKET;
			return false;
		}
		DWORD timeout = 100; // ms, so the thread notices stop()
		setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
		running_.store(true);
		thread_ = std::thread([this, callback = std::move(onCommand)] {
			uint8_t buffer[1024];
			while (running_.load(std::memory_order_relaxed)) {
				const int n = recv(socket_, reinterpret_cast<char*>(buffer), sizeof(buffer), 0);
				if (n <= 0) continue;
				MotionCommand command;
				if (parseDirtPacket(buffer, static_cast<size_t>(n), command) || parseSrsPacket(buffer, static_cast<size_t>(n), command)) {
					packets_.fetch_add(1, std::memory_order_relaxed);
					callback(command);
				}
			}
		});
		return true;
	}

	void stop() {
		running_.store(false);
		if (thread_.joinable()) thread_.join();
		if (socket_ != INVALID_SOCKET) closesocket(socket_);
		socket_ = INVALID_SOCKET;
		if (wsa_) WSACleanup();
		wsa_ = false;
	}

	uint64_t packets() const { return packets_.load(); }

private:
	SOCKET socket_ = INVALID_SOCKET;
	bool wsa_ = false;
	std::atomic<bool> running_{false};
	std::atomic<uint64_t> packets_{0};
	std::thread thread_;
};

} // namespace ovrmc::wizard
