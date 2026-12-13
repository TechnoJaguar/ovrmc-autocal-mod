#include "ovrmc_client.h"
#include "client_internal.h"

#include <cstddef>
#include <cstring>
#include <mutex>

#include <windows.h>

namespace ovrmc {

namespace {

std::mutex g_namesMutex;
std::wstring g_mappingName = kControlMappingName;
std::wstring g_mutexName = kControlMutexName;

std::string lastErrorText(const char* what, DWORD code) {
	return std::string(what) + " (error " + std::to_string(code) + ")";
}

void setError(std::string* error, std::string text) {
	if (error) *error = std::move(text);
}

// Seqlock reads spin at most this many times (the driver's write section is a single memcpy).
constexpr int kStatusReadRetries = 2000;

} // namespace

namespace detail {
void setChannelNamesForTesting(const wchar_t* mappingName, const wchar_t* mutexName) {
	std::lock_guard lock(g_namesMutex);
	g_mappingName = mappingName ? mappingName : kControlMappingName;
	g_mutexName = mutexName ? mutexName : kControlMutexName;
}
} // namespace detail

struct Client::Impl {
	HANDLE mapping = nullptr;
	HANDLE mutex = nullptr;
	HANDLE process = nullptr; // driver process (SYNCHRONIZE), nullptr if it could not be opened
	ControlBlock* block = nullptr;

	// driverAlive() bookkeeping
	mutable std::mutex aliveMutex;
	mutable uint64_t lastCounter = 0;
	mutable ULONGLONG lastChangeTick = 0;

	~Impl() { close(); }

	void close() {
		if (block) UnmapViewOfFile(block);
		if (mapping) CloseHandle(mapping);
		if (mutex) CloseHandle(mutex);
		if (process) CloseHandle(process);
		block = nullptr;
		mapping = mutex = process = nullptr;
	}

	// False only if the driver process is known to have exited.
	bool processRunning() const {
		return !process || WaitForSingleObject(process, 0) == WAIT_TIMEOUT;
	}
};

Client::Client() : impl_(std::make_unique<Impl>()) {}
Client::~Client() = default;

bool Client::connect(std::string* error) {
	disconnect();

	std::wstring mappingName, mutexName;
	{
		std::lock_guard lock(g_namesMutex);
		mappingName = g_mappingName;
		mutexName = g_mutexName;
	}

	Impl& d = *impl_;
	d.mapping = OpenFileMappingW(FILE_MAP_READ | FILE_MAP_WRITE, FALSE, mappingName.c_str());
	if (!d.mapping) {
		const DWORD code = GetLastError();
		setError(error, code == ERROR_FILE_NOT_FOUND ? std::string("driver is not running (control channel not found)")
		                                             : lastErrorText("cannot open the driver's control channel", code));
		return false;
	}

	// Map whatever the driver created, then validate before trusting sizeof(ControlBlock).
	void* view = MapViewOfFile(d.mapping, FILE_MAP_READ | FILE_MAP_WRITE, 0, 0, 0);
	if (!view) {
		setError(error, lastErrorText("cannot map the driver's control channel", GetLastError()));
		d.close();
		return false;
	}
	d.block = static_cast<ControlBlock*>(view);

	MEMORY_BASIC_INFORMATION info{};
	const size_t mappedSize = VirtualQuery(view, &info, sizeof(info)) ? info.RegionSize : 0;
	const size_t headerSize = offsetof(ControlBlock, commands);
	std::string problem;
	if (mappedSize < headerSize) {
		problem = "control channel is too small";
	} else if (d.block->magic != kProtocolMagic) {
		problem = "control channel has an unexpected signature (driver still starting?)";
	} else if (d.block->version != kProtocolVersion) {
		problem = "protocol version mismatch: driver uses version " + std::to_string(d.block->version) +
		          ", this client version " + std::to_string(kProtocolVersion);
	} else if (d.block->size != sizeof(ControlBlock) || mappedSize < sizeof(ControlBlock)) {
		problem = "control channel size mismatch: driver " + std::to_string(d.block->size) + " bytes, client " +
		          std::to_string(sizeof(ControlBlock)) + " bytes";
	}
	if (!problem.empty()) {
		setError(error, std::move(problem));
		d.close();
		return false;
	}

	// The mapping outlives the driver while any other client keeps it open, so check the owner too.
	const DWORD pid = d.block->driverPid;
	if (pid != 0) {
		d.process = OpenProcess(SYNCHRONIZE, FALSE, pid);
		const bool gone = d.process ? WaitForSingleObject(d.process, 0) != WAIT_TIMEOUT
		                            : GetLastError() == ERROR_INVALID_PARAMETER; // no such process
		if (gone) {
			setError(error, "driver is not running (stale control channel left by process " + std::to_string(pid) + ")");
			d.close();
			return false;
		}
	}

	d.mutex = CreateMutexW(nullptr, FALSE, mutexName.c_str());
	if (!d.mutex) d.mutex = OpenMutexW(SYNCHRONIZE | MUTEX_MODIFY_STATE, FALSE, mutexName.c_str());
	if (!d.mutex) {
		setError(error, lastErrorText("cannot open the control channel mutex", GetLastError()));
		d.close();
		return false;
	}

	{
		std::lock_guard lock(d.aliveMutex);
		d.lastCounter = d.block->status.statusCounter;
		d.lastChangeTick = GetTickCount64();
	}
	return true;
}

void Client::disconnect() { impl_->close(); }

bool Client::connected() const { return impl_->block != nullptr; }

bool Client::status(Status& out) const {
	const Impl& d = *impl_;
	if (!d.block || !d.processRunning()) return false;
	volatile long* seq = &d.block->statusSeq;
	for (int attempt = 0; attempt < kStatusReadRetries; ++attempt) {
		const long before = *seq;
		if ((before & 1) == 0) {
			std::memcpy(&out, &d.block->status, sizeof(Status));
			MemoryBarrier();
			if (*seq == before) return true;
		}
		if ((attempt & 15) == 15) SwitchToThread();
		else YieldProcessor();
	}
	return false; // writer died mid-update or is starving us
}

bool Client::driverAlive(unsigned staleMs) const {
	const Impl& d = *impl_;
	if (!d.block || !d.processRunning()) return false;
	const uint64_t counter = d.block->status.statusCounter; // aligned 64-bit read, atomic on x64
	const ULONGLONG now = GetTickCount64();
	std::lock_guard lock(d.aliveMutex);
	if (counter != d.lastCounter) {
		d.lastCounter = counter;
		d.lastChangeTick = now;
		return true;
	}
	return now - d.lastChangeTick <= staleMs;
}

bool Client::sendAction(Action action, bool fast, unsigned timeoutMs) {
	if (action == Action::None || static_cast<uint32_t>(action) >= static_cast<uint32_t>(Action::Count)) return false;
	Command c{};
	c.type = static_cast<uint32_t>(CommandType::Action);
	c.action = static_cast<uint32_t>(action);
	c.flags = fast ? 1u : 0u;
	return send(c, timeoutMs);
}

bool Client::setActive(bool active, unsigned timeoutMs) {
	Command c{};
	c.type = static_cast<uint32_t>(CommandType::SetActive);
	c.value = active ? 1.0 : 0.0;
	return send(c, timeoutMs);
}

bool Client::sendAutocal(AutocalCommand command, bool lockReference, unsigned timeoutMs) {
	if (command < AutocalCommand::Start || command >= AutocalCommand::Count) return false;
	Command c{};
	c.type = static_cast<uint32_t>(CommandType::Autocal);
	c.action = static_cast<uint32_t>(command);
	c.flags = lockReference ? 1u : 0u;
	return send(c, timeoutMs);
}

bool Client::setValue(const std::string& key, const std::string& value, unsigned timeoutMs) {
	Command c{};
	c.type = static_cast<uint32_t>(CommandType::SetValue);
	if (key.empty() || key.find('=') != std::string::npos) return false;
	if (key.find('\0') != std::string::npos || value.find('\0') != std::string::npos) return false;
	const std::string text = key + "=" + value;
	if (text.size() >= sizeof(c.text)) return false; // must stay NUL-terminated
	std::memcpy(c.text, text.data(), text.size());
	return send(c, timeoutMs);
}

bool Client::send(const Command& command, unsigned timeoutMs) {
	Impl& d = *impl_;
	if (!d.block || !d.mutex || !d.processRunning()) return false;

	const DWORD wait = WaitForSingleObject(d.mutex, timeoutMs);
	// WAIT_ABANDONED: another client died while holding the mutex. We own it now, and the queue is
	// still consistent because writeIndex is only advanced after a slot is completely written.
	if (wait != WAIT_OBJECT_0 && wait != WAIT_ABANDONED) return false;

	bool sent = false;
	const uint32_t write = static_cast<uint32_t>(d.block->writeIndex);
	const uint32_t read = static_cast<uint32_t>(d.block->readIndex);
	if (write - read < kCommandSlots) { // also false for a corrupt (read ahead of write) queue
		std::memcpy(&d.block->commands[write % kCommandSlots], &command, sizeof(Command));
		InterlockedIncrement(&d.block->writeIndex); // full barrier: publishes the slot to the driver
		sent = true;
	}
	ReleaseMutex(d.mutex);
	return sent;
}

} // namespace ovrmc
