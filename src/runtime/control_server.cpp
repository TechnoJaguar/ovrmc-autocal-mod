// Driver side of the shared-memory control channel described in shared/protocol.h.
#include "runtime.h"
#include "runtime_internal.h"
#include "../shared/log.h"

#include <cmath>
#include <cstring>

#include <windows.h>
#include <sddl.h>

namespace ovrmc {

namespace {

const wchar_t* g_mappingName = kControlMappingName;
const wchar_t* g_mutexName = kControlMutexName;

// Access for everybody who can reach the session-local namespace, and a medium integrity label so a
// non-elevated client can still write if the driver host happens to run elevated.
struct SecurityAttributes {
	SECURITY_ATTRIBUTES sa{};
	PSECURITY_DESCRIPTOR sd = nullptr;
	explicit SecurityAttributes(const wchar_t* sddl) {
		if (ConvertStringSecurityDescriptorToSecurityDescriptorW(sddl, SDDL_REVISION_1, &sd, nullptr)) {
			sa.nLength = sizeof(sa);
			sa.lpSecurityDescriptor = sd;
			sa.bInheritHandle = FALSE;
		} else {
			sd = nullptr;
		}
	}
	~SecurityAttributes() {
		if (sd) LocalFree(sd);
	}
	SecurityAttributes(const SecurityAttributes&) = delete;
	SecurityAttributes& operator=(const SecurityAttributes&) = delete;
	SECURITY_ATTRIBUTES* get() { return sd ? &sa : nullptr; }
};

const wchar_t* const kSddlVariants[] = {
	L"D:(A;;GA;;;SY)(A;;GA;;;BA)(A;;GA;;;AU)S:(ML;;NW;;;ME)",
	L"D:(A;;GA;;;SY)(A;;GA;;;BA)(A;;GA;;;AU)",
	nullptr, // default security of the process
};

bool validCommand(Command& c) {
	c.text[sizeof(c.text) - 1] = '\0';
	// nothing after the terminator, no control characters
	const size_t len = std::strlen(c.text);
	std::memset(c.text + len, 0, sizeof(c.text) - len);
	for (size_t i = 0; i < len; ++i) {
		const unsigned char ch = static_cast<unsigned char>(c.text[i]);
		if (ch < 0x20 || ch == 0x7f) return false;
	}
	c.reserved = 0;
	switch (static_cast<CommandType>(c.type)) {
	case CommandType::Action:
		if (c.action == static_cast<uint32_t>(Action::None) || c.action >= static_cast<uint32_t>(Action::Count)) return false;
		c.flags &= 1u;
		if (!std::isfinite(c.value)) c.value = 0;
		return true;
	case CommandType::SetValue: {
		const char* eq = std::strchr(c.text, '=');
		if (!eq || eq == c.text) return false; // needs "key=value"
		c.action = 0;
		if (!std::isfinite(c.value)) c.value = 0;
		return true;
	}
	case CommandType::SetActive:
		if (!std::isfinite(c.value)) return false;
		c.action = 0;
		return true;
	case CommandType::Autocal:
		if (c.action == 0 || c.action >= static_cast<uint32_t>(AutocalCommand::Count)) return false;
		c.flags &= 1u;
		if (!std::isfinite(c.value)) c.value = 0;
		return true;
	default:
		return false;
	}
}

} // namespace

namespace detail {
void setControlNamesForTest(const wchar_t* mappingName, const wchar_t* mutexName) {
	g_mappingName = mappingName ? mappingName : kControlMappingName;
	g_mutexName = mutexName ? mutexName : kControlMutexName;
}
} // namespace detail

struct ControlServer::Impl {
	HANDLE mapping = nullptr;
	HANDLE mutex = nullptr;
	ControlBlock* block = nullptr;
	// The server's own indices are authoritative; the shared copies are only published, never trusted.
	uint32_t readIndex = 0;
	uint32_t statusSeq = 0;
	uint64_t statusCounter = 0;
	ULONGLONG lastWarn = 0;

	void close() {
		if (block) UnmapViewOfFile(block);
		if (mapping) CloseHandle(mapping);
		if (mutex) CloseHandle(mutex);
		block = nullptr;
		mapping = nullptr;
		mutex = nullptr;
	}
};

ControlServer::ControlServer() : impl_(std::make_unique<Impl>()) {}

ControlServer::~ControlServer() { close(); }

bool ControlServer::open(std::string* error) {
	Impl& d = *impl_;
	d.close();
	const auto fail = [&](const char* what) {
		const DWORD code = GetLastError();
		d.close();
		if (error) {
			try {
				*error = std::string(what) + " failed (error " + std::to_string(code) + ")";
			} catch (...) {
			}
		}
		return false;
	};

	bool existed = false;
	for (const wchar_t* sddl : kSddlVariants) {
		SecurityAttributes sec(sddl ? sddl : L"");
		SECURITY_ATTRIBUTES* sa = sddl ? sec.get() : nullptr;
		if (sddl && !sa) continue;
		SetLastError(0);
		d.mapping = CreateFileMappingW(INVALID_HANDLE_VALUE, sa, PAGE_READWRITE, 0, static_cast<DWORD>(sizeof(ControlBlock)), g_mappingName);
		if (!d.mapping) continue;
		existed = GetLastError() == ERROR_ALREADY_EXISTS;
		d.mutex = CreateMutexW(sa, FALSE, g_mutexName);
		break;
	}
	if (!d.mapping) return fail("creating the control mapping");
	if (!d.mutex) return fail("creating the control mutex");

	d.block = static_cast<ControlBlock*>(MapViewOfFile(d.mapping, FILE_MAP_READ | FILE_MAP_WRITE, 0, 0, sizeof(ControlBlock)));
	if (!d.block) return fail("mapping the control block");
	MEMORY_BASIC_INFORMATION info{};
	if (!VirtualQuery(d.block, &info, sizeof(info)) || info.RegionSize < sizeof(ControlBlock)) {
		SetLastError(ERROR_INCORRECT_SIZE);
		return fail("checking the control block size");
	}

	// (Re)initialise. A mapping left over from an earlier instance (kept alive by a client) is reused:
	// clients are kept out with the mutex and by clearing the magic while the block is rebuilt.
	const DWORD wait = WaitForSingleObject(d.mutex, 200);
	const bool locked = wait == WAIT_OBJECT_0 || wait == WAIT_ABANDONED;
	ControlBlock* b = d.block;
	b->magic = 0;
	MemoryBarrier();
	d.statusSeq = (static_cast<uint32_t>(InterlockedCompareExchange(&b->statusSeq, 0, 0)) | 1u); // odd: status invalid
	InterlockedExchange(&b->statusSeq, static_cast<long>(d.statusSeq));
	std::memset(static_cast<void*>(&b->status), 0, sizeof(b->status));
	std::memset(static_cast<void*>(b->commands), 0, sizeof(b->commands));
	d.readIndex = 0;
	d.statusCounter = 0;
	InterlockedExchange(&b->readIndex, 0);
	InterlockedExchange(&b->writeIndex, 0);
	b->version = kProtocolVersion;
	b->size = static_cast<uint32_t>(sizeof(ControlBlock));
	b->driverPid = GetCurrentProcessId();
	b->reserved = 0;
	++d.statusSeq; // even again: the zeroed status is a consistent snapshot
	InterlockedExchange(&b->statusSeq, static_cast<long>(d.statusSeq));
	b->magic = kProtocolMagic;
	MemoryBarrier();
	if (locked) ReleaseMutex(d.mutex);

	if (existed) LOG_INFO("control channel: reusing an existing mapping");
	return true;
}

void ControlServer::close() { impl_->close(); }

bool ControlServer::poll(Command& out) {
	Impl& d = *impl_;
	ControlBlock* b = d.block;
	if (!b) return false;

	for (uint32_t guard = 0; guard <= kCommandSlots; ++guard) {
		const uint32_t write = static_cast<uint32_t>(InterlockedCompareExchange(&b->writeIndex, 0, 0)); // read with a full barrier
		const uint32_t pending = write - d.readIndex;
		if (pending == 0) return false;
		if (pending > kCommandSlots) {
			// A client overran the queue or scribbled over writeIndex. The slots can no longer be
			// matched to indices, so everything pending is dropped rather than replayed.
			d.readIndex = write;
			InterlockedExchange(&b->readIndex, static_cast<long>(d.readIndex));
			const ULONGLONG now = GetTickCount64();
			if (now - d.lastWarn > 5000) {
				d.lastWarn = now;
				LOG_WARN("control channel: command queue out of sync, pending commands dropped");
			}
			return false;
		}
		Command c;
		std::memcpy(&c, &b->commands[d.readIndex % kCommandSlots], sizeof(c));
		++d.readIndex;
		InterlockedExchange(&b->readIndex, static_cast<long>(d.readIndex));
		if (validCommand(c)) {
			out = c;
			return true;
		}
		// garbage: skip it and look at the next one
	}
	return false;
}

void ControlServer::publish(const Status& status) {
	Impl& d = *impl_;
	ControlBlock* b = d.block;
	if (!b) return;
	Status s = status;
	s.statusCounter = ++d.statusCounter;
	s.message[sizeof(s.message) - 1] = '\0';
	for (DeviceStatus& dev : s.devices) dev.serial[sizeof(dev.serial) - 1] = '\0';

	InterlockedExchange(&b->statusSeq, static_cast<long>(++d.statusSeq)); // odd: write in progress
	std::memcpy(static_cast<void*>(&b->status), &s, sizeof(s));
	InterlockedExchange(&b->statusSeq, static_cast<long>(++d.statusSeq)); // even: snapshot complete
}

} // namespace ovrmc
