// Telemetry recorder: CSV rows are formatted into a memory buffer and written out in batches.
#include "runtime.h"
#include "runtime_internal.h"
#include "../shared/log.h"

#include <charconv>
#include <cmath>
#include <mutex>
#include <system_error>

#include <windows.h>

namespace ovrmc {

namespace {

constexpr size_t kBufferReserve = 512 * 1024;      // ~0.5 s of rows at 1 kHz without reallocating
constexpr size_t kBufferHardLimit = 8 * 1024 * 1024; // flush early rather than grow without bound

const char kHeader[] =
	"time,active,"
	"sway,surge,heave,yaw,roll,pitch,"
	"tracker_x,tracker_y,tracker_z,tracker_pitch,tracker_yaw,tracker_roll,"
	"reference_x,reference_y,reference_z,reference_pitch,reference_yaw,reference_roll,"
	"delta_x,delta_y,delta_z,delta_pitch,delta_yaw,delta_roll,"
	"hmd_x,hmd_y,hmd_z,hmd_pitch,hmd_yaw,hmd_roll\r\n";

// Locale-independent number formatting (the host process may have changed the C locale).
char* putNumber(char* p, char* end, double v, int decimals) {
	if (end - p < 40) return p;
	std::to_chars_result r{};
	if (std::isfinite(v) && std::fabs(v) < 1e15)
		r = std::to_chars(p, end, v, std::chars_format::fixed, decimals);
	else
		r = std::to_chars(p, end, v, std::chars_format::general, 9); // "nan", "inf", huge values
	if (r.ec != std::errc()) {
		*p = '0';
		return p + 1;
	}
	return r.ptr;
}

char* putPose(char* p, char* end, const Pose& pose) {
	const Euler e = toEuler(normalize(pose.q));
	const double v[6] = {pose.p.x, pose.p.y, pose.p.z, e.pitch * kRadToDeg, e.yaw * kRadToDeg, e.roll * kRadToDeg};
	for (int i = 0; i < 6; ++i) {
		if (p < end) *p++ = ',';
		p = putNumber(p, end, v[i], i < 3 ? 6 : 4);
	}
	return p;
}

} // namespace

struct Recorder::Impl {
	std::mutex mutex;
	HANDLE file = INVALID_HANDLE_VALUE;
	std::filesystem::path dir;
	std::string buffer;
	int rows = 0;
	ULONGLONG lastFlush = 0;

	bool openFile(std::string* error) {
		SYSTEMTIME st;
		GetLocalTime(&st);
		wchar_t name[96];
		for (int attempt = 0; attempt < 100; ++attempt) {
			if (attempt == 0)
				swprintf(name, std::size(name), L"recording_%04d-%02d-%02d_%02d-%02d-%02d.csv", st.wYear, st.wMonth, st.wDay, st.wHour,
				         st.wMinute, st.wSecond);
			else // several files within the same second (roll-over, quick restart)
				swprintf(name, std::size(name), L"recording_%04d-%02d-%02d_%02d-%02d-%02d_%d.csv", st.wYear, st.wMonth, st.wDay, st.wHour,
				         st.wMinute, st.wSecond, attempt + 1);
			const std::filesystem::path path = dir / name;
			file = CreateFileW(path.c_str(), GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
			if (file != INVALID_HANDLE_VALUE) {
				buffer.clear();
				buffer.append(kHeader, sizeof(kHeader) - 1);
				rows = 0;
				lastFlush = GetTickCount64();
				return true;
			}
			if (GetLastError() != ERROR_FILE_EXISTS) break;
		}
		if (error) *error = "cannot create recording file (error " + std::to_string(GetLastError()) + ")";
		return false;
	}

	void flush() {
		lastFlush = GetTickCount64();
		if (file == INVALID_HANDLE_VALUE || buffer.empty()) return;
		size_t total = 0;
		while (total < buffer.size()) {
			DWORD written = 0;
			if (!WriteFile(file, buffer.data() + total, static_cast<DWORD>(buffer.size() - total), &written, nullptr) || written == 0) {
				LOG_ERROR("recorder: write failed (error %lu), recording stopped", GetLastError());
				CloseHandle(file);
				file = INVALID_HANDLE_VALUE;
				break;
			}
			total += written;
		}
		buffer.clear();
	}

	void closeFile() {
		flush();
		if (file != INVALID_HANDLE_VALUE) CloseHandle(file);
		file = INVALID_HANDLE_VALUE;
	}
};

Recorder::Recorder() : impl_(std::make_unique<Impl>()) {}

Recorder::~Recorder() { stop(); }

bool Recorder::start(const std::filesystem::path& dir, std::string* error) {
	try {
		std::lock_guard lock(impl_->mutex);
		impl_->closeFile();
		std::error_code ec;
		std::filesystem::create_directories(dir, ec);
		impl_->dir = dir;
		impl_->buffer.reserve(kBufferReserve);
		return impl_->openFile(error);
	} catch (...) {
		if (error) {
			try {
				*error = "unexpected error while starting the recording";
			} catch (...) {
			}
		}
		return false;
	}
}

void Recorder::stop() {
	try {
		std::lock_guard lock(impl_->mutex);
		impl_->closeFile();
	} catch (...) {
	}
}

bool Recorder::recording() const {
	try {
		std::lock_guard lock(impl_->mutex);
		return impl_->file != INVALID_HANDLE_VALUE;
	} catch (...) {
		return false;
	}
}

void Recorder::add(const RecordSample& sample) {
	try {
		Impl& d = *impl_;
		std::lock_guard lock(d.mutex);
		if (d.file == INVALID_HANDLE_VALUE) return;

		char row[1536];
		char* p = row;
		char* const end = row + sizeof(row) - 2;
		p = putNumber(p, end, sample.time, 6);
		*p++ = ',';
		*p++ = sample.active ? '1' : '0';
		for (int i = 0; i < kDofCount; ++i) {
			*p++ = ',';
			p = putNumber(p, end, sample.rawDof[static_cast<size_t>(i)], 4);
		}
		p = putPose(p, end, sample.tracker);
		p = putPose(p, end, sample.reference);
		p = putPose(p, end, sample.delta);
		p = putPose(p, end, sample.hmd);
		*p++ = '\r';
		*p++ = '\n';
		d.buffer.append(row, static_cast<size_t>(p - row));
		++d.rows;

		if (d.rows >= detail::kRecorderMaxRows) { // roll over to a new file
			d.closeFile();
			std::string error;
			if (!d.openFile(&error)) LOG_ERROR("recorder: %s", error.c_str());
		} else if (GetTickCount64() - d.lastFlush >= detail::kRecorderFlushMs || d.buffer.size() >= kBufferHardLimit) {
			d.flush();
		}
	} catch (...) {
	}
}

} // namespace ovrmc
