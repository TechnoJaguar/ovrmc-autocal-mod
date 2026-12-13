// MotionSender: makes a motion rig perform small, smooth test moves by pretending to be a game
// (DiRT Rally 2.0 UDP telemetry or the Sim Racing Studio API). Plain Winsock, no Qt.
//
// SAFETY: this moves a physical machine with a person in it.
//  - Every move is a windowed sine (raised-cosine envelope); nothing is ever stepped: the amplitude is
//    a continuously slew-limited gain (its rate of change is itself smoothed), so the commanded signal
//    and its first derivative are continuous - also when it backs off after an overshoot and on stop.
//  - All packet fields come from one smooth virtual vehicle state (see motion_packets.h).
//  - Closed loop: the command amplitude starts very small and is raised slowly until the rig pose
//    published by the motion software (fed in through feed()) reaches the target; the command is
//    hard-capped (kMaxCommandDeg / kMaxCommandG) whatever the rig does.
//  - It stops by itself, ramping back to neutral, when the rig does not respond, when feed() stops
//    being called (driver / wizard gone) and on requestStop(). The destructor ramps down too.
#pragma once
#include <cstdint>
#include <memory>
#include <string>

namespace ovrmc::wizard {

enum class SenderProtocol { Dirt, Srs };
enum class SenderState { Idle, Running, Stopping, Stopped, Failed };

struct SenderConfig {
	SenderProtocol protocol = SenderProtocol::Dirt;
	std::string host = "127.0.0.1";
	uint16_t port = 0;        // 0 = the protocol's default port
	double targetDeg = 4.0;   // wanted rig amplitude per axis, clamped to 2..6 degrees
	double rateHz = 333.0;    // packets per second, 60..1000
};

struct SenderSnapshot {
	SenderState state = SenderState::Idle;
	std::string message;      // user-facing; set when Failed, informational otherwise
	const char* phase = "";   // "roll", "pitch", "roll + pitch", "returning to neutral"
	double scale[2]{};        // command amplitude per channel, 0..1 of the hard cap (0: lateral/roll, 1: longitudinal/pitch)
	double responseDeg[2]{};  // rig amplitude last measured for the channel
	bool responding[2]{};
	// The amplitude ramp-up is over: every channel that answers has reached >= 80 % of the target (or
	// the command cap). Recordings made from now on contain full-size moves only.
	bool settled = false;
	bool inverted[2]{};       // rig moved against the command (tolerated, informational)
	int respondingDof[2]{-1, -1}; // DOF index (3 yaw, 4 roll, 5 pitch) that answered the channel
	uint64_t packets = 0;
};

// The interface the wizard logic uses, so tests can substitute a fake.
class IMotionSender {
public:
	virtual ~IMotionSender() = default;
	virtual bool start(const SenderConfig& config, std::string* error) = 0;
	// Ramp back to neutral, then stop sending. Returns immediately.
	virtual void requestStop() = 0;
	// True while packets are still being sent (including the ramp-down).
	virtual bool busy() const = 0;
	// Latest rig pose published by the motion software (Status.rig: sway, surge, heave in mm; yaw,
	// roll, pitch in degrees). Call at >= 5 Hz while running; `now` in seconds, monotonic.
	virtual void feed(const double rig[6], double now) = 0;
	virtual SenderSnapshot snapshot() const = 0;
};

class MotionSender final : public IMotionSender {
public:
	static constexpr double kMaxCommandDeg = 8.0; // hard cap of the commanded car angle
	static constexpr double kMaxCommandG = 0.5;   // hard cap of the commanded acceleration
	static constexpr double kStartScale = 0.1;    // first moves: 0.8 degrees / 0.05 g
	static constexpr double kBlindScale = 0.5;    // never go above this without a measured response

	MotionSender();
	~MotionSender() override; // ramps down and joins (blocks for up to ~2 s if still running)

	bool start(const SenderConfig& config, std::string* error) override;
	void requestStop() override;
	bool busy() const override;
	void feed(const double rig[6], double now) override;
	SenderSnapshot snapshot() const override;
	// Blocks until the ramp-down has finished or `timeoutMs` passed. True if stopped.
	bool waitStopped(unsigned timeoutMs);

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace ovrmc::wizard
