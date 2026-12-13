// Client side of the shared-memory control channel (see shared/protocol.h).
// Never blocks for more than `timeoutMs`; safe to call from a UI thread.
#pragma once
#include <memory>
#include <string>
#include "../shared/protocol.h"

namespace ovrmc {

class Client {
public:
	Client();
	~Client();

	// Opens the driver's mapping. False if the driver is not running or the protocol differs.
	bool connect(std::string* error = nullptr);
	void disconnect();
	bool connected() const;

	// Consistent snapshot of the driver status. False if not connected or the driver is gone.
	bool status(Status& out) const;
	// True if statusCounter advanced within the last `staleMs` (driver publishes ~20x per second).
	bool driverAlive(unsigned staleMs = 1000) const;

	bool sendAction(Action action, bool fast = false, unsigned timeoutMs = 200);
	bool setActive(bool active, unsigned timeoutMs = 200);
	// Automatic COR calibration control. lockReference only matters for AutocalCommand::Apply.
	bool sendAutocal(AutocalCommand command, bool lockReference = false, unsigned timeoutMs = 200);
	// key = "section.key" ini name; e.g. setValue("tracker.type", "yaw").
	bool setValue(const std::string& key, const std::string& value, unsigned timeoutMs = 200);

private:
	bool send(const Command& command, unsigned timeoutMs);
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace ovrmc
