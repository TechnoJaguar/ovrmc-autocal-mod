// The wizard's only door to the driver. The real implementation forwards to ovrmc::Client (the
// shared-memory control channel); tests and --demo substitute a simulated driver.
#pragma once
#include <string>

#include "../client/ovrmc_client.h"

namespace ovrmc::wizard {

class DriverLink {
public:
	virtual ~DriverLink() = default;
	virtual bool connect() = 0;
	virtual void disconnect() = 0;
	virtual bool connected() const = 0;
	virtual bool status(Status& out) const = 0;
	virtual bool alive() const = 0;
	virtual bool sendAction(Action action) = 0;
	virtual bool setActive(bool active) = 0;
	virtual bool sendAutocal(AutocalCommand command, bool lockReference = false) = 0;
	virtual bool setValue(const std::string& key, const std::string& value) = 0;
};

class ClientLink final : public DriverLink {
public:
	bool connect() override { return client_.connect(nullptr); }
	void disconnect() override { client_.disconnect(); }
	bool connected() const override { return client_.connected(); }
	bool status(Status& out) const override { return client_.status(out); }
	bool alive() const override { return client_.driverAlive(1500); }
	bool sendAction(Action action) override { return client_.sendAction(action, false, kTimeoutMs); }
	bool setActive(bool active) override { return client_.setActive(active, kTimeoutMs); }
	bool sendAutocal(AutocalCommand command, bool lockReference) override {
		return client_.sendAutocal(command, lockReference, kTimeoutMs);
	}
	bool setValue(const std::string& key, const std::string& value) override { return client_.setValue(key, value, kTimeoutMs); }

private:
	static constexpr unsigned kTimeoutMs = 100; // longest a command may hold up the UI thread
	Client client_;
};

} // namespace ovrmc::wizard
