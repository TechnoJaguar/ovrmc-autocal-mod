// Not part of the public client interface. Used by the unit tests to point the client at a
// private mapping/mutex pair so they never collide with a running driver.
#pragma once

namespace ovrmc::detail {

// nullptr restores the names from shared/protocol.h. Affects Client::connect() calls made afterwards.
void setChannelNamesForTesting(const wchar_t* mappingName, const wchar_t* mutexName);

} // namespace ovrmc::detail
