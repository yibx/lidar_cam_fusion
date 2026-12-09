#pragma once

namespace lcf::common {

// Turns SIGINT/SIGTERM into a cooperative stop flag; every worker loop polls it.
class SignalHandler {
public:
    static bool install();
    static bool stop_requested();
};

}  // namespace lcf::common
