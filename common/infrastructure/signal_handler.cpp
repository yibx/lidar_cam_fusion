#include "common/infrastructure/signal_handler.h"

#include <atomic>
#include <csignal>

namespace {

std::atomic<bool> g_stop{false};

extern "C" void handle_signal(int /*signum*/) { g_stop.store(true); }

}  // namespace

namespace lcf::common {

bool SignalHandler::install() {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    return true;
}

bool SignalHandler::stop_requested() { return g_stop.load(); }

}  // namespace lcf::common
