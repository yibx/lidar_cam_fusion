#include "lidar/manager/lidar_manager.h"

#include <chrono>
#include <utility>

#include "common/infrastructure/log.h"

namespace lcf::lidar {

LidarManager::LidarManager(const LidarConfig &config, LidarPublisher *publisher)
    : config_(config),
      publisher_(publisher),
      channel_(config.channel_capacity),
      device_(config),
      infer_(config) {}

LidarManager::~LidarManager() { stop(); }

bool LidarManager::start(std::string *error) {
    if (running_) return true;
    if (!config_.enabled) {
        LOG_INFO("lidar chain disabled by configuration");
        return true;
    }
    if (!infer_.init(error)) return false;
    if (!device_.open(error)) return false;  // a missing lidar port is a hard error

    running_ = true;
    receive_thread_ = std::thread(&LidarManager::receive_loop, this);
    infer_thread_ = std::thread(&LidarManager::infer_loop, this);
    return true;
}

void LidarManager::stop() {
    if (!running_) return;
    running_ = false;
    channel_.close();
    join_threads();
    device_.close();
    LOG_INFO("lidar chain stopped, scans=" << publisher_->published()
                                           << " drop=" << channel_.dropped());
}

void LidarManager::join_threads() {
    if (receive_thread_.joinable()) receive_thread_.join();
    if (infer_thread_.joinable()) infer_thread_.join();
}

void LidarManager::receive_loop() {
    LidarFrame frame;
    while (running_) {
        if (!device_.receive(&frame)) continue;  // timeout, or an unusable scan
        channel_.push(std::make_shared<LidarFrame>(std::move(frame)));
        scan_rate_.tick();
    }
}

void LidarManager::infer_loop() {
    LidarFramePtr frame;
    while (running_) {
        if (!channel_.pop(&frame, 100)) continue;

        LidarResult result;
        if (!infer_.process(*frame, &result)) {
            LOG_WARN("lidar: frame " << frame->seq << " rejected by inference");
            continue;
        }
        publisher_->publish(std::move(result));
        infer_rate_.tick();
    }
}

void LidarManager::print_status() const {
    LOG_INFO("lidar: scans " << scan_rate_.rate() << "/s, infer " << infer_rate_.rate()
                             << "/s, packets " << device_.packets() << ", invalid "
                             << device_.invalid_packets() << ", queue " << channel_.size()
                             << ", drop " << channel_.dropped()
                             << (device_.opened() ? ", socket up" : ", socket down"));
}

}  // namespace lcf::lidar
