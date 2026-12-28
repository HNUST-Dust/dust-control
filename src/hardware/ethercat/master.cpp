/* SPDX-License-Identifier: Apache-2.0 */
#include "master.hpp"

#include <algorithm>
#include <chrono>
#include <random>
#include <stdexcept>

#include "concurrency/realtime_loop.hpp"
#include "wire.hpp"
namespace dust_control::ethercat {
EthercatMaster::EthercatMaster(PdoConfig config,
                               concurrency::ThreadOptions thread,
                               std::unique_ptr<Transport> transport,
                               uint32_t max_consecutive_incomplete)
    : config_(std::move(config)),
      thread_options_(thread),
      max_consecutive_incomplete_(std::max<uint32_t>(1U, max_consecutive_incomplete)),
      transport_(std::move(transport)) {
    concurrency::ValidateThreadOptions(thread_options_);
    const auto layout = BuildPdoLayout(config_);
    for (const auto& [name, capacity] : config_.adapters) {
        const auto& image = layout.adapters.at(name);
        boards_.push_back({name, capacity, image,
                           std::vector<uint8_t>(image.rx.bytes),
                           std::vector<uint8_t>(image.tx.bytes), false, false});
    }
    if (!transport_) {
        throw std::invalid_argument("EtherCAT transport is required");
    }
}
EthercatMaster::~EthercatMaster() {
    Stop();
}
void EthercatMaster::Attach(const std::string& name,
                            host::EthercatSession& session) {
    if (started_ || !config_.adapters.contains(name) ||
        !sessions_.emplace(name, &session).second) {
        throw std::logic_error("Invalid EtherCAT session attachment");
    }
}
bool EthercatMaster::Start() {
    if (started_ || stop_) {
        throw std::logic_error("EtherCAT master cannot restart");
    }
    started_ = true;
    if (sessions_.size() != boards_.size()) {
        Fail("Every configured EtherCAT adapter requires a session");
        return false;
    }
    for (auto& [name, session] : sessions_) {
        (void)name;
        session->transmitter().SealRegistration();
    }
    worker_ = std::thread([this] { Run(); });
    std::unique_lock lock(mutex_);
    changed_.wait_for(lock, std::chrono::seconds(6),
                      [this] { return initialized_.load() || failed_.load(); });
    const bool good = initialized_ && !failed_;
    lock.unlock();
    if (!good) {
        if (!failed_) {
            Fail("EtherCAT startup timed out");
        }
        Stop();
    }
    return good;
}
void EthercatMaster::Stop() {
    stop_ = true;
    if (worker_.joinable()) {
        worker_.join();
    }
    ready_ = false;
}
std::string EthercatMaster::error() const {
    const std::lock_guard lock(mutex_);
    return error_;
}
void EthercatMaster::Fail(const std::string& reason) {
    {
        const std::lock_guard lock(mutex_);
        if (error_.empty()) {
            error_ = reason;
        }
        failed_ = true;
    }
    changed_.notify_all();
}
namespace {
constexpr uint64_t kHandshakeTimeoutNs = 5'000'000'000ULL;
// Keep below the slave's 20 ms UART offer timeout so frames captured during OP
// stabilization never expire before the first Active command arrives.
constexpr uint64_t kStablePdoNs = 8'000'000ULL;
constexpr unsigned kMaxReconnectAttempts = 3;
}

bool EthercatMaster::WaitForRetry(unsigned attempt) {
    // Keep the master released long enough for PREOP/reset, including when a
    // protected gateway ignored Discover in OP. Do not busy-spin or catch up.
    const auto until = std::chrono::steady_clock::now() +
                       std::chrono::milliseconds(100 * attempt);
    while (!stop_ && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return !stop_;
}

bool EthercatMaster::Exchange(uint64_t nonce, bool reconnecting,
                              MasterStatistics& statistics) {
    std::string reason;
    const auto start = realtime::MonotonicTimeNs();
    auto release = start;
    uint64_t stable_since = 0;
    uint32_t consecutive_incomplete = 0;
    const uint64_t period_ns = uint64_t(config_.cycle_time_us) * 1000;
    while (!stop_ && !failed_) {
        release += period_ns;
        if (!realtime::SleepUntilNs(release, reason)) {
            throw std::runtime_error(reason);
        }
        const auto now = realtime::MonotonicTimeNs();
        ++statistics.cycles;
        statistics.max_lateness_ns =
            std::max(statistics.max_lateness_ns, now - release);
        statistics.missed_periods += (now - release) / period_ns;
        statistics_.Publish(statistics);
        if (now - release >= 20000000) {
            throw std::runtime_error(
                "EtherCAT cycle deadline exceeded; new session required");
        }
        if (now - release >= period_ns) {
            release += ((now - release) / period_ns) * period_ns;
        }
        if (!transport_->Receive(boards_, reason)) {
            throw std::runtime_error(reason);
        }
        bool pdo_good = true;
        uint32_t incomplete = 0, nonoperational = 0;
        for (size_t i = 0; i < boards_.size(); ++i) {
            const auto& board = boards_[i];
            pdo_good &= board.operational && board.complete;
            if (i < 32) {
                if (!board.complete) incomplete |= uint32_t{1} << i;
                if (!board.operational) nonoperational |= uint32_t{1} << i;
            }
        }
        if (pdo_good) {
            consecutive_incomplete = 0;
        } else if (ready_) {
            if (nonoperational == 0U &&
                ++consecutive_incomplete < max_consecutive_incomplete_) {
                ++statistics.transient_incomplete_cycles;
                statistics_.Publish(statistics);
            } else {
                statistics.last_incomplete_mask = incomplete;
                statistics.last_nonoperational_mask = nonoperational;
                statistics.last_loss_ns = now;
                ++statistics.pdo_loss_events;
                return false;
            }
        }
        bool all_active = pdo_good, all_discovered = pdo_good;
        // Never publish part of a multi-adapter cycle after a domain loss.
        if (pdo_good) {
            for (auto& board : boards_) {
                auto& session = *sessions_.at(board.name);
                if (!session.Receive(board.input, now, nonce)) {
                    throw std::runtime_error(board.name + ": " + session.error());
                }
                all_active &= session.active();
                all_discovered &= session.discovered();
            }
        }
        if (!all_active) {
            stable_since = 0;
        } else if (!stable_since) {
            stable_since = now;
        }
        if (!ready_ && all_active && now - stable_since >= kStablePdoNs) {
            for (auto& [name, session] : sessions_) {
                (void)name;
                session->Activate(now);
            }
            {
                const std::lock_guard lock(mutex_);
                ready_ = initialized_ = true;
            }
            if (reconnecting) {
                ++statistics.reconnect_successes;
                statistics.last_recovery_duration_ns = now - statistics.last_loss_ns;
            }
            statistics.connection = ConnectionState::kOnline;
            statistics_.Publish(statistics);
            changed_.notify_all();
        }
        if (!ready_ && now - start >= kHandshakeTimeoutNs) {
            if (reconnecting) return false;
            throw std::runtime_error("EtherCAT OP/layout/session handshake timed out");
        }
        if (realtime::MonotonicTimeNs() - release >= 20000000) {
            throw std::runtime_error("EtherCAT receive exceeded dispatch deadline");
        }
        for (auto& board : boards_) {
            auto& session = *sessions_.at(board.name);
            if (ready_ && !session.healthy()) {
                throw std::runtime_error(board.name + ": command source stopped");
            }
            const auto flags = all_discovered ? wire::kArm : wire::kDiscover;
            if (!session.Encode(board.output, realtime::MonotonicTimeNs(),
                                nonce, flags)) {
                throw std::runtime_error(board.name + ": " + session.error());
            }
        }
        if (realtime::MonotonicTimeNs() - release >= 20000000) {
            throw std::runtime_error("EtherCAT dispatch deadline exceeded");
        }
        if (!transport_->Send(boards_, reason)) {
            throw std::runtime_error(reason);
        }
    }
    return true;
}

void EthercatMaster::CloseConnection(uint64_t nonce) {
    // STOP is best effort. The slave's independent watchdog still bounds an
    // unreachable output. All bus calls stay on the owning worker thread.
    try {
        std::string ignored;
        for (auto& board : boards_) {
            sessions_.at(board.name)->Encode(
                board.output, realtime::MonotonicTimeNs(), nonce, wire::kStop);
        }
        for (unsigned i = 0; i < 25; ++i) {
            transport_->Send(boards_, ignored);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            transport_->Receive(boards_, ignored);
        }
    } catch (...) { /* Keep releasing even if stop exchange failed. */ }
    transport_->Close();
    ready_ = false;
}

void EthercatMaster::Run() {
    bool opened = false;
    uint64_t nonce = 0;
    MasterStatistics statistics;
    try {
        std::random_device random;
        nonce = (uint64_t(random()) << 32) | random();
        nonce |= 1;
        bool reconnecting = false;
        unsigned attempts = 0;
        while (!stop_) {
            if (reconnecting) {
                if (++attempts > kMaxReconnectAttempts) {
                    throw std::runtime_error(
                        "EtherCAT reconnect exhausted after 3 OP/layout/session attempts");
                }
                ++statistics.reconnect_attempts;
                statistics_.Publish(statistics);
                if (!WaitForRetry(attempts)) break;
            }
            std::string reason;
            if (!transport_->Open(config_.master_index, boards_, reason)) {
                if (!reconnecting) throw std::runtime_error(reason);
                transport_->Close();
                continue;
            }
            opened = true;
            if (!concurrency::ConfigureThread(thread_options_, reason)) {
                throw std::runtime_error(reason);
            }
            pthread_setname_np(pthread_self(), "dust-ethercat");
            const auto losses = statistics.pdo_loss_events;
            if (Exchange(nonce, reconnecting, statistics)) break;
            // This boundary is recoverable; protocol corruption, producer
            // expiry and scheduler watchdog faults continue to fail closed.
            if (statistics.pdo_loss_events != losses) attempts = 0;
            statistics.connection = ConnectionState::kReconnecting;
            statistics_.Publish(statistics);
            for (auto& [name, session] : sessions_) {
                (void)name;
                session->PrepareReconnect(realtime::MonotonicTimeNs());
            }
            CloseConnection(nonce);
            opened = false;
            reconnecting = true;
            ++nonce;
            if (!uint32_t(nonce)) ++nonce;
            for (auto& board : boards_) {
                board.operational = board.complete = false;
                std::fill(board.input.begin(), board.input.end(), 0);
                std::fill(board.output.begin(), board.output.end(), 0);
            }
        }
    } catch (const std::exception& e) {
        Fail(e.what());
        statistics.connection = ConnectionState::kFailed;
        statistics_.Publish(statistics);
    }
    for (auto& [name, session] : sessions_) {
        (void)name;
        session->Fail(error().empty() ? "EtherCAT master stopped" : error());
    }
    if (opened) CloseConnection(nonce);
    else transport_->Close();
    ready_ = false;
    changed_.notify_all();
}
}  // namespace dust_control::ethercat
