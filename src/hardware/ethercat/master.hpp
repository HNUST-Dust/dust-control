/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <condition_variable>
#include <mutex>
#include <thread>

#include "concurrency/thread.hpp"
#include "session.hpp"
#include "transport.hpp"
namespace dust_control::ethercat {
enum class ConnectionState : uint8_t { kStarting, kOnline, kReconnecting, kFailed };
struct MasterStatistics {
    uint64_t cycles = 0, missed_periods = 0, max_lateness_ns = 0;
    uint64_t pdo_loss_events = 0, reconnect_attempts = 0, reconnect_successes = 0;
    uint64_t transient_incomplete_cycles = 0;
    uint64_t last_loss_ns = 0, last_recovery_duration_ns = 0;
    uint32_t last_incomplete_mask = 0, last_nonoperational_mask = 0;
    ConnectionState connection = ConnectionState::kStarting;
};
class EthercatMaster {
   public:
    EthercatMaster(PdoConfig config, concurrency::ThreadOptions thread,
                   std::unique_ptr<Transport> transport = CreateIghTransport(),
                   uint32_t max_consecutive_incomplete = 1U);
    ~EthercatMaster();
    void Attach(const std::string& name, host::EthercatSession& session);
    bool Start();
    void Stop();
    // Process lifecycle health; reconnecting is nonterminal. Check the
    // published connection state / transmitter permission for bus readiness.
    bool healthy() const {
        return initialized_.load() && !failed_.load() && !stop_.load();
    }
    std::string error() const;
    MasterStatistics statistics() const {
        return statistics_.Read();
    }

   private:
    void Run();
    void Fail(const std::string& reason);
    // False means recoverable PDO loss/handshake timeout; protocol and producer
    // failures throw. All transport calls, including reconnect, stay on worker_.
    bool Exchange(uint64_t nonce, bool reconnecting, MasterStatistics& statistics);
    void CloseConnection(uint64_t nonce);
    bool WaitForRetry(unsigned attempt);
    const PdoConfig config_;
    const concurrency::ThreadOptions thread_options_;
    const uint32_t max_consecutive_incomplete_ = 1U;
    std::unique_ptr<Transport> transport_;
    std::map<std::string, host::EthercatSession*> sessions_;
    std::vector<BoardImage> boards_;
    std::thread worker_;
    mutable std::mutex mutex_;
    std::condition_variable changed_;
    std::atomic<bool> stop_{false}, failed_{false}, ready_{false}, initialized_{false};
    bool started_ = false;
    std::string error_;
    concurrency::PublishedSnapshot<MasterStatistics> statistics_;
};
}  // namespace dust_control::ethercat
