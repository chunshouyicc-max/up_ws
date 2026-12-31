#pragma once
#include <chrono>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

// One producer, one consumer. Only the waiting packet may be replaced.
template<class T>
class LatestCapture {
    std::mutex mutex;
    std::condition_variable ready;
    std::optional<T> pending;
    std::exception_ptr error;
    bool stopping = false;
    std::thread worker;

  public:
    template<class Read>
    explicit LatestCapture(Read read) : worker([this, read = std::move(read)] {
        try {
            for (;;) {
                auto packet = read();
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (stopping) return;
                    pending.emplace(std::move(packet));
                }
                ready.notify_one();
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex);
            error = std::current_exception();
            ready.notify_one();
        }
    }) {}

    ~LatestCapture() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
        }
        worker.join();
    }

    std::optional<T> takeFor(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait_for(lock, timeout, [&] { return pending || error; });
        if (error) std::rethrow_exception(error);
        return std::exchange(pending, std::nullopt);
    }
};
