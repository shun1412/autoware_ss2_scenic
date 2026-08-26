#ifndef SCENIC_INTERPRETER__DYNAMIC_MAP_HTTP_CLIENT_HPP_
#define SCENIC_INTERPRETER__DYNAMIC_MAP_HTTP_CLIENT_HPP_

#include <curl/curl.h>
#include <scenic_interpreter/dynamic_map_types.hpp>

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

namespace scenic_interpreter {

template <typename T> class BoundedQueue {
public:
  explicit BoundedQueue(size_t max_size) : max_size_(max_size) {}

  void push(T item) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (stopped_) {
      return;
    }
    if (deque_.size() >= max_size_) {
      deque_.pop_front();
      ++overflow_count_;
    }
    deque_.push_back(std::move(item));
    lock.unlock();
    cv_.notify_one();
  }

  bool pop(T &out) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this]() { return stopped_ || !deque_.empty(); });
    if (deque_.empty()) {
      return false;
    }
    out = std::move(deque_.front());
    deque_.pop_front();
    return true;
  }

  bool try_pop(T &out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (deque_.empty()) {
      return false;
    }
    out = std::move(deque_.front());
    deque_.pop_front();
    return true;
  }

  void shutdown() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
    }
    cv_.notify_all();
  }

  size_t overflow_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return overflow_count_;
  }

private:
  size_t max_size_;
  std::deque<T> deque_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  bool stopped_{false};
  size_t overflow_count_{0};
};

class DynamicMapHttpClient {
public:
  explicit DynamicMapHttpClient(const std::string &base_url,
                                size_t max_queue_size = 256);
  ~DynamicMapHttpClient();

  void enqueue(StateSnapshot snapshot);
  uint64_t kafka_write_failures() const;
  uint64_t successful_posts() const;
  uint64_t failed_posts() const;

private:
  std::string endpoint_url_;
  BoundedQueue<StateSnapshot> queue_;
  std::thread send_thread_;
  std::atomic<bool> running_{true};
  std::atomic<uint64_t> kafka_write_failures_{0};
  std::atomic<uint64_t> successful_posts_{0};
  std::atomic<uint64_t> failed_posts_{0};
  CURL *curl_handle_{nullptr};
  bool curl_initialized_{false};

  void sendLoop();
  void postSnapshot(const StateSnapshot &snapshot);
  static std::string toJson(const StateSnapshot &snapshot);
  static std::string makeEndpointUrl(const std::string &base_url);
};

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__DYNAMIC_MAP_HTTP_CLIENT_HPP_
