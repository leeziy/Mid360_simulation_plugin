#ifndef LIVOX_BOUNDED_QUEUE_H
#define LIVOX_BOUNDED_QUEUE_H
#include <condition_variable>
#include <deque>
#include <mutex>
#include <utility>
#include <stdexcept>
namespace gazebo {
// Blocking backpressure; Close wakes producers and lets consumers drain queued frames.
template<class T> class BoundedQueue {
 public:
  explicit BoundedQueue(size_t capacity) : capacity_(capacity) {
    if (!capacity) throw std::invalid_argument("queue capacity must be positive");
  }
  bool Push(T value) {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [&]{ return closed_ || queue_.size() < capacity_; });
    if (closed_) return false;
    queue_.push_back(std::move(value));
    changed_.notify_all();
    return true;
  }
  bool Pop(T& value) {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [&]{ return closed_ || !queue_.empty(); });
    if (queue_.empty()) return false;
    value = std::move(queue_.front());
    queue_.pop_front();
    changed_.notify_all();
    return true;
  }
  void Close() {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
    changed_.notify_all();
  }
 private:
  size_t capacity_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::deque<T> queue_;
  bool closed_ = false;
};
}
#endif
