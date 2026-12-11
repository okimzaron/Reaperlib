#pragma once

// [Reaper] Locks that a stopped task can't leave stuck. reaper::KillSafeGuard<pros::Mutex> guard(lock);
#include <atomic>
#include <cstdint>

#include "pros/rtos.hpp"

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
namespace reaper::lock_settings {
// While a task holds a kill-safe lock it runs at this priority, so the tasks that stop routes (opcontrol,
// disabled) can't run until it lets go.
inline constexpr std::uint32_t KILL_SAFE_PRIORITY = TASK_PRIORITY_MAX - 1;
}  // namespace reaper::lock_settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
//   reaper::Lock<pros::Mutex> lock;                       // next to the data it protects
//   { reaper::KillSafeGuard<pros::Mutex> guard(lock); ... }  // anything a route task might be stopped during
//   { reaper::PlainGuard<pros::Mutex> guard(lock); ... }     // only ever taken by one long-lived task
//   reaper::scheduler_started();                          // once tasks are running (main.cpp does this)
namespace reaper {

inline std::atomic<bool> scheduler_running{false};
inline void scheduler_started() { scheduler_running.store(true, std::memory_order_relaxed); }

template <typename M, bool KillSafe>
class Guard;

template <typename M>
class Lock {
 public:
  Lock() = default;
  Lock(const Lock&) = delete;
  Lock& operator=(const Lock&) = delete;

 private:
  template <typename, bool>
  friend class Guard;
  M mutex_;
  std::atomic<pros::task_t> owner_{nullptr};
};

template <typename M, bool KillSafe>
class Guard {
 public:
  explicit Guard(Lock<M>& lock) : lock_(lock) {
    if (KillSafe && scheduler_running.load(std::memory_order_relaxed) &&
        lock_.owner_.load(std::memory_order_relaxed) != pros::c::task_get_current())
      raise();
    locked_ = lock_.mutex_.take(TIMEOUT_MAX);
    if (locked_) lock_.owner_.store(pros::c::task_get_current(), std::memory_order_relaxed);
  }
  ~Guard() {
    if (locked_) {
      lock_.owner_.store(nullptr, std::memory_order_relaxed);
      lock_.mutex_.give();
    }
    if (raised_) pros::c::task_set_priority(nullptr, saved_);
  }
  Guard(const Guard&) = delete;
  Guard& operator=(const Guard&) = delete;

 private:
  void raise() {
    const std::uint32_t before = pros::c::task_get_priority(nullptr);
    if (before >= lock_settings::KILL_SAFE_PRIORITY) return;
    pros::c::task_set_priority(nullptr, lock_settings::KILL_SAFE_PRIORITY);
    saved_ = before;
    raised_ = true;
  }
  Lock<M>& lock_;
  bool locked_ = false, raised_ = false;
  std::uint32_t saved_ = 0;
};

template <typename M>
using KillSafeGuard = Guard<M, true>;
template <typename M>
using PlainGuard = Guard<M, false>;

}  // namespace reaper

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// A test auton runs in its own task, and cancelling it deletes that task. If it was deleted while holding a
// mutex, the mutex would stay taken forever and freeze whatever needs it next. A kill-safe guard raises its
// task to near-top priority for as long as it holds the lock, so the task that would delete it (opcontrol,
// at normal priority) simply can't run until the lock is given back. Keep the code inside a guard short
// and never wait or print inside one. Before tasks are running there's nothing to protect against, so no
// priority change happens until scheduler_started().
