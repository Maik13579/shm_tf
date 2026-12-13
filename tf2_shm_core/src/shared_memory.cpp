// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Implement Linux mappings, file ownership, and shared futex calls.

#include "tf2_shm_core/shared_memory.hpp"

#include <cerrno>
#include <climits>
#include <fcntl.h>
#include <linux/futex.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <array>
#include <stdexcept>
#include <system_error>
#include <utility>
#include <vector>

extern "C" int tf2_shm_wait_single(const void *, std::uint32_t, const timespec *, int, int);
extern "C" {
struct futex_word
{
  const void * address;
  std::uint32_t expected;
};
int tf2_shm_wait_vector(const futex_word *, std::size_t, const timespec *, int, int);
}

namespace tf2_shm
{
namespace
{
// A container can use a newer host kernel with headers predating futex_waitv.
// Linux assigned syscall 449 to futex_waitv on both x86-64 and ARM64.
#if defined(SYS_futex_waitv)
constexpr long waitv_syscall = SYS_futex_waitv;
#elif defined(__LP64__) && (defined(__x86_64__) || defined(__aarch64__))
constexpr long waitv_syscall = 449;
#else
constexpr long waitv_syscall = -1;
#endif

#if defined(FUTEX_32)
using WaitvEntry = futex_waitv;
constexpr std::uint32_t waitv_u32 = FUTEX_32;
#else
// Match the fixed-width Linux futex_waitv ABI when the headers omit it.
struct WaitvEntry
{
  std::uint64_t value;
  std::uint64_t address;
  std::uint32_t flags;
  std::uint32_t reserved;
};
constexpr std::uint32_t waitv_u32 = 2;
#endif
static_assert(sizeof(WaitvEntry) == 24);

struct File
{
  int fd;
  ~File() {if (fd >= 0) {close(fd);}}
};

[[noreturn]] void fail(const char * operation, const std::string & name)
{
  throw std::system_error(errno, std::generic_category(), operation + std::string(" ") + name);
}

WaitStatus wait_result(long result)
{
  if (result >= 0 || errno == EAGAIN) {
    return WaitStatus::changed;
  }
  if (errno == EINTR) {return WaitStatus::interrupted;}
  if (errno == ETIMEDOUT) {
    return WaitStatus::timeout;
  }
  return WaitStatus::error;
}

timespec as_timespec(std::chrono::nanoseconds ns)
{
  const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(ns);
  return {seconds.count(), (ns - seconds).count()};
}
}  // namespace

SharedMemory::SharedMemory(void * address, std::size_t size, std::string name, bool writable)
: address_(address), size_(size), name_(std::move(name)), writable_(writable) {}

SharedMemory::SharedMemory(SharedMemory && other) noexcept
: address_(std::exchange(other.address_, nullptr)), size_(other.size_),
  name_(std::move(other.name_)), writable_(other.writable_)
{
  other.name_.clear();
}

SharedMemory::~SharedMemory()
{
  if (address_) {munmap(address_, size_);}
  if (!name_.empty()) {shm_unlink(name_.c_str());}
}

SharedMemory SharedMemory::create(std::string name, std::size_t size)
{
  const File file{shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR | O_CLOEXEC, 0644)};
  if (file.fd < 0) {fail("shm_open", name);}
  try {
    if (ftruncate(file.fd, static_cast<off_t>(size)) < 0) {fail("ftruncate", name);}
    // Reserve backing storage so an exhausted tmpfs fails here instead of SIGBUS on a write.
    const int allocation_error = posix_fallocate(file.fd, 0, static_cast<off_t>(size));
    if (allocation_error != 0) {
      throw std::system_error(allocation_error, std::generic_category(), "posix_fallocate " + name);
    }
    void * address = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, file.fd, 0);
    if (address == MAP_FAILED) {fail("mmap", name);}
    return SharedMemory(address, size, std::move(name), true);
  } catch (...) {
    shm_unlink(name.c_str());
    throw;
  }
}

SharedMemory SharedMemory::open(const std::string & name, std::size_t size, bool prefault)
{
  const File file{shm_open(name.c_str(), O_RDONLY | O_CLOEXEC, 0)};
  if (file.fd < 0) {fail("shm_open", name);}
  struct stat info {};
  if (fstat(file.fd, &info) < 0) {fail("fstat", name);}
  if (!S_ISREG(info.st_mode) || info.st_size < 0 ||
    static_cast<std::uintmax_t>(info.st_size) != size)
  {
    throw std::runtime_error("shared memory size mismatch: " + name);
  }
  const int flags = MAP_SHARED | (prefault ? MAP_POPULATE : 0);
  void * address = mmap(nullptr, size, PROT_READ, flags, file.fd, 0);
  if (address == MAP_FAILED) {fail("mmap", name);}
  return SharedMemory(address, size, {}, false);
}

SharedMemory SharedMemory::open_writer(const std::string & name, std::size_t size)
{
  const File file{shm_open(name.c_str(), O_RDWR | O_CLOEXEC, 0)};
  if (file.fd < 0) {fail("shm_open", name);}
  return map_writer(file.fd, name, size);
}

SharedMemory SharedMemory::map_writer(int fd, const std::string & name, std::size_t size)
{
  struct stat info {};
  if (fstat(fd, &info) < 0) {fail("fstat", name);}
  if (!S_ISREG(info.st_mode) || info.st_size < 0 ||
    static_cast<std::uintmax_t>(info.st_size) != size)
  {
    throw std::runtime_error("shared memory size mismatch: " + name);
  }
  void * address = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (address == MAP_FAILED) {fail("mmap", name);}
  return SharedMemory(address, size, {}, true);
}

void SharedMemory::link_as(const std::string & stable_name) const
{
  if (name_.empty() || link(("/dev/shm" + name_).c_str(), ("/dev/shm" + stable_name).c_str()) < 0) {
    fail("link", stable_name);
  }
}

int notify(std::atomic<std::uint32_t> & counter) noexcept
{
  counter.store(counter.load(std::memory_order_relaxed) + 1U, std::memory_order_release);
  return wake_all(counter);
}

int notify_shared(std::atomic<std::uint32_t> & counter) noexcept
{
  counter.fetch_add(1, std::memory_order_release);
  return wake_all(counter);
}

int wake_all(std::atomic<std::uint32_t> & word) noexcept
{
  return static_cast<int>(syscall(SYS_futex, &word, FUTEX_WAKE, INT_MAX, nullptr, nullptr, 0));
}

WaitStatus wait(Notification notification, Deadline deadline) noexcept
{
  const auto remaining = deadline - std::chrono::steady_clock::now();
  if (remaining <= Deadline::duration::zero()) {return WaitStatus::timeout;}
  const auto timeout = as_timespec(std::chrono::duration_cast<std::chrono::nanoseconds>(remaining));
  return wait_result(syscall(SYS_futex, notification.counter, FUTEX_WAIT,
      notification.observed, &timeout, nullptr, 0));
}

static WaitStatus fallback_result(int error) noexcept
{
  switch (error) {
    case 0:
    case EAGAIN: return WaitStatus::changed;
    case EINTR: return WaitStatus::interrupted;
    case ETIMEDOUT: return WaitStatus::timeout;
    default: return WaitStatus::error;
  }
}

WaitStatus wait_single(Notification notification, Deadline deadline, int stop_fd,
  int cancel_fd) noexcept
{
  if (deadline <= std::chrono::steady_clock::now()) {return WaitStatus::timeout;}
  const auto timeout = as_timespec(
    std::chrono::duration_cast<std::chrono::nanoseconds>(deadline.time_since_epoch()));
  return fallback_result(tf2_shm_wait_single(notification.counter, notification.observed,
    &timeout, stop_fd, cancel_fd));
}

WaitStatus wait_many_fallback(const Notification * notifications, std::size_t count,
  Deadline deadline, int stop_fd, int cancel_fd)
{
  if (!count) {return WaitStatus::error;}
  if (count == 1) {return wait_single(*notifications, deadline, stop_fd, cancel_fd);}
  if (deadline <= std::chrono::steady_clock::now()) {return WaitStatus::timeout;}
  std::vector<futex_word> words;
  words.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    words.push_back({notifications[i].counter, notifications[i].observed});
  }
  const auto timeout = as_timespec(
    std::chrono::duration_cast<std::chrono::nanoseconds>(deadline.time_since_epoch()));
  return fallback_result(tf2_shm_wait_vector(words.data(), words.size(), &timeout, stop_fd,
    cancel_fd));
}

WaitStatus wait_many(const Notification * notifications, std::size_t count,
  Deadline deadline) noexcept
{
  if constexpr (waitv_syscall < 0) {return WaitStatus::unsupported;}
  static std::atomic<bool> supported{true};
  if (!supported.load(std::memory_order_relaxed)) {return WaitStatus::unsupported;}
  std::array<WaitvEntry, 128> vector;
  if (count == 0 || count > vector.size()) {return WaitStatus::error;}
  for (std::size_t i = 0; i < count; ++i) {
    vector[i] = {notifications[i].observed,
      reinterpret_cast<std::uintptr_t>(notifications[i].counter), waitv_u32, 0};
  }
  const auto timeout = as_timespec(
    std::chrono::duration_cast<std::chrono::nanoseconds>(deadline.time_since_epoch()));
  const auto result = syscall(waitv_syscall, vector.data(), count, 0, &timeout, CLOCK_MONOTONIC);
  if (result == -1 && (errno == ENOSYS || errno == EPERM || errno == EOPNOTSUPP)) {
    supported.store(false, std::memory_order_relaxed);
    return WaitStatus::unsupported;
  }
  return wait_result(result);
}
}  // namespace tf2_shm
