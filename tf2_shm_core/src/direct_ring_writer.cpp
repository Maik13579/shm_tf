// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "tf2_shm_core/direct_ring_writer.hpp"
#include "tf2_shm_core/detail/direct_writer_cache.hpp"
#include "tf2_shm_core/detail/trace.hpp"

#include "direct_internal.hpp"
#include "registry_internal.hpp"
#include "ring_internal.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <new>
#include <stdexcept>
#include <system_error>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace tf2_shm
{
namespace
{
constexpr auto relaxed = std::memory_order_relaxed;
constexpr auto acquire = std::memory_order_acquire;
constexpr auto release = std::memory_order_release;
constexpr auto acq_rel = std::memory_order_acq_rel;
constexpr std::uint64_t direct_magic = 0x5446324449523031ULL;

class DirectParentMismatch : public std::invalid_argument
{
  using std::invalid_argument::invalid_argument;
};

[[noreturn]] void fail(int error, const std::string & message)
{
  throw std::system_error(error, std::generic_category(), message);
}

class RingClaim
{
public:
  explicit RingClaim(const std::string & name)
  : fd_(shm_open(name.c_str(), O_RDWR | O_CLOEXEC, 0))
  {
    if (fd_ < 0) {fail(errno, "open ring " + name);}
    if (flock(fd_, LOCK_EX | LOCK_NB) < 0) {
      const auto error = errno;
      close(fd_);
      fail(error == EWOULDBLOCK ? EBUSY : error, "claim ring " + name);
    }
  }

  ~RingClaim() {close(fd_);}
  RingClaim(const RingClaim &) = delete;
  RingClaim & operator=(const RingClaim &) = delete;
  int fd() const noexcept {return fd_;}

private:
  int fd_;
};

std::uint64_t live_token(const DiscoveryHeader & header)
{
  if (header.magic.load(acquire) != discovery_magic || header.abi != abi_version) {
    throw std::runtime_error("incompatible discovery object");
  }
  const auto token = header.state.load(acquire);
  if (!(token & online_bit)) {fail(ENOENT, "listener offline");}
  return token;
}

detail::WritableRing writable_ring(SharedMemory & mapping, FrameId child, std::uint32_t capacity)
{
  auto * base = static_cast<std::byte *>(mapping.writable());
  auto * header = reinterpret_cast<RingHeader *>(base);
  if (header->magic.load(acquire) != ring_magic || header->abi != abi_version ||
    header->frame != child || header->capacity != capacity || header->is_static)
  {
    throw std::runtime_error("incompatible direct ring");
  }
  return {header, reinterpret_cast<SampleMetadata *>(base + sizeof(RingHeader)),
    reinterpret_cast<SamplePayload *>(base + payload_offset(capacity))};
}

detail::DirectControls open_controls(const std::string & instance,
  const RegistryHeader & registry, const DiscoveryHeader & discovery, std::uint64_t token)
{
  if (registry.alive_until_ns.load(acquire) < monotonic_now_ns()) {
    fail(ENOENT, "listener lease expired");
  }
  try {
    return detail::DirectControls::open(instance, registry.max_frames);
  } catch (const std::system_error & error) {
    if (error.code().value() != ENOENT) {throw;}
    if (discovery.state.load(acquire) != token) {throw;}
    throw std::invalid_argument("the instance has no configured direct rings");
  }
}

detail::DirectGate & find_edge(detail::DirectControls & controls,
  const detail::RegistryMapping & registry, std::string_view parent, std::string_view child)
{
  const auto count = registry.header->frame_count.load(acquire);
  const auto name = [&](FrameId id) {
      const auto * data = registry.descriptors[id].name;
      return std::string_view(data, strnlen(data, frame_name_bytes));
    };
  for (std::uint32_t i = 0; i < controls.count(); ++i) {
    auto & edge = controls.entries()[i];
    if (!edge.child || edge.child > count || !edge.parent || edge.parent > count) {
      throw std::runtime_error("invalid direct ring descriptor");
    }
    if (name(edge.child) == child) {
      if (name(edge.parent) != parent) {
        throw DirectParentMismatch("direct ring is configured with a different parent");
      }
      return edge;
    }
  }
  throw std::invalid_argument("edge is not configured for direct writes");
}

std::uint32_t checked_capacity(const FrameDescriptor & descriptor)
{
  const auto capacity = descriptor.capacity.load(relaxed);
  if (!valid_capacity(capacity)) {throw std::runtime_error("invalid direct ring capacity");}
  return capacity;
}
}  // namespace

namespace detail
{
struct alignas(64) DirectControls::Header
{
  std::atomic<std::uint64_t> magic{0};
  std::uint32_t count{0};
};

DirectControls::DirectControls(SharedMemory mapping)
: mapping_(std::move(mapping)), header_(static_cast<Header *>(mapping_.writable())),
  entries_(reinterpret_cast<DirectGate *>(
      static_cast<std::byte *>(mapping_.writable()) + sizeof(Header))) {}

std::size_t DirectControls::size(std::size_t count) noexcept
{
  return sizeof(Header) + count * sizeof(DirectGate);
}

DirectControls DirectControls::create(const std::string & instance, std::uint32_t count)
{
  DirectControls controls(SharedMemory::create(direct_control_object(instance), size(count)));
  new (controls.header_) Header;
  controls.header_->count = count;
  for (std::uint32_t i = 0; i < count; ++i) {new (controls.entries_ + i) DirectGate;}
  return controls;
}

DirectControls DirectControls::open(const std::string & instance, std::uint32_t max_frames)
{
  const auto name = direct_control_object(instance);
  struct stat info {};
  if (stat(("/dev/shm" + name).c_str(), &info) < 0) {fail(errno, "stat " + name);}
  if (info.st_size < static_cast<off_t>(size(1)) ||
    static_cast<std::uintmax_t>(info.st_size) > size(max_frames))
  {
    throw std::runtime_error("invalid direct control size");
  }
  DirectControls controls(SharedMemory::open_writer(name, static_cast<std::size_t>(info.st_size)));
  if (controls.header_->magic.load(acquire) != direct_magic ||
    !controls.count() || controls.count() > max_frames ||
    size(controls.count()) != static_cast<std::size_t>(info.st_size))
  {
    throw std::runtime_error("incompatible direct control object");
  }
  return controls;
}

void DirectControls::publish() noexcept {header_->magic.store(direct_magic, release);}
std::uint32_t DirectControls::count() const noexcept {return header_->count;}

void DirectGate::pause() noexcept {state.fetch_or(paused, acq_rel);}
void DirectGate::resume() noexcept {state.fetch_and(~paused, release);}

void DirectGate::finish_append() noexcept
{
  const auto previous = state.fetch_and(~writing, release);
  if (previous == (writing | paused)) {wake_all(state);}
}

bool DirectGate::drain(const std::string & ring_name, Deadline deadline) noexcept
{
  using namespace std::chrono_literals;
  for (;;) {
    const auto observed = observe(state);
    if (!(observed.observed & writing)) {return true;}
    if (std::chrono::steady_clock::now() >= deadline) {return false;}
    // A dead process cannot clear its in-flight bit. Its lifetime lock is released by Linux.
    const int fd = shm_open(ring_name.c_str(), O_RDWR | O_CLOEXEC, 0);
    if (fd < 0) {return false;}
    if (flock(fd, LOCK_EX | LOCK_NB) == 0) {
      finish_append();
      close(fd);
      return true;
    }
    close(fd);
    const auto until = std::min(deadline, std::chrono::steady_clock::now() + 2ms);
    if (wait(observed, until) == WaitStatus::error) {return false;}
  }
}

AppendGuard::AppendGuard(DirectGate & gate) noexcept : gate_(&gate)
{
  std::uint32_t idle = 0;
  if (!gate.state.compare_exchange_strong(idle, DirectGate::writing, acquire, relaxed)) {
    gate_ = nullptr;
  }
}

AppendGuard::~AppendGuard()
{
  if (gate_) {gate_->finish_append();}
}
}  // namespace detail

struct DirectRingWriter::Impl
{
  Impl(const NamespaceOptions & options, std::string_view parent, std::string_view child)
  : base(namespace_base(options)), discovery(SharedMemory::open(base + "_discovery",
      sizeof(DiscoveryHeader))), header(*static_cast<const DiscoveryHeader *>(discovery.data())),
    token(live_token(header)), instance(instance_base(base, token & ~online_bit)),
    registry(instance, token & ~online_bit, false),
    controls(open_controls(instance, *registry.header, header, token)),
    gate(find_edge(controls, registry, parent, child)),
    capacity(checked_capacity(registry.descriptors[gate.child])),
    name(frame_object(instance, gate.child)), claim(name),
    mapping(SharedMemory::map_writer(claim.fd(), name, ring_size(capacity))),
    ring(writable_ring(mapping, gate.child, capacity))
  {
    if (availability() != InsertStatus::accepted) {fail(ENOENT, "listener unavailable");}
    // The acquired claim proves there is no previous append still executing.
    gate.finish_append();
    detail::AppendGuard guard(gate);
    if (!guard) {fail(EBUSY, "ring is resetting");}
    sequence = ring.header->latest.load(acquire);
    const auto view = ring.view();
    const auto oldest = view.oldest(sequence);
    if (sequence >= oldest) {
      if (!view.read(sequence, last)) {
        // At capacity one a crashed append can have overwritten the last committed sample.
        ring.header->first.store(sequence + 1, release);
      } else if (!view.committed(oldest)) {
        ring.header->first.store(oldest + 1, release);
      }
    }
    if (availability() != InsertStatus::accepted) {fail(ENOENT, "listener unavailable");}
  }

  InsertStatus availability() const noexcept
  {
    const auto state = header.state.load(acquire);
    if ((state & ~online_bit) != (token & ~online_bit)) {return InsertStatus::stale_handle;}
    if (state != token || !ring.header->active.load(acquire) ||
      registry.header->alive_until_ns.load(acquire) < monotonic_now_ns())
    {
      return InsertStatus::listener_unavailable;
    }
    return InsertStatus::accepted;
  }

  InsertStatus insert(Timestamp timestamp, Pose pose)
  {
    if (!pose.normalize()) {return InsertStatus::invalid;}
    const auto epoch = registry.header->epoch.load(acquire);
    detail::AppendGuard guard(gate);
    if (!guard) {
      const auto live = availability();
      return live == InsertStatus::accepted ? InsertStatus::busy : live;
    }
    const auto live = availability();
    if (live != InsertStatus::accepted) {return live;}
    if (registry.header->epoch.load(acquire) != epoch) {return InsertStatus::busy;}
    const auto status = detail::append_sample(ring, sequence, last, {timestamp, gate.parent, pose});
    if (status == InsertStatus::accepted) {
      notify_shared(ring.header->notification);
      TF2_SHM_TRACE(direct_sample_published, timestamp, registry.descriptors[gate.child].name,
        instance.c_str(), gate.child);
    }
    return status;
  }

  std::string base;
  SharedMemory discovery;
  const DiscoveryHeader & header;
  std::uint64_t token;
  std::string instance;
  detail::RegistryMapping registry;
  detail::DirectControls controls;
  detail::DirectGate & gate;
  std::uint32_t capacity;
  std::string name;
  RingClaim claim;
  SharedMemory mapping;
  detail::WritableRing ring;
  std::uint64_t sequence{};
  Sample last;
};

DirectRingWriter::DirectRingWriter(const NamespaceOptions & options,
  std::string_view parent, std::string_view child)
{
  if (!detail::valid_frame_name(parent) || !detail::valid_frame_name(child) || parent == child) {
    throw std::invalid_argument("invalid direct edge");
  }
  impl_ = std::make_unique<Impl>(options, parent, child);
}

DirectRingWriter::~DirectRingWriter() = default;

InsertStatus DirectRingWriter::insert(Timestamp timestamp, const Pose & pose)
{
  return impl_->insert(timestamp, pose);
}

detail::DirectWriterCache::DirectWriterCache(NamespaceOptions options)
: options_(std::move(options))
{
  namespace_base(options_);
}

std::optional<InsertStatus> detail::DirectWriterCache::insert(const std::string & parent,
  const std::string & child, Timestamp timestamp, const Pose & pose)
{
  auto & entry = writers_[child];
  if (entry.writer) {
    auto status = entry.parent == parent ? entry.writer->insert(timestamp, pose) :
      entry.writer->impl_->availability();
    if (entry.parent != parent && status == InsertStatus::accepted) {
      status = InsertStatus::conflict;
    }
    if (status != InsertStatus::stale_handle && status != InsertStatus::listener_unavailable) {
      return status;
    }
    entry.writer.reset();
    entry.retry_at = {};
  }

  const auto now = std::chrono::steady_clock::now();
  if (entry.parent == parent && now < entry.retry_at) {return entry.previous_attempt;}
  entry.parent = parent;
  // Ordinary ROS edges and offline namespaces should not cause a file open for every sample.
  entry.retry_at = now + std::chrono::milliseconds(250);
  entry.previous_attempt.reset();
  if (!valid_frame_name(parent) || !valid_frame_name(child) || parent == child) {
    entry.previous_attempt = InsertStatus::invalid;
    return entry.previous_attempt;
  }
  try {
    entry.writer = std::make_unique<DirectRingWriter>(options_, parent, child);
  } catch (const DirectParentMismatch &) {
    entry.previous_attempt = InsertStatus::conflict;
  } catch (const std::invalid_argument &) {
    entry.claimed = false;
  } catch (const std::system_error & error) {
    if (error.code() == std::errc::device_or_resource_busy) {
      entry.previous_attempt = InsertStatus::busy;
    } else if (error.code() == std::errc::no_such_file_or_directory) {
      if (entry.claimed) {entry.previous_attempt = InsertStatus::listener_unavailable;}
    } else {
      // Retry unexpected errors at the same rate as other attach failures.
      entry.previous_attempt = InsertStatus::listener_unavailable;
      throw;
    }
  }
  if (!entry.writer) {return entry.previous_attempt;}
  entry.claimed = true;
  return entry.writer->insert(timestamp, pose);
}
}  // namespace tf2_shm
