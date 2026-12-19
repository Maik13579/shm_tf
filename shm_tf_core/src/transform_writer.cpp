// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "queue_internal.hpp"
#include "registry_internal.hpp"
#include "writer_claim.hpp"
#include "shm_tf_core/detail/trace.hpp"

#include <sys/stat.h>

#include <cstring>

namespace shm_tf
{
namespace
{
std::string queue_name(const std::string & instance, const std::string & name)
{
  if (!detail::valid_queue_name(name)) {throw std::invalid_argument("invalid input queue name");}
  return instance + "_queue_" + name;
}

std::uint64_t live_token(const DiscoveryHeader & header)
{
  if (header.magic.load() != discovery_magic || header.abi != abi_version) {
    throw std::runtime_error("incompatible discovery object");
  }
  const auto token = header.state.load();
  if (!(token & online_bit)) {
    throw std::system_error(ENOENT, std::generic_category(), "graph owner offline");
  }
  return token;
}

std::string checked_instance(const NamespaceOptions & space, std::uint64_t token)
{
  const auto id = token & ~online_bit;
  auto instance = instance_base(namespace_base(space), id);
  // Validate the graph ABI once. Enqueue only needs discovery and the queue.
  detail::RegistryMapping{instance, id, false};
  return instance;
}

SharedMemory map_queue(int fd, const std::string & name)
{
  struct stat info {};
  if (fstat(fd, &info) < 0) {throw std::system_error(errno, std::generic_category(), name);}
  if (info.st_size < static_cast<off_t>(detail::queue_size(1))) {
    throw std::runtime_error("short input queue");
  }
  auto mapping = SharedMemory::map_writer(fd, name, info.st_size);
  const auto & header = *static_cast<const detail::QueueHeader *>(mapping.data());
  if (header.magic.load() != detail::queue_magic || !valid_capacity(header.capacity) ||
    detail::queue_size(header.capacity) != static_cast<std::size_t>(info.st_size))
  {
    throw std::runtime_error("incompatible input queue");
  }
  return mapping;
}

bool encode(detail::QueueSlot & slot, std::uint64_t generation, std::string_view parent,
  std::string_view child, Timestamp stamp, const Pose & pose, bool is_static)
{
  if (!detail::valid_frame_name(parent) || !detail::valid_frame_name(child) ||
    parent == child || !pose.valid())
  {
    return false;
  }
  slot.generation = generation;
  slot.stamp = stamp;
  slot.is_static = is_static;
  slot.parent_size = parent.size();
  slot.child_size = child.size();
  std::memcpy(slot.parent, parent.data(), parent.size());
  std::memcpy(slot.child, child.data(), child.size());
  std::memcpy(slot.translation, pose.translation.data(), sizeof(slot.translation));
  std::memcpy(slot.rotation, pose.rotation.coeffs().data(), sizeof(slot.rotation));
  return true;
}
}  // namespace

struct TransformWriter::Impl
{
  Impl(const NamespaceOptions & space, const std::string & name)
  : discovery(SharedMemory::open(namespace_base(space) + "_discovery", sizeof(DiscoveryHeader))),
    header(*static_cast<const DiscoveryHeader *>(discovery.data())),
    token(live_token(header)), instance(checked_instance(space, token)),
    shared(SharedMemory::open_writer(instance + "_queues", sizeof(detail::QueueControl))),
    control(*static_cast<detail::QueueControl *>(shared.writable())),
    claim(queue_name(instance, name)), mapping(map_queue(claim.fd(), queue_name(instance, name))),
    queue(*static_cast<detail::QueueHeader *>(mapping.writable())),
    entries(reinterpret_cast<detail::QueueSlot *>(&queue + 1))
  {
    if (control.magic.load() != detail::queue_magic) {
      throw std::runtime_error("incompatible queue control");
    }
    if (availability() != EnqueueStatus::queued) {
      throw std::system_error(ENOENT, std::generic_category(), "graph owner unavailable");
    }
    SHM_TF_TRACE(queue_claim, token & ~online_bit, queue.id, name.c_str());
    // Recover a previous producer's published batch even if it died before the wake.
    notify_shared(control.notification);
  }

  EnqueueStatus availability() const noexcept
  {
    const auto state = header.state.load(std::memory_order_acquire);
    if ((state & ~online_bit) != (token & ~online_bit)) {return EnqueueStatus::stale_handle;}
    return state == token ? EnqueueStatus::queued : EnqueueStatus::listener_unavailable;
  }

  template<typename Copy>
  EnqueueStatus enqueue(std::size_t count, Copy copy) noexcept
  {
    const auto generation = control.generation.load(std::memory_order_acquire);
    const auto first = queue.head.load(std::memory_order_relaxed);
    const auto depth = first - queue.tail.load(std::memory_order_acquire);
    auto refuse = [&](EnqueueStatus status) {
        queue.refused.fetch_add(count, std::memory_order_relaxed);
        SHM_TF_TRACE(queue_refused, token & ~online_bit, queue.id, generation, count, depth,
          static_cast<int>(status));
        return status;
      };
    const auto status = availability();
    if (status != EnqueueStatus::queued) {return refuse(status);}
    if (generation & 1U) {return refuse(EnqueueStatus::busy);}
    if (!count) {return EnqueueStatus::queued;}
    if (count > queue.capacity || first > UINT64_MAX - count) {return refuse(EnqueueStatus::invalid);}
    if (depth > queue.capacity - count) {return refuse(EnqueueStatus::full);}
    for (std::size_t i = 0; i < count; ++i) {
      auto & slot = entries[(first + i) & (queue.capacity - 1)];
      if (!copy(slot, generation, i)) {return refuse(EnqueueStatus::invalid);}
    }
    if (generation != control.generation.load(std::memory_order_acquire)) {
      return refuse(EnqueueStatus::busy);
    }
    // Publish the entire batch together. The consumer also checks each slot's generation
    // in case a reset races the final store. Only this process writes high_water.
    if (depth + count > queue.high_water.load(std::memory_order_relaxed)) {
      queue.high_water.store(depth + count, std::memory_order_relaxed);
    }
    SHM_TF_TRACE(queue_submit, token & ~online_bit, queue.id, generation, first, count, depth + count);
    queue.head.store(first + count, std::memory_order_release);
    [[maybe_unused]] const int woken = notify_shared(control.notification);
    SHM_TF_TRACE(queue_notify, token & ~online_bit, queue.id, first, woken);
    return EnqueueStatus::queued;
  }

  SharedMemory discovery;
  const DiscoveryHeader & header;
  const std::uint64_t token;
  const std::string instance;
  SharedMemory shared;
  detail::QueueControl & control;
  detail::WriterClaim claim;
  SharedMemory mapping;
  detail::QueueHeader & queue;
  detail::QueueSlot * entries;
};

QueueMonitor::QueueMonitor(const NamespaceOptions & space, std::uint64_t instance,
  const std::string & name, std::uint32_t capacity)
: mapping_(SharedMemory::open(queue_name(instance_base(namespace_base(space), instance), name),
    detail::queue_size(capacity)))
{
  const auto & header = *static_cast<const detail::QueueHeader *>(mapping_.data());
  if (header.magic.load() != detail::queue_magic || !valid_capacity(capacity) ||
    header.capacity != capacity)
  {
    throw std::runtime_error("incompatible monitored queue");
  }
}

Notification QueueMonitor::observe_publications() const noexcept
{
  return observe(static_cast<const detail::QueueHeader *>(mapping_.data())->published);
}

TransformWriter::TransformWriter(const NamespaceOptions & space, const std::string & name)
: impl_(std::make_unique<Impl>(space, name)) {}

TransformWriter::~TransformWriter() = default;

EnqueueStatus TransformWriter::try_enqueue(std::string_view parent, std::string_view child,
  Timestamp stamp, const Pose & pose) noexcept
{
  return impl_->enqueue(1, [&](auto & slot, auto generation, auto) {
      return encode(slot, generation, parent, child, stamp, pose, false);
    });
}

EnqueueStatus TransformWriter::try_enqueue_static(std::string_view parent, std::string_view child,
  const Pose & pose) noexcept
{
  return impl_->enqueue(1, [&](auto & slot, auto generation, auto) {
      return encode(slot, generation, parent, child, 0, pose, true);
    });
}

EnqueueStatus TransformWriter::try_enqueue_batch(const std::vector<TransformUpdate> & updates) noexcept
{
  return impl_->enqueue(updates.size(), [&](auto & slot, auto generation, auto i) {
      const auto & t = updates[i];
      return encode(slot, generation, t.parent, t.child, t.timestamp, t.pose, t.is_static);
    });
}
}  // namespace shm_tf
