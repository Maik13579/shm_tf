// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "queue_internal.hpp"
#include "registry_internal.hpp"
#include "shm_tf_core/detail/trace.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <new>
#include <stdexcept>

namespace shm_tf::detail
{
namespace
{
constexpr std::size_t drain_limit = 32;

std::size_t rounded(std::size_t bytes, std::size_t page)
{
  return (bytes + page - 1) / page * page;
}
}  // namespace

bool valid_queue_name(std::string_view name)
{
  return !name.empty() && name.size() <= 48 &&
         name.find_first_not_of(
    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") == std::string_view::npos;
}

std::uint64_t check_queues(const WriterOptions & options, std::size_t page)
{
  if (options.transform_writers.empty()) {return 0;}
  std::uint64_t bytes = rounded(sizeof(QueueControl), page);
  std::vector<std::string_view> prefixes;
  for (const auto & [name, config] : options.transform_writers) {
    if (!valid_queue_name(name) || config.child_prefixes.empty() ||
      !valid_capacity(config.queue_capacity) ||
      (config.ring_capacity && !valid_capacity(config.ring_capacity)))
    {
      throw std::invalid_argument("invalid transform writer configuration for " + name);
    }
    for (const auto & prefix : config.child_prefixes) {
      if (!valid_frame_name(prefix)) {throw std::invalid_argument("invalid prefix for " + name);}
      for (const auto & edge : options.direct_writers) {
        if (edge.first.compare(0, prefix.size(), prefix) == 0) {
          throw std::invalid_argument("prefix also owns direct child " + edge.first);
        }
      }
      prefixes.push_back(prefix);
    }
    bytes += rounded(queue_size(config.queue_capacity), page);
  }
  std::sort(prefixes.begin(), prefixes.end());
  for (std::size_t i = 1; i < prefixes.size(); ++i) {
    if (prefixes[i].substr(0, prefixes[i - 1].size()) == prefixes[i - 1]) {
      throw std::invalid_argument("overlapping child prefixes at " + std::string(prefixes[i]));
    }
  }
  return bytes;
}

std::uint64_t queue_reservation(const std::string & instance)
{
  try {
    auto mapping = SharedMemory::open(instance + "_queues", sizeof(QueueControl));
    const auto & control = *static_cast<const QueueControl *>(mapping.data());
    if (control.magic.load() != queue_magic) {throw std::runtime_error("invalid queue control");}
    return control.reserved_bytes;
  } catch (const std::system_error & error) {
    if (error.code().value() != ENOENT) {throw;}
    return 0;
  }
}

struct QueueWorker::Input
{
  Input(const std::string & instance, const std::string & name, std::uint32_t id,
    const TransformWriterOptions & options)
  : mapping(SharedMemory::create(instance + "_queue_" + name, queue_size(options.queue_capacity))),
    header(*new (mapping.writable()) QueueHeader),
    entries(reinterpret_cast<QueueSlot *>(&header + 1)), limit(options.max_children)
  {
    stats.name = name;
    header.id = id;
    header.capacity = options.queue_capacity;
    for (std::size_t i = 0; i < header.capacity; ++i) {new (entries + i) QueueSlot;}
    header.magic.store(queue_magic, std::memory_order_release);
  }

  SharedMemory mapping;
  QueueHeader & header;
  QueueSlot * entries;
  std::uint32_t limit;
  QueueStats stats;
};

QueueWorker::QueueWorker(GraphWriter & graph, const std::string & instance,
  const WriterOptions & options, std::size_t page, WriterStats & stats)
: graph_(graph), mapping_(SharedMemory::create(instance + "_queues", sizeof(QueueControl))),
  control_(*new (mapping_.writable()) QueueControl)
{
  updates_.reserve(drain_limit);
  results_.reserve(drain_limit);
  inputs_.reserve(options.transform_writers.size());
  control_.reserved_bytes = rounded(sizeof(QueueControl), page);
  stats.allocated += sizeof(QueueControl);
  for (const auto & [name, config] : options.transform_writers) {
    inputs_.emplace_back(instance, name, inputs_.size() + 1, config);
    stats.allocated += queue_size(config.queue_capacity);
    control_.reserved_bytes += rounded(queue_size(config.queue_capacity), page);
  }
  stats.reserved_bytes += control_.reserved_bytes;
  control_.magic.store(queue_magic, std::memory_order_release);
}

QueueWorker::~QueueWorker()
{
  request_stop();
  join();
}

void QueueWorker::start() {thread_ = std::thread(&QueueWorker::run, this);}

void QueueWorker::begin_reset() {control_.generation.fetch_add(1, std::memory_order_acq_rel);}
void QueueWorker::end_reset()
{
  control_.generation.fetch_add(1, std::memory_order_release);
  notify_shared(control_.notification);
}

void QueueWorker::request_stop()
{
  if (!stopping_.exchange(true)) {
    control_.generation.fetch_or(1, std::memory_order_release);
    notify_shared(control_.notification);
  }
}

void QueueWorker::join()
{
  std::lock_guard lock(join_mutex_);
  if (thread_.joinable()) {thread_.join();}
}

std::vector<QueueStats> QueueWorker::stats() const
{
  std::vector<QueueStats> output;
  for (const auto & input : inputs_) {
    auto stats = input.stats;
    const auto & h = input.header;
    stats.submitted = h.head.load(std::memory_order_acquire);
    stats.depth = stats.submitted - h.tail.load(std::memory_order_relaxed);
    stats.high_water = h.high_water.load(std::memory_order_relaxed);
    stats.refused = h.refused.load(std::memory_order_relaxed);
    if (stopping_.load()) {
      stats.discarded += stats.depth;
      stats.depth = 0;
    }
    output.push_back(std::move(stats));
  }
  return output;
}

bool QueueWorker::can_create(std::uint32_t id) const
{
  const auto & input = inputs_[id - 1];
  return !input.limit || input.stats.children < input.limit;
}

void QueueWorker::created(std::uint32_t id) {++inputs_[id - 1].stats.children;}

bool QueueWorker::drain(Input & input)
{
  auto & h = input.header;
  const auto first = h.tail.load(std::memory_order_relaxed);
  const auto depth = h.head.load(std::memory_order_acquire) - first;
  if (!depth) {return false;}
  const auto count = std::min<std::uint64_t>(drain_limit, depth);
  [[maybe_unused]] const auto instance = graph_.registry_->header().instance;
  SHM_TF_TRACE(queue_drain, instance, h.id, first, count, depth);
  const auto generation = control_.generation.load(std::memory_order_acquire);
  std::array<std::uint64_t, drain_limit> sequences;
  const auto accepted = input.stats.accepted;
  std::size_t kept = 0, skipped = 0;
  try {
    updates_.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
      const auto & slot = input.entries[(first + i) & (h.capacity - 1)];
      if (slot.generation != generation || slot.parent_size >= frame_name_bytes ||
        slot.child_size >= frame_name_bytes || slot.is_static > 1)
      {
        ++skipped;
        if (slot.generation != generation) {++input.stats.stale_epoch;}
        else {++input.stats.rejected;}
        SHM_TF_TRACE(queue_result, instance, h.id, slot.generation, first + i, slot.stamp,
          slot.generation != generation ? -1 : -2, 0, "");
        continue;
      }
      auto & t = updates_[kept];
      t.parent.assign(slot.parent, slot.parent_size);
      t.child.assign(slot.child, slot.child_size);
      t.timestamp = slot.stamp;
      t.is_static = slot.is_static != 0;
      std::memcpy(t.pose.translation.data(), slot.translation, sizeof(slot.translation));
      std::memcpy(t.pose.rotation.coeffs().data(), slot.rotation, sizeof(slot.rotation));
      sequences[kept++] = first + i;
    }
    updates_.resize(kept);
    graph_.insert_from(h.id, updates_, results_);
    for (std::size_t i = 0; i < kept; ++i) {
      const auto & outcome = results_[i];
      if (!outcome.error && outcome.result.status == InsertStatus::accepted) {
        ++input.stats.accepted;
      } else {
        ++input.stats.rejected;
      }
      SHM_TF_TRACE(queue_result, instance, h.id, generation, sequences[i], updates_[i].timestamp,
        outcome.error ? -2 : static_cast<int>(outcome.result.status),
        outcome.result.topology_changed, updates_[i].child.c_str());
    }
  } catch (const std::exception &) {
    // Allocation failure while staging a batch must not kill the graph owner.
    input.stats.discarded += count - skipped;
  }
  h.tail.store(first + count, std::memory_order_release);
  // A relay watches committed samples, never the producer's pending input.
  if (input.stats.accepted != accepted) {notify(h.published);}
  return true;
}

void QueueWorker::run()
{
  using namespace std::chrono_literals;
  std::size_t cursor = 0;
  while (!stopping_.load()) {
    // Observe before the scan. A producer racing the transition to sleep changes
    // this word, so the kernel refuses to sleep on the outdated counter.
    auto notice = observe(control_.notification);
    bool progress = false;
    for (std::size_t i = 0; i < inputs_.size(); ++i) {
      std::lock_guard lock(mutex);
      if (stopping_.load()) {return;}
      if (drain(inputs_[(cursor + i) % inputs_.size()])) {progress = true;}
    }
    cursor = (cursor + 1) % inputs_.size();
    if (progress || stopping_.load()) {continue;}
    // A producer can exit between publishing head and waking the futex.
    const auto outcome = wait(notice, std::chrono::steady_clock::now() + 250ms);
    SHM_TF_TRACE(queue_wait_end, graph_.registry_->header().instance, static_cast<int>(outcome));
    if (outcome == WaitStatus::error) {std::this_thread::sleep_for(10ms);}
  }
}
}  // namespace shm_tf::detail
