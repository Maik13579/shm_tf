// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Assign frame IDs and publish topology changes with transform insertions.

#include "tf2_shm_core/graph.hpp"
#include "tf2_shm_core/detail/trace.hpp"

#include "registry_internal.hpp"
#include "direct_internal.hpp"
#include "ring_internal.hpp"

#include <cerrno>
#include <limits>
#include <stdexcept>
#include <system_error>
#include <unordered_set>
#include <unistd.h>

namespace tf2_shm
{
namespace
{
std::size_t reserved_size(std::size_t size, std::size_t page_size)
{
  return (size + page_size - 1) / page_size * page_size;
}

std::size_t registry_backing(std::uint32_t frames, std::size_t page_size)
{
  return reserved_size(sizeof(DiscoveryHeader), page_size) +
         reserved_size(registry_size(frames), page_size);
}

std::uint32_t child_capacity(const WriterOptions & options, const std::string & child)
{
  const auto found = options.capacities.find(child);
  return found == options.capacities.end() ? options.default_capacity : found->second;
}

WriterOptions checked(WriterOptions options, std::size_t page_size)
{
  if (!valid_capacity(options.default_capacity)) {
    throw std::invalid_argument("buffer.default_capacity must be a nonzero power of two");
  }
  for (const auto & [frame, capacity] : options.capacities) {
    if (!detail::valid_frame_name(frame) || !valid_capacity(capacity)) {
      throw std::invalid_argument("invalid capacity override for frame " + frame);
    }
  }
  std::unordered_set<std::string> names;
  for (const auto & [child, parent] : options.direct_writers) {
    if (!detail::valid_frame_name(child) || !detail::valid_frame_name(parent) || child == parent) {
      throw std::invalid_argument("invalid configured direct edge for " + child);
    }
    names.insert(child);
    names.insert(parent);
  }
  std::unordered_set<std::string> checked_children;
  for (const auto & edge : options.direct_writers) {
    std::unordered_set<std::string> path;
    for (auto current = options.direct_writers.find(edge.first);
      current != options.direct_writers.end() && !checked_children.count(current->first);
      current = options.direct_writers.find(current->second))
    {
      if (!path.insert(current->first).second) {
        throw std::invalid_argument("cycle in configured direct edges");
      }
    }
    checked_children.merge(path);
  }
  if (options.preallocate_configured) {
    for (const auto & entry : options.capacities) {names.insert(entry.first);}
  }
  if (names.size() > options.max_frames) {
    throw std::invalid_argument("configured rings exceed registry.max_frames");
  }
  if (options.max_shm_bytes) {
    std::uint64_t bytes = registry_backing(options.max_frames, page_size);
    if (options.preallocate_configured) {
      for (const auto & [child, capacity] : options.capacities) {
        if (!options.direct_writers.count(child)) {
          bytes += reserved_size(ring_size(capacity), page_size);
        }
      }
    }
    if (!options.direct_writers.empty()) {
      bytes += reserved_size(detail::DirectControls::size(options.direct_writers.size()), page_size);
      for (const auto & edge : options.direct_writers) {
        bytes += reserved_size(ring_size(child_capacity(options, edge.first)), page_size);
      }
    }
    if (bytes > options.max_shm_bytes) {
      throw std::invalid_argument("buffer.max_shm_bytes is smaller than the startup reservation");
    }
  }
  return options;
}
}  // namespace

struct GraphWriter::Frame
{
  FrameInfo info;
  std::unique_ptr<RingWriter> ring;
  detail::DirectGate * direct{};
  std::uint64_t out_of_order{};
  std::uint32_t static_slot{};
};

struct GraphWriter::Batch
{
  Batch(GraphWriter & graph, std::size_t count)
  : writer(graph), first_new_frame(graph.frames_.size()), max_changes(count) {}

  ~Batch()
  {
    if (!open && existing.empty() && first_new_frame == writer.frames_.size()) {return;}
    begin();
    for (const auto id : existing) {publish(writer.frames_[id]);}
    for (auto i = first_new_frame; i < writer.frames_.size(); ++i) {publish(writer.frames_[i]);}
    writer.commit_graph_change();
  }

  void begin() noexcept
  {
    if (open) {return;}
    writer.registry_->begin();
    open = true;
  }

  void publish(const Frame & frame) noexcept
  {
    writer.registry_->publish(frame.info, frame.static_slot);
  }

  GraphWriter & writer;
  const std::size_t first_new_frame;
  const std::size_t max_changes;
  std::vector<FrameId> existing;
  bool open{};
};

GraphWriter::GraphWriter(WriterOptions options)
: page_size_(detail::system_page_size()), options_(checked(std::move(options), page_size_)),
  registry_(std::make_unique<detail::RegistryOwner>(options_))
{
  frames_.reserve(std::size_t(options_.max_frames) + 1U);
  ids_.reserve(options_.max_frames);
  frames_.emplace_back();
  stats_.allocated = sizeof(DiscoveryHeader) + registry_size(options_.max_frames);
  stats_.reserved_bytes = registry_backing(options_.max_frames, page_size_);
  auto reserve_ring = [&](FrameId id, std::uint32_t capacity) {
      frames_[id].ring = std::make_unique<RingWriter>(
        frame_object(registry_->instance_name(), id), id, capacity, false);
      stats_.allocated += ring_size(capacity);
      stats_.reserved_bytes += reserved_size(ring_size(capacity), page_size_);
    };
  if (!options_.direct_writers.empty()) {
    const auto count = static_cast<std::uint32_t>(options_.direct_writers.size());
    direct_ = std::make_unique<detail::DirectControls>(
      detail::DirectControls::create(registry_->instance_name(), count));
    stats_.allocated += detail::DirectControls::size(count);
    stats_.reserved_bytes += reserved_size(detail::DirectControls::size(count), page_size_);
    auto * entry = direct_->entries();
    for (const auto & [child, parent] : options_.direct_writers) {
      const auto parent_id = intern(parent);
      const auto child_id = intern(child);
      const auto capacity = child_capacity(options_, child);
      reserve_ring(child_id, capacity);
      auto & frame = frames_[child_id];
      frame.info.parent = parent_id;
      frame.info.capacity = capacity;
      frame.info.shm_name = frame_object(registry_->instance_name(), child_id);
      frame.info.shm_size = ring_size(capacity);
      frame.info.has_buffer = true;
      frame.ring->delegated_ = true;
      entry->child = child_id;
      entry->parent = parent_id;
      frame.direct = entry++;
      ++stats_.dynamic_frames;
    }
    direct_->publish();
  }
  if (options_.preallocate_configured) {
    for (const auto & [name, capacity] : options_.capacities) {
      if (options_.direct_writers.count(name)) {continue;}
      const auto id = intern(name);
      reserve_ring(id, capacity);
      ++stats_.reserved_rings;
    }
  }
  if (frames_.size() > 1) {
    // Expose delegated edges and the names of frames reserved for ordinary TF.
    registry_->begin();
    for (std::size_t i = 1; i < frames_.size(); ++i) {registry_->publish(frames_[i].info);}
    registry_->commit(static_cast<std::uint32_t>(frames_.size() - 1));
  }
  registry_->start();
}

GraphWriter::~GraphWriter()
{
  stop();
}

FrameId GraphWriter::intern(const std::string & name)
{
  const auto found = ids_.find(name);
  if (found != ids_.end()) {return found->second;}
  if (frames_.size() == invalid_frame ||
    frames_.size() > std::numeric_limits<FrameId>::max())
  {
    throw std::overflow_error("frame registry exhausted");
  }
  const auto id = static_cast<FrameId>(frames_.size());
  Frame frame;
  frame.info.id = id;
  frame.info.name = name;
  frames_.push_back(std::move(frame));
  try {
    ids_.emplace(name, id);
  } catch (...) {
    frames_.pop_back();
    throw;
  }
  return id;
}

bool GraphWriter::is_delegated(const std::string & child) const noexcept
{
  return options_.direct_writers.count(child) != 0;
}

Insertion GraphWriter::insert(const std::string & parent, const std::string & child,
  Timestamp timestamp, const Pose & pose, bool is_static)
{
  return insert(parent, child, timestamp, pose, is_static, nullptr);
}

std::vector<BatchInsertion> GraphWriter::insert_batch(const std::vector<TransformUpdate> & updates)
{
  std::vector<BatchInsertion> results(updates.size());
  Batch batch(*this, updates.size());
  for (std::size_t i = 0; i < updates.size(); ++i) {
    const auto & update = updates[i];
    try {
      results[i].result = insert(update.parent, update.child, update.timestamp,
          update.pose, update.is_static, &batch);
    } catch (const std::exception &) {
      results[i].error = std::current_exception();
    }
  }
  return results;
}

Insertion GraphWriter::insert(const std::string & parent, const std::string & child,
  Timestamp timestamp, const Pose & pose, bool is_static, Batch * batch)
{
  if (is_delegated(child)) {
    if (is_static) {
      ++stats_.received;
      ++stats_.rejected;
      ++stats_.invalid;
      return {InsertStatus::conflict};
    }
    return {InsertStatus::delegated};
  }
  ++stats_.received;
  auto reject = [&](InsertStatus status = InsertStatus::invalid, Timestamp previous = 0) {
      ++stats_.rejected;
      if (status == InsertStatus::invalid) {++stats_.invalid;}
      return Insertion{status, false, previous};
    };
  if (!registry_->active() || !detail::valid_frame_name(parent) ||
    !detail::valid_frame_name(child) || parent == child)
  {
    return reject();
  }

  const auto known_child = ids_.find(child);
  const auto known_parent = ids_.find(parent);
  const auto new_count = static_cast<unsigned>(known_child == ids_.end()) +
    static_cast<unsigned>(known_parent == ids_.end());
  const auto previous_size = frames_.size();
  if (previous_size + new_count - 1U > options_.max_frames) {
    ++stats_.registry_full;
    return reject(InsertStatus::registry_full);
  }
  auto * existing = known_child != ids_.end() && frames_[known_child->second].info.has_buffer ?
    frames_[known_child->second].ring.get() : nullptr;
  if (existing && static_cast<bool>(existing->view().header->is_static) != is_static) {
    return reject();
  }
  // Existing children can reject old data without registering a new parent name.
  if (existing && !is_static) {
    const auto & view = existing->view();
    if (view.header->latest.load(std::memory_order_relaxed) >=
      view.header->first.load(std::memory_order_relaxed) &&
      timestamp < existing->latest_sample().timestamp)
    {
      ++stats_.out_of_order;
      ++frames_[known_child->second].out_of_order;
      return reject(InsertStatus::older, existing->latest_sample().timestamp);
    }
  }

  Pose normalized = pose;
  if (!normalized.normalize()) {return reject();}
  if (existing && !is_static &&
    (known_parent == ids_.end() || known_parent->second != existing->latest_sample().parent) &&
    existing->view().header->latest.load(std::memory_order_relaxed) >=
    existing->view().header->first.load(std::memory_order_relaxed) &&
    timestamp == existing->latest_sample().timestamp)
  {
    ++stats_.duplicates;
    return reject(InsertStatus::conflict, timestamp);
  }

  if (existing && existing->sequence_ == max_sequence) {return reject(InsertStatus::exhausted);}
  std::uint32_t capacity = 0;
  std::size_t previous_bytes = 0;
  if (!existing) {
    capacity = is_static ? 1U : child_capacity(options_, child);
    const auto * reserved = known_child == ids_.end() ? nullptr :
      frames_[known_child->second].ring.get();
    auto new_bytes = reserved_size(ring_size(capacity), page_size_);
    if (is_static) {
      const auto slot = static_cast<std::uint32_t>(stats_.static_frames + 1U);
      const auto location = detail::static_ring_location(slot, page_size_);
      new_bytes = location.page == static_pages_.size() ? page_size_ : 0U;
    }
    previous_bytes = reserved ?
      reserved_size(ring_size(reserved->view().header->capacity), page_size_) : 0U;
    if (options_.max_shm_bytes &&
      stats_.reserved_bytes - previous_bytes + new_bytes > options_.max_shm_bytes)
    {
      ++stats_.shm_budget_rejected;
      return reject(InsertStatus::shm_budget_exceeded);
    }
  }
  if (batch && known_child != ids_.end() && known_child->second < batch->first_new_frame &&
    (!existing || known_parent == ids_.end() || frames_[known_child->second].info.parent != known_parent->second))
  {
    // Reserve room in the change list before any update can alter the graph.
    batch->existing.reserve(batch->max_changes);
  }
  auto rollback = [&] {
      while (frames_.size() > previous_size) {
        ids_.erase(frames_.back().info.name);
        frames_.pop_back();
      }
      ++stats_.rejected;
    };
  FrameId parent_id, id;
  try {
    parent_id = intern(parent);
    id = intern(child);
  } catch (...) {
    rollback();
    throw;
  }
  auto & frame = frames_[id];
  const bool created = !frame.info.has_buffer;
  if (created) {
    try {
      if (is_static) {
        const auto reserved_ring_bytes = frame.ring ? ring_size(frame.ring->view().header->capacity) : 0U;
        reserve_static_ring(frame);
        if (reserved_ring_bytes) {
          --stats_.reserved_rings;
          stats_.allocated -= reserved_ring_bytes;
          stats_.reserved_bytes -= previous_bytes;
        }
      } else {
        auto name = frame_object(registry_->instance_name(), id);
        if (frame.ring) {
          --stats_.reserved_rings;
        } else {
          frame.ring = std::make_unique<RingWriter>(name, id, capacity, false);
          stats_.allocated += ring_size(capacity);
          stats_.reserved_bytes += reserved_size(ring_size(capacity), page_size_);
        }
        frame.info.shm_name = std::move(name);
      }
    } catch (...) {
      rollback();
      throw;
    }
    frame.info.capacity = capacity;
    frame.info.shm_size = ring_size(capacity);
    frame.info.is_static = is_static;
    frame.info.has_buffer = true;
    ++(is_static ? stats_.static_frames : stats_.dynamic_frames);
  }

  const auto previous = frame.ring->latest_sample().timestamp;
  const bool changed = created || frame.info.parent != parent_id;
  if (changed) {
    if (!batch) {
      registry_->begin();
    } else if (!created && id < batch->first_new_frame) {
      // Only a ring in the old graph can expose a new parent before the commit.
      batch->begin();
    }
  }
  bool overwritten = false;
  const auto status = frame.ring->insert_normalized({timestamp, parent_id, normalized}, &overwritten);
  if (status == InsertStatus::duplicate || status == InsertStatus::conflict) {++stats_.duplicates;}
  if (status != InsertStatus::accepted) {
    if (changed && !batch) {commit_graph_change();}
    if (status == InsertStatus::duplicate) {return {status, false, previous};}
    return reject(status, previous);
  }

  ++stats_.accepted;
  if (overwritten) {++stats_.overwrites;}
  frame.info.parent = parent_id;
  if (changed && batch) {
    if (id < batch->first_new_frame) {batch->existing.push_back(id);}
  } else if (changed) {
    for (std::size_t i = previous_size; i < frames_.size(); ++i) {
      if (i != id) {registry_->publish(frames_[i].info);}
    }
    registry_->publish(frame.info, frame.static_slot);
    commit_graph_change();
  }
  TF2_SHM_TRACE(sample_published, timestamp, child.c_str(), registry_->instance_name().c_str(),
    id, changed);
  return {status, changed, previous};
}

void GraphWriter::reserve_static_ring(Frame & frame)
{
  const auto slot = static_cast<std::uint32_t>(stats_.static_frames + 1U);
  const auto location = detail::static_ring_location(slot, page_size_);
  auto name = detail::static_page_object(registry_->instance_name(), location.page);
  std::optional<SharedMemory> page;
  if (location.page == static_pages_.size()) {page.emplace(SharedMemory::create(name, page_size_));}
  auto * bytes = static_cast<std::byte *>(
    page ? page->writable() : static_pages_[location.page].writable());
  auto ring = std::unique_ptr<RingWriter>(new RingWriter(bytes + location.offset, frame.info.id));
  if (page) {
    static_pages_.push_back(std::move(*page));
    stats_.allocated += page_size_;
    stats_.reserved_bytes += page_size_;
  }
  frame.ring = std::move(ring);
  frame.static_slot = slot;
  frame.info.shm_name = std::move(name);
  frame.info.shm_offset = location.offset;
}

void GraphWriter::commit_graph_change() noexcept
{
  registry_->commit(static_cast<std::uint32_t>(frames_.size() - 1));
  // Older kernels only wait on one ring. Wake those clients on topology changes.
  for (auto & frame : frames_) {
    if (frame.info.has_buffer) {frame.ring->signal();}
  }
}

void GraphWriter::reset()
{
  if (!registry_->active()) {return;}
  if (direct_) {
    const auto deadline = std::chrono::steady_clock::now() + options_.liveness_lease;
    for (auto & frame : frames_) {
      if (frame.direct) {frame.direct->pause();}
    }
    for (auto & frame : frames_) {
      if (frame.direct && !frame.direct->drain(frame.info.shm_name, deadline)) {
        stop();
        throw std::system_error(ETIMEDOUT, std::generic_category(),
                "could not drain direct writer for " + frame.info.name);
      }
    }
  }
  registry_->begin();
  registry_->advance_epoch();
  for (auto & frame : frames_) {
    if (frame.info.has_buffer) {frame.ring->reset();}
  }
  ++stats_.resets;
  commit_graph_change();
  if (direct_) {
    for (auto & frame : frames_) {
      if (frame.direct) {frame.direct->resume();}
    }
  }
}

void GraphWriter::heartbeat() noexcept
{
  registry_->heartbeat();
}

void GraphWriter::stop() noexcept
{
  if (!registry_->active()) {return;}
  registry_->stop();
  for (auto & frame : frames_) {
    if (frame.info.has_buffer) {frame.ring->signal();}
  }
}

Graph GraphWriter::graph() const
{
  Graph output;
  output.instance_id = registry_->instance_name().substr(1);
  output.revision = registry_->header().revision.load(std::memory_order_relaxed);
  output.frames.reserve(frames_.size() - 1);
  for (std::size_t i = 1; i < frames_.size(); ++i) {output.frames.push_back(frames_[i].info);}
  return output;
}

FrameStats GraphWriter::frame_stats(FrameId id) const
{
  const auto & frame = frames_.at(id);
  FrameStats stats;
  stats.out_of_order = frame.out_of_order;
  if (!frame.info.has_buffer) {return stats;}
  const auto & view = frame.ring->view();
  const auto last = view.header->latest.load(std::memory_order_relaxed);
  const auto first = view.oldest(last);
  if (last >= first) {
    stats.retained = last - first + 1;
    view.timestamp(first, stats.oldest);
    view.timestamp(last, stats.newest);
  }
  stats.wake_calls = frame.ring->wake_calls();
  stats.woken = frame.ring->woken();
  return stats;
}
}  // namespace tf2_shm
