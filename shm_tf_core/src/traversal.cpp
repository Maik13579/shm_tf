// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Resolve ancestry and compose transform paths at the requested time.

#include "buffer_internal.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace shm_tf::detail
{
namespace
{
struct Leg
{
  Pose pose;
  std::optional<Timestamp> earliest_latest, greatest_latest;
  bool empty{true};

  void prepend(const Pose & parent)
  {
    pose = empty ? parent : parent * pose;
    empty = false;
  }
};

void add(Leg & leg, const Sample & sample, const RingView & ring, bool latest)
{
  leg.prepend(sample.pose);
  if (latest && !ring.header->is_static) {
    if (!leg.earliest_latest || sample.timestamp < *leg.earliest_latest) {
      leg.earliest_latest = sample.timestamp;
    }
    if (!leg.greatest_latest || sample.timestamp > *leg.greatest_latest) {
      leg.greatest_latest = sample.timestamp;
    }
  }
}

Result combine(const Leg & target, const Leg & source, Timestamp stamp, bool latest,
  bool & needs_common)
{
  if (latest) {
    auto common = source.earliest_latest;
    if (target.earliest_latest && (!common || *target.earliest_latest < *common)) {
      common = target.earliest_latest;
    }
    stamp = common.value_or(0);
    needs_common = (source.greatest_latest && *source.greatest_latest != stamp) ||
      (target.greatest_latest && *target.greatest_latest != stamp);
  }
  if (target.empty) {return {Status::ok, source.pose, stamp};}
  if (source.empty) {return {Status::ok, target.pose.inverse(), stamp};}
  return {Status::ok, target.pose.inverse() * source.pose, stamp};
}

std::vector<StaticSegment> static_segments(const std::vector<Edge> & edges)
{
  std::vector<StaticSegment> segments;
  for (std::size_t i = 0; i < edges.size();) {
    StaticSegment segment{i, i, {}, {}};
    while (i < edges.size() && edges[i].ring->header->is_static) {
      Sample sample;
      std::uint64_t sequence;
      const auto & edge = edges[i];
      if (edge.ring->lookup(0, sample, 0, nullptr, &sequence) != Status::ok ||
        sample.parent != edge.parent)
      {
        break;
      }
      segment.pose = sample.pose * segment.pose;
      segment.sequences.push_back(sequence);
      ++i;
    }
    segment.end = i;
    if (segment.sequences.size() > 1) {segments.push_back(std::move(segment));}
    if (segment.begin == i) {++i;}
  }
  return segments;
}

// Only the common timestamp is needed from the first pass. The pose lookup
// still validates history bounds and parents, including historical reparenting.
std::optional<Timestamp> latest_common_time(const Path & path)
{
  auto earliest = std::numeric_limits<Timestamp>::max();
  auto latest = std::numeric_limits<Timestamp>::min();
  for (const auto * edges : {&path.source_edges, &path.target_edges}) {
    for (const auto & edge : *edges) {
      const auto & ring = *edge.ring;
      if (ring.header->is_static) {continue;}
      const auto sequence = ring.header->latest.load(std::memory_order_acquire);
      Timestamp time;
      if (sequence < ring.header->first.load(std::memory_order_acquire) ||
        !ring.timestamp(sequence, time))
      {
        return {};
      }
      earliest = std::min(earliest, time);
      latest = std::max(latest, time);
    }
  }
  // If the timestamps agree, read the latest samples directly.
  if (earliest == latest) {return {};}
  return earliest;
}

Status follow(Attempt & attempt, const std::vector<Edge> & edges,
  const std::vector<StaticSegment> & segments, Timestamp stamp, bool latest, Leg & leg,
  std::size_t cursor_offset = 0)
{
  auto segment = segments.begin();
  for (std::size_t i = 0; i < edges.size();) {
    if (segment != segments.end() && i == segment->begin) {
      bool valid = true;
      for (std::size_t j = i; j < segment->end; ++j) {
        if (attempt.watched_rings) {
          attempt.observe_ring(observe(edges[j].ring->header->notification));
        }
        valid &= edges[j].ring->committed(segment->sequences[j - i]);
      }
      if (valid) {
        leg.prepend(segment->pose);
        i = segment->end;
        ++segment;
        continue;
      }
      ++segment;
    }
    auto * cursor = attempt.batch ? &attempt.batch->cursors[cursor_offset + i] : nullptr;
    const auto & edge = edges[i++];
    Sample sample;
    // A matching cached parent is already a valid frame in this snapshot.
    const auto status = attempt.watch ?
      attempt.read(*edge.ring, stamp, latest, sample, cursor) :
      edge.ring->lookup(stamp, sample, attempt.options.recent_samples, cursor, nullptr, latest);
    if (status != Status::ok) {return status;}
    if (sample.parent != edge.parent) {return Status::disconnected;}
    add(leg, sample, *edge.ring, latest);
  }
  return Status::ok;
}

std::unique_ptr<Path> build_path(const Attempt & attempt, FrameId target, FrameId source)
{
  auto path = std::make_unique<Path>();
  path->target = target;
  path->source = source;
  std::unordered_map<FrameId, std::size_t> source_ancestors;
  auto child = source;
  for (unsigned depth = 0; depth <= attempt.options.max_depth; ++depth) {
    if (!source_ancestors.emplace(child, depth).second || child == target) {break;}
    const auto & info = attempt.snapshot.frames[child].info;
    if (!info.parent || depth == attempt.options.max_depth) {break;}
    path->source_edges.push_back({child, info.parent, nullptr});
    child = info.parent;
  }
  child = target;
  for (unsigned depth = 0; depth <= attempt.options.max_depth; ++depth) {
    const auto common = source_ancestors.find(child);
    if (common != source_ancestors.end()) {
      path->source_edges.resize(common->second);
      unsigned dynamic = 0;
      for (auto * edges : {&path->source_edges, &path->target_edges}) {
        for (auto & edge : *edges) {
          edge.ring = attempt.map(edge.child);
          if (!edge.ring) {return {};}
          if (!edge.ring->header->is_static) {++dynamic;}
        }
      }
      path->multiple_dynamic = dynamic > 1;
      path->source_static = static_segments(path->source_edges);
      path->target_static = static_segments(path->target_edges);
      return path;
    }
    const auto & info = attempt.snapshot.frames[child].info;
    if (!info.parent) {break;}
    path->target_edges.push_back({child, info.parent, nullptr});
    child = info.parent;
  }
  return {};
}
}  // namespace

const RingView * Attempt::map(FrameId id) const
{
  const auto & frame = snapshot.frames[id];
  if (!frame.mapping) {return nullptr;}
  auto & mapping = *frame.mapping;
  const auto * view = mapping.view.load(std::memory_order_acquire);
  if (view) {return view;}
  std::lock_guard lock(mapping.mutex);
  if (!mapping.owner) {
    const auto & info = frame.info;
    try {
      if (info.is_static) {
        // The snapshot's registry owns all pages borrowed by its rings.
        const auto & page = snapshot.registry->static_page(info.shm_name, options.prefault);
        mapping.owner.reset(new RingReader(page, info.shm_offset, info.id));
      } else {
        mapping.owner = std::make_unique<RingReader>(info.shm_name, info.shm_size,
          info.id, info.capacity, false, options.prefault);
      }
    } catch (const std::runtime_error &) {
      return nullptr;
    }
    mapping.view.store(&mapping.owner->view(), std::memory_order_release);
  }
  return &mapping.owner->view();
}

void Attempt::observe_ring(Notification notification)
{
  if (std::none_of(watched_rings->begin(), watched_rings->end(), [&](const Notification & entry) {
      return entry.counter == notification.counter;
    }))
  {
    // Keep the first observation if the latest-common-time pass reads the ring again.
    watched_rings->push_back(notification);
  }
}

Status Attempt::read(const RingView & ring, Timestamp stamp, bool latest, Sample & sample,
  SearchCursor * cursor)
{
  const auto observed = watch ? observe(ring.header->notification) : Notification{};
  if (watched_rings) {observe_ring(observed);}
  const auto status = ring.lookup(stamp, sample, options.recent_samples, cursor, nullptr, latest);
  if (status != Status::ok) {missing = observed;}
  if (status == Status::ok && (sample.parent == invalid_frame ||
    sample.parent >= snapshot.frames.size()))
  {
    missing = {};
    return Status::busy;
  }
  return status;
}

const Path * Attempt::path(FrameId target, FrameId source, bool prepare) const
{
  // Use high product bits so both IDs contribute even for consecutive frame pairs.
  const auto key = (static_cast<std::uint64_t>(target) << 32) | source;
  const auto hash = (key * 11400714819323198485ULL) >> 32;
  auto & bucket = (*snapshot.paths)[hash % snapshot.paths->size()];
  for (;;) {
    const auto * head = bucket.head.load(std::memory_order_acquire);
    unsigned count = 0;
    for (auto * entry = head; entry; entry = entry->next) {
      const auto * path = entry->path.get();
      if (path->target == target && path->source == source) {return path;}
      ++count;
    }
    // Only explicit preparation may exceed the automatic cache budget.
    if (!prepare && count >= PathBucket::automatic_limit) {return nullptr;}
    std::lock_guard lock(bucket.mutex);
    if (head != bucket.head.load(std::memory_order_relaxed)) {continue;}
    auto path = build_path(*this, target, source);
    return path ? bucket.insert(std::move(path)) : nullptr;
  }
}

Result Attempt::evaluate(FrameId target, FrameId source, Timestamp stamp, bool latest)
{
  missing = {};
  if (const auto * cached = batch ? batch->path : path(target, source)) {
    // Change watchers must observe each ring before its first read.
    // Timed lookups still observe missing samples through Attempt::read.
    if (latest && !watched_rings && cached->multiple_dynamic) {
      if (const auto common = latest_common_time(*cached)) {
        stamp = *common;
        latest = false;
      }
    }
    Leg source_leg, target_leg;
    if (follow(*this, cached->source_edges, cached->source_static, stamp, latest, source_leg) ==
      Status::ok && follow(*this, cached->target_edges, cached->target_static,
      stamp, latest, target_leg, cached->source_edges.size()) == Status::ok)
    {
      return combine(target_leg, source_leg, stamp, latest, needs_common);
    }
    // A cached edge can fail above a historical common ancestor. Resolve
    // both ancestries using the historical samples before choosing an error.
  }

  return walk(target, source, stamp, latest);
}

Result Attempt::walk(FrameId target, FrameId source, Timestamp stamp, bool latest)
{
  std::unordered_map<FrameId, Leg> ancestors;
  Status source_error = Status::disconnected;
  Leg source_leg;
  auto child = source;
  for (unsigned depth = 0; ; ++depth) {
    if (child == target) {return combine({}, source_leg, stamp, latest, needs_common);}
    if (!ancestors.emplace(child, source_leg).second) {
      source_error = Status::cycle;
      break;
    }
    if (!snapshot.frames[child].info.has_buffer) {break;}
    if (depth == options.max_depth) {source_error = Status::cycle; break;}
    const auto * ring = map(child);
    if (!ring) {source_error = Status::mapping_error; break;}
    Sample sample;
    source_error = read(*ring, stamp, latest, sample);
    if (source_error != Status::ok) {break;}
    source_error = Status::disconnected;
    add(source_leg, sample, *ring, latest);
    child = sample.parent;
  }
  const auto source_missing = missing;
  const auto source_child = child;
  missing = {};
  Leg target_leg;
  child = target;
  for (unsigned depth = 0; ; ++depth) {
    const auto common = ancestors.find(child);
    if (common != ancestors.end()) {return combine(target_leg, common->second, stamp, latest, needs_common);}
    if (!snapshot.frames[child].info.has_buffer) {break;}
    if (depth == options.max_depth) {return {Status::cycle};}
    const auto * ring = map(child);
    if (!ring) {return {Status::mapping_error};}
    Sample sample;
    const auto status = read(*ring, stamp, latest, sample);
    if (status != Status::ok) {
      if (inspection) {inspect_failure(child, stamp, status);}
      return {status};
    }
    add(target_leg, sample, *ring, latest);
    child = sample.parent;
  }
  missing = source_missing;
  if (inspection) {inspect_failure(source_child, stamp, source_error);}
  return {source_error};
}

Status Attempt::available(FrameId target, FrameId source, Timestamp stamp)
{
  if (target == source) {return Status::ok;}
  const auto * cached = path(target, source);
  if (cached) {
    // A positive answer only needs the selected parents and common time.
    // Fall back to the full traversal for historical ancestry, errors and waits.
    Timestamp earliest = std::numeric_limits<Timestamp>::max();
    Timestamp latest = std::numeric_limits<Timestamp>::min();
    const auto matches = [&](Timestamp time, bool use_latest) {
        for (const auto * edges : {&cached->source_edges, &cached->target_edges}) {
          for (const auto & edge : *edges) {
            Sample sample;
            if (edge.ring->lookup_parent(time, sample, options.recent_samples, use_latest) !=
              Status::ok || sample.parent != edge.parent)
            {
              return false;
            }
            if (use_latest && !edge.ring->header->is_static) {
              earliest = std::min(earliest, sample.timestamp);
              latest = std::max(latest, sample.timestamp);
            }
          }
        }
        return true;
      };
    if (matches(stamp, stamp == latest_time) && (earliest >= latest || matches(earliest, false))) {
      return Status::ok;
    }
  }
  // The cached path already failed. Walk the historical parents directly.
  missing = {};
  needs_common = false;
  const auto result = walk(target, source, stamp, stamp == latest_time);
  if (result && needs_common) {
    return evaluate(target, source, result.timestamp, false).status;
  }
  return result.status;
}

Result Attempt::lookup(FrameId target, FrameId source, Timestamp stamp)
{
  if (source == target) {
    if (stamp == latest_time && snapshot.frames[source].info.has_buffer &&
      !snapshot.frames[source].info.is_static)
    {
      Sample sample;
      if (const auto * ring = map(source); ring && read(*ring, 0, true, sample) == Status::ok) {
        stamp = sample.timestamp;
      }
    }
    return {Status::ok, {}, stamp};
  }
  const bool latest = stamp == latest_time;
  needs_common = false;
  auto result = evaluate(target, source, stamp, latest);
  if (result && latest && needs_common) {
    result = evaluate(target, source, result.timestamp, false);
  }
  return result;
}
Status Attempt::chain(FrameId target, FrameId source, Timestamp stamp,
  std::vector<FrameId> & output)
{
  const auto check = lookup(target, source, stamp);
  if (!check) {return check.status;}
  auto ancestry = [&](FrameId start, FrameId stop) {
      std::vector<FrameId> frames{start};
      for (unsigned depth = 0; start != stop && depth < options.max_depth; ++depth) {
        const auto * ring = map(start);
        Sample sample;
        if (!ring || read(*ring, check.timestamp, false, sample) != Status::ok) {break;}
        start = sample.parent;
        frames.push_back(start);
      }
      return frames;
    };
  auto from = ancestry(source, target);
  auto to = ancestry(target, source);
  for (auto current = to.begin(); current != to.end(); ++current) {
    const auto common = std::find(from.begin(), from.end(), *current);
    if (common == from.end()) {continue;}
    output.assign(from.begin(), common + 1);
    output.insert(output.end(), std::make_reverse_iterator(current), to.rend());
    return Status::ok;
  }
  return Status::busy;
}
}  // namespace shm_tf::detail
