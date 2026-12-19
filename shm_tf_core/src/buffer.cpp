// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Attach to the listener and coordinate snapshot lifetimes, waits, and lookups.

#include "buffer_internal.hpp"
#include "registry_internal.hpp"
#include "shm_tf_core/async_waiter.hpp"
#include "shm_tf_core/detail/trace.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <system_error>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace shm_tf
{
namespace
{
using detail::Attempt;
using detail::Snapshot;
constexpr auto acquire = std::memory_order_acquire;
constexpr std::chrono::milliseconds interrupt_check_interval{200};

enum class WaitKind {lookup, graph_change, transform_change};

// Only cache IDs. Check the name in the current snapshot before reuse, even
// when two namespaces or listener generations assign the same ID.
using FrameHints = std::array<FrameId, 8>;
thread_local FrameHints target_hints{}, source_hints{};

FrameId find_frame(const detail::FrameTable & frames, std::string_view name, FrameHints & hints)
{
  auto & id = hints[name.size() % hints.size()];
  if (id && id < frames.size() && frames[id].info.name == name) {return id;}
  id = frames.find(name);
  return id;
}

FrameHandle resolve(const Snapshot * snapshot, std::string_view name)
{
  if (!snapshot) {return {};}
  const auto id = snapshot->frames.find(name);
  return id == invalid_frame ? FrameHandle{} : FrameHandle{id, snapshot->generation};
}

Status validate(const Snapshot & snapshot, FrameHandle handle)
{
  if (!handle) {return Status::unknown_frame;}
  if (handle.generation != snapshot.generation || handle.id >= snapshot.frames.size()) {
    return Status::stale_handle;
  }
  return Status::ok;
}

bool coherent(const Snapshot & snapshot, const DiscoveryHeader & discovery, std::uint64_t epoch)
{
  std::atomic_thread_fence(acquire);
  const auto & header = *snapshot.registry->header;
  return header.revision.load(std::memory_order_relaxed) == snapshot.revision &&
         header.epoch.load(std::memory_order_relaxed) == epoch &&
         discovery.state.load(acquire) == snapshot.token;
}

Deadline deadline_after(Buffer::Timeout timeout)
{
  const auto now = std::chrono::steady_clock::now();
  return timeout >= Deadline::max() - now ? Deadline::max() : now + timeout;
}

template<class Sleep>
WaitStatus wait_with_interrupt_check(Deadline deadline, Buffer::CheckInterrupt check, Sleep sleep)
{
  if (!check) {return sleep(deadline);}
  for (;;) {
    check();
    // A runtime can queue an interrupt without waking the thread in the syscall.
    // Recheck the runtime on the same captured notifications and keep the original deadline.
    const auto sleep_deadline = std::min(deadline, deadline_after(interrupt_check_interval));
    const auto waited = sleep(sleep_deadline);
    if (waited == WaitStatus::interrupted) {check();}
    if (waited != WaitStatus::timeout) {return waited;}
    if (sleep_deadline == deadline) {
      check();
      return waited;
    }
  }
}

bool same_transform(const Result & lhs, const Result & rhs)
{
  const auto & a = lhs.pose.rotation.coeffs();
  const auto & b = rhs.pose.rotation.coeffs();
  return lhs.timestamp == rhs.timestamp && lhs.pose.translation == rhs.pose.translation &&
         (a == b || a == -b);
}
}  // namespace

struct Buffer::Impl
{
  explicit Impl(ClientOptions config)
  : cache(detail::make_graph_cache(std::move(config))), options(cache->options)
  {}

  const std::shared_ptr<detail::GraphCache> cache;
  const ClientOptions & options;
  Cancellation shutdown;

  // Keep the OS wait and its instrumentation out of the fast lookup instantiations.
  template<WaitKind kind>
  [[gnu::noinline]] WaitStatus wait_for_update(bool discovered, const Notification * watches,
    std::size_t count, Deadline deadline, const Cancellation * cancellation,
    CheckInterrupt check, [[maybe_unused]] Status reason) const
  {
    const int cancel_fd = cancellation ? cancellation->descriptor() : -1;
    return wait_with_interrupt_check(deadline, check, [&](Deadline sleep_deadline) {
        if constexpr (kind == WaitKind::lookup) {
          SHM_TF_TRACE(lookup_wait_begin, static_cast<int>(reason), count);
        }
        auto waited = discovered ? (options.use_futex_waitv ?
          wait_many(watches, count, sleep_deadline) : WaitStatus::unsupported) :
          detail::wait_for_discovery(cache->discovery_name, sleep_deadline, shutdown.descriptor(),
            cancel_fd);
        if (waited == WaitStatus::unsupported) {
          waited = wait_single(watches[count - 1], sleep_deadline, shutdown.descriptor(), cancel_fd);
        }
        if constexpr (kind == WaitKind::lookup) {
          SHM_TF_TRACE(lookup_wait_end, static_cast<int>(waited));
        }
        return waited;
      });
  }

  WaitStatus wait_for_transform_update(std::vector<Notification> & ring_watches,
    const Notification * watches, std::size_t count, Deadline deadline,
    const Cancellation * cancellation, CheckInterrupt check) const
  {
    // Keep shared counters first. The fallback handles local cancellation using poll.
    const std::size_t local_count = cancellation ? 2 : 1;
    ring_watches.insert(ring_watches.end(), watches + local_count, watches + count);
    const auto shared_count = ring_watches.size();
    const bool use_waitv = options.use_futex_waitv && shared_count + local_count <= 128;
    if (use_waitv) {
      ring_watches.insert(ring_watches.end(), watches, watches + local_count);
    }
    return wait_with_interrupt_check(deadline, check, [&](Deadline sleep_deadline) {
        if (use_waitv) {
          const auto waited = wait_many(ring_watches.data(), ring_watches.size(), sleep_deadline);
          if (waited != WaitStatus::unsupported) {return waited;}
        }
        return wait_many_fallback(ring_watches.data(), shared_count, sleep_deadline,
          shutdown.descriptor(), cancellation ? cancellation->descriptor() : -1);
      });
  }

  template<WaitKind kind = WaitKind::lookup, class Operation>
  Result run(Operation operation, Timeout timeout, const Cancellation * cancellation = nullptr,
    CheckInterrupt check = nullptr, LookupObservation * observation = nullptr,
    bool previously_online = false, std::optional<std::uint32_t> * incompatible_abi = nullptr) const
  {
    const bool blocking = timeout > Timeout::zero();
    const bool watching = blocking || observation;
    const auto deadline = blocking ? deadline_after(timeout) : Deadline{};
    constexpr bool transform_watch = kind == WaitKind::transform_change;
    std::conditional_t<transform_watch, std::vector<Notification>, std::nullptr_t> transform_watches{};
    unsigned retries = 0;
    for (;;) {
      if constexpr (transform_watch) {transform_watches.clear();}
      if (shutdown.cancelled()) {return {Status::stopped};}
      const auto local = blocking ? observe(shutdown.word()) : Notification{};
      if (local.observed) {return {Status::stopped};}
      std::array<Notification, 5> watches{local};
      std::size_t count = 1;
      if (cancellation) {
        watches[count] = observe(cancellation->word());
        if (watches[count++].observed) {return {Status::cancelled};}
      }
      Result result{Status::listener_unavailable};
      const DiscoveryHeader * header = nullptr;
      std::shared_ptr<const detail::RegistryMapping> mapped;
      std::shared_ptr<const Snapshot> current;
      const auto acquire_snapshot = [&]() {
          const auto unavailable = kind == WaitKind::graph_change && previously_online ?
            Status::stopped : Status::listener_unavailable;
          header = cache->discover();
          if (!header) {return unavailable;}
          if (watching) {watches[count++] = observe(header->notification);}
          const auto token = header->state.load(acquire);
          if (!(token & online_bit)) {
            if (previously_online && !transform_watch) {return Status::stopped;}
            if (std::atomic_load_explicit(&cache->registry, acquire)) {cache->discard(token);}
            return Status::listener_unavailable;
          }
          current = std::atomic_load_explicit(&cache->graph, acquire);
          if (!current || current->token != token) {
            current.reset();
            mapped = cache->attach(token);
            if (!mapped) {return Status::busy;}
          }
          const auto & registry = *(current ? current->registry : mapped)->header;
          previously_online = true;
          if (watching) {watches[count++] = observe(registry.notification);}
          if (current && registry.revision.load(acquire) == current->revision) {return Status::ok;}

          // The snapshot pins the registry until refresh replaces it. Keep the
          // notification alive even when refresh fails and the caller waits.
          if (current) {mapped = current->registry;}
          current = cache->refresh(mapped, *header, token);
          return current ? Status::ok : Status::busy;
        };
      try {
        result.status = acquire_snapshot();
        if (result.status == Status::stopped) {return {Status::stopped};}
        if (result.status == Status::ok) {
          const auto epoch = current->registry->header->epoch.load(acquire);
          Attempt attempt{*current, options, {}, nullptr, watching};
          if constexpr (transform_watch) {
            if (blocking) {attempt.watched_rings = &transform_watches;}
          }
          result = operation(attempt);
          if (shutdown.cancelled()) {return {Status::stopped};}
          if (!coherent(*current, *header, epoch)) {
            result.status = Status::busy;
          } else if (!transform_watch && attempt.missing.counter &&
            watching && detail::retryable(result.status))
          {
            watches[count++] = attempt.missing;
          }
        }
      } catch (const std::runtime_error & error) {
        if (incompatible_abi) {
          if (const auto * abi_error = dynamic_cast<const detail::RegistryAbiError *>(&error)) {
            *incompatible_abi = abi_error->found;
          }
        }
        return {Status::mapping_error};
      }

      if (cancellation && cancellation->cancelled()) {return {Status::cancelled};}
      result.retries = retries;
      if (result.status == Status::busy && retries < options.max_retries &&
        (!blocking || std::chrono::steady_clock::now() < deadline))
      {
        ++retries;
        continue;
      }
      if (observation && detail::retryable(result.status)) {
        std::copy(watches.begin() + 1, watches.begin() + count, observation->watches.begin());
        if (current) {observation->snapshot = current;}
        else {observation->snapshot = mapped;}
        observation->retryable = true;
        observation->needs_discovery = !header;
      }
      if (!blocking || !detail::retryable(result.status)) {return result;}
      WaitStatus waited;
      if constexpr (transform_watch) {
        waited = header ? wait_for_transform_update(transform_watches, watches.data(), count,
            deadline, cancellation, check) : wait_for_update<kind>(false, watches.data(), count,
            deadline, cancellation, check, result.status);
      } else {
        waited = wait_for_update<kind>(header != nullptr, watches.data(), count, deadline,
            cancellation, check, result.status);
      }
      if (waited == WaitStatus::error) {return {Status::wait_error};}
      if (waited == WaitStatus::timeout) {
        const auto final = run<kind>(operation, Timeout::zero(), cancellation, nullptr, nullptr,
            kind == WaitKind::graph_change && previously_online);
        return final || !detail::retryable(final.status) ? final : Result{Status::timeout};
      }
      retries = 0;
    }
  }

  template<bool check_only = false>
  Result lookup_names(std::string_view target, std::string_view source, Timestamp stamp,
    Timeout timeout, const Cancellation * cancellation, CheckInterrupt check,
    LookupObservation * observation = nullptr, LookupInspection * inspection = nullptr) const
  {
    return run([&](Attempt & attempt) -> Result {
        if (inspection) {*inspection = {};}
        const auto & frames = attempt.snapshot.frames;
        const auto to = find_frame(frames, target, target_hints);
        if (target == source && detail::valid_frame_name(target)) {
          // A message expressed in the fixed frame needs no TF edge. This lets
          // RViz display a map while localization is still waiting for a pose.
          if constexpr (check_only) {return {Status::ok};}
          return to ? attempt.lookup(to, to, stamp) : Result{Status::ok, {}, stamp};
        }
        const auto from = find_frame(frames, source, source_hints);
        if (!to || !from) {
          if (inspection) {
            inspection->unknown_target = !to;
            inspection->unknown_source = !from;
          }
          return {Status::unknown_frame};
        }
        if constexpr (check_only) {return {attempt.available(to, from, stamp)};}
        attempt.inspection = inspection;
        return attempt.lookup(to, from, stamp);
      }, timeout, cancellation, check, observation);
  }

  BatchResult batch(Lookup request, const Timestamp * times, std::size_t count,
    double * output, const double * points, bool advanced) const
  {
    if (count && (!times || !output)) {return {Status::invalid_argument};}
    if (shutdown.cancelled()) {return {Status::stopped};}
    const DiscoveryHeader * discovery_header = nullptr;
    std::shared_ptr<const Snapshot> current;
    try {
      discovery_header = cache->discover();
      if (!discovery_header) {return {Status::listener_unavailable};}
      const auto token = discovery_header->state.load(acquire);
      if (!(token & online_bit)) {return {Status::listener_unavailable};}
      const auto mapped = cache->attach(token);
      if (!mapped) {return {Status::busy};}
      current = cache->refresh(mapped, *discovery_header, token);
      if (!current) {return {Status::busy};}
    } catch (const std::runtime_error &) {
      return {Status::mapping_error};
    }
    const auto & header = *current->registry->header;
    for (const auto handle : {request.target, request.source}) {
      const auto status = validate(*current, handle);
      if (status != Status::ok) {return {status};}
    }
    if (advanced) {
      const auto status = validate(*current, request.fixed);
      if (status != Status::ok) {return {status};}
    }
    const auto epoch = header.epoch.load(acquire);
    Attempt attempt{*current, options};
    auto lookup = [&](FrameId target, FrameId source, Timestamp stamp) {
        Result result;
        for (unsigned retry = 0; retry <= options.max_retries; ++retry) {
          result = attempt.lookup(target, source, stamp);
          if (result.status != Status::busy || !coherent(*current, *discovery_header, epoch)) {break;}
        }
        if (!coherent(*current, *discovery_header, epoch) || shutdown.cancelled())
        {
          result.status = Status::busy;
        }
        return result;
      };

    const auto via = advanced ? request.fixed.id : request.target.id;
    const bool compose = via != request.target.id;
    Result fixed{Status::ok};
    if (compose && count) {
      fixed = lookup(request.target.id, via, request.target_time);
      if (!fixed) {return {fixed.status};}
    }
    detail::BatchSearch search;
    if (count > 1 && via != request.source.id) {
      search.path = attempt.path(via, request.source.id);
      if (search.path) {
        search.cursors.resize(search.path->source_edges.size() + search.path->target_edges.size());
      }
      attempt.batch = &search;
    }
    for (std::size_t i = 0; i < count; ++i) {
      auto result = lookup(via, request.source.id, times[i]);
      if (!result) {return {result.status, i};}
      const auto pose = compose ? fixed.pose * result.pose : result.pose;
      if (points) {
        Eigen::Map<Eigen::Vector3d> point(output + 3 * i);
        point = pose.apply(Eigen::Map<const Eigen::Vector3d>(points + 3 * i));
      } else {
        Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::RowMajor>> matrix(output + 16 * i);
        matrix = pose.matrix();
      }
    }
    return {Status::ok, count};
  }
};

Buffer::Buffer(ClientOptions options) : impl_(std::make_unique<Impl>(options)) {}
Buffer::~Buffer() {close();}

void Buffer::close() noexcept
{
  impl_->shutdown.cancel();
}

FrameHandle Buffer::getFrameId(std::string_view name) const
{
  FrameHandle result;
  const auto status = impl_->run([&](Attempt & attempt) -> Result {
      result = resolve(&attempt.snapshot, name);
      return {result ? Status::ok : Status::unknown_frame};
    }, {});
  return status ? result : FrameHandle{};
}

Status Buffer::preload(FrameHandle frame) const
{
  return impl_->run([&](Attempt & attempt) -> Result {
      const auto status = validate(attempt.snapshot, frame);
      if (status != Status::ok) {return {status};}
      return {!attempt.snapshot.frames[frame.id].info.has_buffer || attempt.map(frame.id) ?
        Status::ok : Status::mapping_error};
    }, {}).status;
}

Status Buffer::prepare(FrameHandle target, FrameHandle source) const
{
  return impl_->run([&](Attempt & attempt) -> Result {
      for (const auto handle : {target, source}) {
        const auto status = validate(attempt.snapshot, handle);
        if (status != Status::ok) {return {status};}
      }
      return {attempt.path(target.id, source.id, true) ? Status::ok : Status::disconnected};
    }, {}).status;
}

void Buffer::clearCache()
{
  impl_->cache->clear();
}
Status Buffer::bufferInfo(BufferInfo & output) const
{
  return bufferInfo(output, nullptr);
}

Status Buffer::bufferInfo(BufferInfo & output, std::optional<std::uint32_t> * incompatible_abi) const
{
  if (incompatible_abi) {incompatible_abi->reset();}
  const auto result = impl_->run([&](Attempt & attempt) -> Result {
      return {attempt.buffer_info(impl_->cache->base, output)};
    }, {}, nullptr, nullptr, nullptr, false, incompatible_abi);
  if (!result) {output = {};}
  return result.status;
}

const std::string & Buffer::discoveryName() const noexcept
{
  return impl_->cache->discovery_name;
}

Status Buffer::frameTopology(std::vector<FrameInfo> & output) const
{
  const auto result = impl_->run([&](Attempt & attempt) -> Result {
      const auto & frames = attempt.snapshot.frames;
      output.clear();
      output.reserve(frames.size() - 1);
      for (std::size_t i = 1; i < frames.size(); ++i) {output.push_back(frames[i].info);}
      return {Status::ok};
    }, {});
  if (!result) {output.clear();}
  return result.status;
}

Status Buffer::waitForGraphChange(GraphVersion since, GraphVersion & current, Timeout timeout,
  const Cancellation * cancellation, CheckInterrupt check) const
{
  if (timeout < Timeout::zero()) {return Status::invalid_argument;}
  GraphVersion observed;
  const auto result = impl_->run<WaitKind::graph_change>([&](Attempt & attempt) -> Result {
      observed = {attempt.snapshot.generation, attempt.snapshot.revision};
      if (observed.instance == since.instance && observed.revision == since.revision) {
        return {Status::empty};  // No newer graph yet. Wait on discovery and the registry.
      }
      return {Status::ok};
    }, timeout, cancellation, check, nullptr, since.instance != 0);
  if (result) {current = observed;}
  return result.status == Status::empty || result.status == Status::listener_unavailable ?
         Status::timeout : result.status;
}

Result Buffer::waitForTransformChange(std::string_view target, std::string_view source,
  const Result * previous, Timeout timeout, const Cancellation * cancellation,
  CheckInterrupt check) const
{
  if (timeout < Timeout::zero() || !detail::valid_frame_name(target) ||
    !detail::valid_frame_name(source))
  {
    return {Status::invalid_argument};
  }
  auto result = impl_->run<WaitKind::transform_change>([&](Attempt & attempt) -> Result {
      const auto to = resolve(&attempt.snapshot, target);
      const auto from = resolve(&attempt.snapshot, source);
      if ((!to || !from) && target != source) {return {Status::unknown_frame};}
      const auto current = to ? attempt.lookup(to.id, from.id, latest_time) : Result{Status::ok};
      if (current && previous && *previous && same_transform(current, *previous)) {
        return {Status::empty};
      }
      if (current.status == Status::cycle || current.status == Status::past) {
        return {Status::empty};
      }
      return current;
    }, timeout, cancellation, check);
  if (detail::retryable(result.status)) {result.status = Status::timeout;}
  return result;
}

Status Buffer::frameHistory(std::string_view name, FrameHistory & output,
  std::string * parent_name) const
{
  const auto result = impl_->run([&](Attempt & attempt) -> Result {
      const auto frame = resolve(&attempt.snapshot, name);
      if (!frame) {return {Status::unknown_frame};}
      const auto status = attempt.history(frame.id, output);
      if (status == Status::ok && parent_name) {
        *parent_name = attempt.snapshot.frames[output.frame.parent].info.name;
      }
      return {status};
    }, {});
  if (!result) {
    output = {};
    if (parent_name) {parent_name->clear();}
  }
  return result.status;
}

std::vector<Buffer::FrameHistory> Buffer::frameHistory() const
{
  std::vector<FrameHistory> frames;
  const auto result = impl_->run([&](Attempt & attempt) -> Result {
      const auto count = attempt.snapshot.frames.size();
      frames.clear();
      frames.reserve(count - 1);
      for (std::size_t i = 1; i < count; ++i) {
        attempt.history(static_cast<FrameId>(i), frames.emplace_back());
      }
      return {Status::ok};
    }, {});
  if (!result) {frames.clear();}
  return frames;
}

FrameHandle Buffer::getParent(FrameHandle child, Timestamp stamp) const
{
  FrameHandle parent;
  const auto status = impl_->run([&](Attempt & attempt) -> Result {
      const auto valid = validate(attempt.snapshot, child);
      if (valid != Status::ok) {return {valid};}
      const auto * ring = attempt.map(child.id);
      if (!ring) {return {Status::unknown_frame};}
      Sample sample;
      const auto found = attempt.read(*ring, stamp, true, sample);
      if (found == Status::ok) {parent = {sample.parent, attempt.snapshot.generation};}
      return {found};
    }, {});
  return status ? parent : FrameHandle{};
}

Result Buffer::lookupTransform(std::string_view target, std::string_view source, Timestamp stamp,
  Timeout timeout) const
{
  return lookupTransform(target, source, stamp, timeout, nullptr);
}

Result Buffer::lookupTransform(std::string_view target, std::string_view source, Timestamp stamp,
  Timeout timeout, const Cancellation * cancellation, CheckInterrupt check) const
{
  return impl_->lookup_names(target, source, stamp, timeout, cancellation, check);
}

Buffer::LookupObservation Buffer::observeLookup(
  std::string_view target, std::string_view source, Timestamp stamp) const
{
  LookupObservation observation;
  observation.result = impl_->lookup_names(target, source, stamp, {}, nullptr, nullptr, &observation);
  return observation;
}

std::shared_ptr<AsyncWaiter> Buffer::asyncWaiter() const
{
  auto & cache = *impl_->cache;
  if (!cache.options.use_futex_waitv || !AsyncWaiter::supported()) {return {};}
  std::lock_guard lock(cache.graph_mutex);
  if (auto existing = cache.async_waiter.lock()) {return existing;}
  auto worker = std::make_shared<AsyncWaiter>(cache.discovery_name);
  cache.async_waiter = worker;
  return worker;
}

Buffer::LookupInspection Buffer::inspectLookup(
  std::string_view target, std::string_view source, Timestamp stamp) const
{
  LookupInspection inspection;
  const auto result = impl_->lookup_names(target, source, stamp, {}, nullptr, nullptr,
      nullptr, &inspection);
  // A retry can leave the attempted snapshot behind before another is available.
  if (result.status != Status::unknown_frame && result.status != Status::past &&
    result.status != Status::future && result.status != Status::empty)
  {
    inspection = {};
  }
  inspection.result = result;
  return inspection;
}

Result Buffer::lookupTransform(FrameHandle target, FrameHandle source, Timestamp stamp,
  Timeout timeout, CheckInterrupt check) const
{
  return impl_->run([&](Attempt & attempt) -> Result {
      for (const auto handle : {target, source}) {
        const auto status = validate(attempt.snapshot, handle);
        if (status != Status::ok) {return {status};}
      }
      return attempt.lookup(target.id, source.id, stamp);
    }, timeout, nullptr, check);
}

namespace
{
template<bool check_only = false>
Result full(Attempt & attempt, const Lookup & query)
{
  for (const auto handle : {query.target, query.source, query.fixed}) {
    const auto status = validate(attempt.snapshot, handle);
    if (status != Status::ok) {return {status};}
  }
  if constexpr (check_only) {
    const auto from = attempt.available(query.fixed.id, query.source.id, query.source_time);
    return {from == Status::ok ?
      attempt.available(query.target.id, query.fixed.id, query.target_time) : from};
  }
  const auto from = attempt.lookup(query.fixed.id, query.source.id, query.source_time);
  if (!from) {return from;}
  const auto to = attempt.lookup(query.target.id, query.fixed.id, query.target_time);
  if (!to) {return to;}
  if (query.target.id == query.fixed.id) {return {Status::ok, from.pose, to.timestamp};}
  if (query.source.id == query.fixed.id) {return to;}
  return {Status::ok, to.pose * from.pose, to.timestamp};
}
}  // namespace

Buffer::LookupObservation Buffer::observeLookup(std::string_view target, Timestamp target_time,
  std::string_view source, Timestamp source_time, std::string_view fixed) const
{
  LookupObservation observation;
  observation.result = impl_->run([&](Attempt & attempt) {
      return full(attempt, {resolve(&attempt.snapshot, target), resolve(&attempt.snapshot, source),
        target_time, source_time, resolve(&attempt.snapshot, fixed)});
    }, {}, nullptr, nullptr, &observation);
  return observation;
}

Result Buffer::lookupTransform(std::string_view target, Timestamp target_time,
  std::string_view source, Timestamp source_time, std::string_view fixed, Timeout timeout) const
{
  return lookupTransform(target, target_time, source, source_time, fixed, timeout, nullptr);
}

Result Buffer::lookupTransform(std::string_view target, Timestamp target_time,
  std::string_view source, Timestamp source_time, std::string_view fixed,
  Timeout timeout, const Cancellation * cancellation, CheckInterrupt check) const
{
  return impl_->run([&](Attempt & attempt) {
      return full(attempt, {resolve(&attempt.snapshot, target), resolve(&attempt.snapshot, source),
          target_time, source_time, resolve(&attempt.snapshot, fixed)});
    }, timeout, cancellation, check);
}

Result Buffer::lookupTransform(FrameHandle target, Timestamp target_time,
  FrameHandle source, Timestamp source_time, FrameHandle fixed, Timeout timeout,
  CheckInterrupt check) const
{
  return impl_->run([&](Attempt & attempt) {
      return full(attempt, {target, source, target_time, source_time, fixed});
    }, timeout, nullptr, check);
}

Status Buffer::transformStatus(std::string_view target, std::string_view source, Timestamp stamp,
  Timeout timeout, const Cancellation * cancellation, CheckInterrupt check) const
{
  return impl_->lookup_names<true>(target, source, stamp, timeout, cancellation, check).status;
}

Status Buffer::transformStatus(FrameHandle target, FrameHandle source, Timestamp stamp,
  Timeout timeout, CheckInterrupt check) const
{
  return impl_->run([&](Attempt & attempt) -> Result {
      for (const auto handle : {target, source}) {
        const auto status = validate(attempt.snapshot, handle);
        if (status != Status::ok) {return {status};}
      }
      return {attempt.available(target.id, source.id, stamp)};
    }, timeout, nullptr, check).status;
}

Status Buffer::transformStatus(std::string_view target, Timestamp target_time,
  std::string_view source, Timestamp source_time, std::string_view fixed, Timeout timeout,
  const Cancellation * cancellation, CheckInterrupt check) const
{
  return impl_->run([&](Attempt & attempt) {
      return full<true>(attempt, {resolve(&attempt.snapshot, target), resolve(&attempt.snapshot, source),
          target_time, source_time, resolve(&attempt.snapshot, fixed)});
    }, timeout, cancellation, check).status;
}

Status Buffer::transformStatus(FrameHandle target, Timestamp target_time,
  FrameHandle source, Timestamp source_time, FrameHandle fixed, Timeout timeout,
  CheckInterrupt check) const
{
  return impl_->run([&](Attempt & attempt) {
      return full<true>(attempt, {target, source, target_time, source_time, fixed});
    }, timeout, nullptr, check).status;
}

Status Buffer::frameChain(std::string_view target, Timestamp target_time, std::string_view source,
  Timestamp source_time, std::string_view fixed, std::vector<std::string> & output) const
{
  output.clear();
  const auto status = impl_->run([&](Attempt & attempt) -> Result {
      const auto a = resolve(&attempt.snapshot, target);
      const auto b = resolve(&attempt.snapshot, source);
      const auto c = resolve(&attempt.snapshot, fixed);
      if (!a || !b || !c) {return {Status::unknown_frame};}
      std::vector<FrameId> path, tail;
      auto result = attempt.chain(c.id, b.id, source_time, path);
      if (result != Status::ok) {return {result};}
      result = attempt.chain(a.id, c.id, target_time, tail);
      if (result != Status::ok) {return {result};}
      output.clear();
      for (const auto id : path) {output.push_back(attempt.snapshot.frames[id].info.name);}
      for (std::size_t i = 1; i < tail.size(); ++i) {
        output.push_back(attempt.snapshot.frames[tail[i]].info.name);
      }
      return {Status::ok};
    }, {});
  if (!status) {output.clear();}
  return status.status;
}

VelocityResult Buffer::lookupVelocity(std::string_view tracking, std::string_view observation,
  std::string_view reference, const Eigen::Vector3d & point, std::string_view point_frame,
  Timestamp time, Timeout interval) const
{
  VelocityResult velocity;
  const auto result = impl_->run([&](Attempt & attempt) -> Result {
      const auto a = resolve(&attempt.snapshot, tracking);
      const auto b = resolve(&attempt.snapshot, observation);
      const auto c = resolve(&attempt.snapshot, reference);
      const auto d = resolve(&attempt.snapshot, point_frame);
      if (!a || !b || !c || !d) {return {Status::unknown_frame};}
      velocity = detail::velocity(attempt, a.id, b.id, c.id, point, d.id, time, interval);
      return {velocity.status};
    }, {});
  velocity.status = result.status;
  return velocity;
}

BatchResult Buffer::batch(FrameHandle target, FrameHandle source, const Timestamp * times,
  std::size_t count, double * output, const double * points) const
{
  return impl_->batch({target, source, 0, 0, {}}, times, count, output, points, false);
}

BatchResult Buffer::batch(FrameHandle target, Timestamp target_time, FrameHandle source,
  FrameHandle fixed, const Timestamp * times, std::size_t count, double * output,
  const double * points) const
{
  return impl_->batch({target, source, target_time, 0, fixed}, times, count, output, points, true);
}
}  // namespace shm_tf
