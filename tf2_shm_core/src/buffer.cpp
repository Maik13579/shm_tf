// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Attach to the listener and coordinate snapshot lifetimes, waits, and lookups.

#include "buffer_internal.hpp"

#include <algorithm>
#include <cerrno>
#include <system_error>
#include <limits>
#include <stdexcept>

namespace tf2_shm
{
namespace
{
using detail::Attempt;
using detail::Snapshot;
using detail::import_frames;
using detail::retain_paths;
constexpr auto acquire = std::memory_order_acquire;
constexpr auto release = std::memory_order_release;

FrameHandle resolve(const Snapshot * snapshot, std::string_view name)
{
  if (!snapshot) {return {};}
  const auto found = snapshot->names.find(std::string(name));
  return found == snapshot->names.end() ? FrameHandle{} :
         FrameHandle{found->second, snapshot->generation};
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
}  // namespace

struct Buffer::Impl
{
  explicit Impl(ClientOptions config)
  : options(std::move(config)), base(namespace_base(options)), discovery_name(base + "_discovery")
  {
    if (options.max_depth == 0 || options.max_depth > 16384 ||
      options.max_retries == 0 || options.max_retries > 1024 || options.recent_samples > 64)
    {
      throw std::invalid_argument("invalid lookup depth, retry count or recent sample limit");
    }
  }

  ClientOptions options;
  std::string base, discovery_name;
  mutable std::mutex graph_mutex;
  mutable std::unique_ptr<SharedMemory> discovery_mapping;
  mutable std::atomic<const DiscoveryHeader *> discovery{nullptr};
  mutable std::shared_ptr<const detail::RegistryMapping> registry;
  mutable std::shared_ptr<const Snapshot> graph;
  Cancellation shutdown;

  const DiscoveryHeader * discover() const
  {
    if (const auto * mapped = discovery.load(acquire)) {return mapped;}
    std::lock_guard lock(graph_mutex);
    if (const auto * mapped = discovery.load(acquire)) {return mapped;}
    try {
      auto mapping = SharedMemory::open(discovery_name, sizeof(DiscoveryHeader));
      const auto * header = static_cast<const DiscoveryHeader *>(mapping.data());
      if (header->magic.load(acquire) != discovery_magic || header->abi != abi_version) {
        throw std::runtime_error("incompatible stable discovery object: " + discovery_name);
      }
      discovery_mapping = std::make_unique<SharedMemory>(std::move(mapping));
      discovery.store(header, release);
      return header;
    } catch (const std::system_error & error) {
      if (error.code().value() == ENOENT) {return nullptr;}
      throw;
    }
  }

  void discard(std::uint64_t token) const
  {
    std::lock_guard lock(graph_mutex);
    const auto * mapped = discovery.load(acquire);
    if (!mapped || mapped->state.load(acquire) != token) {return;}
    std::atomic_store_explicit(&graph, std::shared_ptr<const Snapshot>{}, release);
    std::atomic_store_explicit(&registry, std::shared_ptr<const detail::RegistryMapping>{}, release);
  }

  std::shared_ptr<const detail::RegistryMapping> attach(std::uint64_t token) const
  {
    const auto instance = token & ~online_bit;
    auto current = std::atomic_load_explicit(&registry, acquire);
    if (current && current->header->instance == instance) {return current;}
    std::lock_guard lock(graph_mutex);
    current = std::atomic_load_explicit(&registry, acquire);
    if (current && current->header->instance == instance) {return current;}
    if (discovery.load(acquire)->state.load(acquire) != token) {return {};}
    try {
      current = std::make_shared<detail::RegistryMapping>(instance_base(base, instance),
        instance, options.prefault);
    } catch (const std::runtime_error &) {
      if (discovery.load(acquire)->state.load(acquire) != token) {return {};}
      throw;
    }
    std::atomic_store_explicit(&registry, current, release);
    std::atomic_store_explicit(&graph, std::shared_ptr<const Snapshot>{}, release);
    return current;
  }

  std::shared_ptr<const Snapshot> refresh(const std::shared_ptr<const detail::RegistryMapping> & map,
    const DiscoveryHeader & discovery_header, std::uint64_t token) const
  {
    const auto & header = *map->header;
    const auto revision = header.revision.load(acquire);
    auto previous = std::atomic_load_explicit(&graph, acquire);
    if (previous && previous->token == token && previous->revision == revision) {return previous;}
    if (revision & 1U) {return {};}
    std::lock_guard lock(graph_mutex);
    previous = std::atomic_load_explicit(&graph, acquire);
    if (previous && previous->token == token && previous->revision == revision) {return previous;}
    if (discovery_header.state.load(acquire) != token) {return {};}
    if (previous && (previous->token != token || previous->revision > revision)) {return {};}
    auto fresh = std::make_shared<Snapshot>();
    fresh->registry = map;
    fresh->token = token;
    fresh->revision = revision;
    fresh->generation = token & ~online_bit;
    const auto count = header.frame_count.load(acquire);
    const bool imported = import_frames(*fresh, previous.get(), base, count);
    std::atomic_thread_fence(acquire);
    if (header.revision.load(std::memory_order_relaxed) != revision ||
      discovery_header.state.load(acquire) != token)
    {
      return {};
    }
    if (!imported) {throw std::runtime_error("invalid frame registry descriptors");}
    if (previous) {retain_paths(*fresh, *previous);}
    if (options.eager_mapping) {
      Attempt attempt{*fresh, options};
      for (FrameId id = 1; id <= count; ++id) {
        if (fresh->frames[id].info.has_buffer && !attempt.map(id)) {
          throw std::runtime_error("could not eagerly map frame ring");
        }
      }
    }
    std::atomic_store_explicit(&graph, std::shared_ptr<const Snapshot>(fresh), release);
    return fresh;
  }

  template<class Operation>
  Result run(Operation operation, Timeout timeout, const Cancellation * cancellation = nullptr,
    CheckInterrupt check = nullptr) const
  {
    const bool blocking = timeout > Timeout::zero();
    const auto deadline = blocking ? deadline_after(timeout) : Deadline{};
    unsigned retries = 0;
    bool previously_online = false;
    for (;;) {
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
      try {
        header = discover();
        if (header) {
          if (blocking) {watches[count++] = observe(header->notification);}
          const auto token = header->state.load(acquire);
          if (!(token & online_bit)) {
            if (previously_online) {return {Status::stopped};}
            if (std::atomic_load_explicit(&registry, acquire)) {discard(token);}
          } else {
            current = std::atomic_load_explicit(&graph, acquire);
            if (current && current->token == token) {
              mapped = current->registry;
            } else {
              current.reset();
              mapped = attach(token);
            }
            if (!mapped) {
              result.status = Status::busy;
            } else if (mapped->header->alive_until_ns.load(acquire) >= monotonic_now_ns()) {
              previously_online = true;
              if (blocking) {watches[count++] = observe(mapped->header->notification);}
              if (!current || mapped->header->revision.load(acquire) != current->revision) {
                current = refresh(mapped, *header, token);
              }
              if (!current) {
                result.status = Status::busy;
              } else {
                const auto epoch = mapped->header->epoch.load(acquire);
                Attempt attempt{*current, options, {}, nullptr, blocking};
                result = operation(attempt);
                if (shutdown.cancelled()) {return {Status::stopped};}
                if (!coherent(*current, *header, epoch)) {
                  result.status = Status::busy;
                } else if (attempt.missing.counter && blocking && detail::retryable(result.status)) {
                  watches[count++] = attempt.missing;
                }
              }
            }
          }
        }
      } catch (const std::runtime_error &) {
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
      if (!blocking || !detail::retryable(result.status)) {return result;}
      if (check) {check();}
      const int cancel_fd = cancellation ? cancellation->descriptor() : -1;
      auto waited = header ? (options.use_futex_waitv ?
        wait_many(watches.data(), count, deadline) : WaitStatus::unsupported) :
        detail::wait_for_discovery(discovery_name, deadline, shutdown.descriptor(), cancel_fd);
      if (waited == WaitStatus::unsupported) {
        waited = wait_single(watches[count - 1], deadline, shutdown.descriptor(), cancel_fd);
      }
      if (waited == WaitStatus::interrupted && check) {check();}
      if (waited == WaitStatus::error) {return {Status::wait_error};}
      if (waited == WaitStatus::timeout) {
        const auto final = run(operation, Timeout::zero(), cancellation);
        return final || !detail::retryable(final.status) ? final : Result{Status::timeout};
      }
      retries = 0;
    }
  }

  BatchResult batch(Lookup request, const Timestamp * times, std::size_t count,
    double * output, const double * points, bool advanced) const
  {
    if (count && (!times || !output)) {return {Status::invalid_argument};}
    if (shutdown.cancelled()) {return {Status::stopped};}
    const DiscoveryHeader * discovery_header = nullptr;
    std::shared_ptr<const Snapshot> current;
    try {
      discovery_header = discover();
      if (!discovery_header) {return {Status::listener_unavailable};}
      const auto token = discovery_header->state.load(acquire);
      if (!(token & online_bit)) {return {Status::listener_unavailable};}
      const auto mapped = attach(token);
      if (!mapped) {return {Status::busy};}
      if (mapped->header->alive_until_ns.load(acquire) < monotonic_now_ns()) {
        return {Status::listener_unavailable};
      }
      current = refresh(mapped, *discovery_header, token);
      if (!current) {return {Status::busy};}
    } catch (const std::runtime_error &) {
      return {Status::mapping_error};
    }
    const auto & header = *current->registry->header;
    for (const auto handle : {request.target, request.source, advanced ? request.fixed : request.source}) {
      const auto status = validate(*current, handle);
      if (status != Status::ok) {return {status};}
    }
    const auto epoch = header.epoch.load(acquire);
    std::vector<SearchCursor> cursors(current->frames.size());
    Attempt attempt{*current, options, {}, &cursors};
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

    Result fixed{Status::ok};
    if (advanced && count) {
      fixed = lookup(request.target.id, request.fixed.id, request.target_time);
      if (!fixed) {return {fixed.status};}
    }
    for (std::size_t i = 0; i < count; ++i) {
      auto result = lookup(advanced ? request.fixed.id : request.target.id, request.source.id, times[i]);
      if (!result) {return {result.status, i};}
      const auto pose = advanced ? fixed.pose * result.pose : result.pose;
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
      return {attempt.path(target.id, source.id) ? Status::ok : Status::disconnected};
    }, {}).status;
}

void Buffer::clearCache()
{
  std::lock_guard lock(impl_->graph_mutex);
  std::atomic_store_explicit(&impl_->graph, std::shared_ptr<const Snapshot>{}, release);
  std::atomic_store_explicit(&impl_->registry, std::shared_ptr<const detail::RegistryMapping>{},
    release);
}

Status Buffer::bufferInfo(BufferInfo & output) const
{
  const auto result = impl_->run([&](Attempt & attempt) -> Result {
      return {attempt.buffer_info(impl_->base, output)};
    }, {});
  if (!result) {output = {};}
  return result.status;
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
  return impl_->run([&](Attempt & attempt) -> Result {
      const auto to = resolve(&attempt.snapshot, target);
      const auto from = resolve(&attempt.snapshot, source);
      if (!to || !from) {return {Status::unknown_frame};}
      return attempt.lookup(to.id, from.id, stamp);
    }, timeout, cancellation, check);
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
Result full(Attempt & attempt, const Lookup & query)
{
  for (const auto handle : {query.target, query.source, query.fixed}) {
    const auto status = validate(attempt.snapshot, handle);
    if (status != Status::ok) {return {status};}
  }
  const auto from = attempt.lookup(query.fixed.id, query.source.id, query.source_time);
  if (!from) {return from;}
  const auto to = attempt.lookup(query.target.id, query.fixed.id, query.target_time);
  if (!to) {return to;}
  return {Status::ok, to.pose * from.pose, to.timestamp};
}
}  // namespace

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
}  // namespace tf2_shm
