// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_shm_core/detail/direct_writer_cache.hpp"

#include <dlfcn.h>

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <unordered_map>

namespace
{
using Broadcaster = tf2_ros::TransformBroadcaster;
using Transform = geometry_msgs::msg::TransformStamped;
using Batch = std::vector<Transform>;
using tf2_shm::InsertStatus;
using Clock = std::chrono::steady_clock;

enum class Mode {shm_only, shm_then_tf, tf_then_shm};

std::string_view env(const char * name)
{
  const auto * value = std::getenv(name);
  return value ? value : "";
}

tf2_shm::NamespaceOptions shared_namespace()
{
  tf2_shm::NamespaceOptions options;
  if (const auto name = env("TF2_SHM_NAMESPACE"); !name.empty()) {options.shm_namespace = name;}
  if (const auto name = env("TF2_SHM_PREFIX"); !name.empty()) {options.shm_prefix = name;}
  if (const auto domain = env("TF2_SHM_BROADCAST_DOMAIN_ID"); !domain.empty()) {
    std::uint64_t id{};
    const auto * end = domain.data() + domain.size();
    const auto parsed = std::from_chars(domain.data(), end, id);
    if (parsed.ec != std::errc{} || parsed.ptr != end) {
      throw std::invalid_argument("invalid TF2_SHM_BROADCAST_DOMAIN_ID");
    }
    options.domain_id = id;
  }
  return options;
}

Mode mode()
{
  const auto setting = env("TF2_SHM_BROADCAST_MODE");
  if (setting == "shm_only") {return Mode::shm_only;}
  if (setting == "tf_then_shm") {return Mode::tf_then_shm;}
  if (setting.empty() || setting == "shm_then_tf") {return Mode::shm_then_tf;}
  throw std::invalid_argument("invalid TF2_SHM_BROADCAST_MODE");
}

std::unordered_map<std::string, std::string> parse_edges(std::string_view edges)
{
  std::unordered_map<std::string, std::string> parents;
  for (;;) {
    const auto comma = edges.find(',');
    const auto edge = edges.substr(0, comma);
    const auto colon = edge.find(':');
    if (colon == 0 || colon == std::string_view::npos || colon + 1 == edge.size() ||
      edge.find(':', colon + 1) != std::string_view::npos ||
      edge.find_first_of(" \t\r\n") != std::string_view::npos)
    {
      throw std::invalid_argument("TF2_SHM_BROADCAST_EDGES requires parent:child entries");
    }
    const auto parent = edge.substr(0, colon);
    const auto child = edge.substr(colon + 1);
    if (parent.front() == '/' || child.front() == '/' || parent == child ||
      parent.size() >= tf2_shm::frame_name_bytes || child.size() >= tf2_shm::frame_name_bytes ||
      !parents.emplace(child, parent).second)
    {
      throw std::invalid_argument("TF2_SHM_BROADCAST_EDGES has an invalid or repeated child");
    }
    if (comma == std::string_view::npos) {return parents;}
    edges.remove_prefix(comma + 1);
  }
}

struct Runtime
{
  explicit Runtime(std::string_view edges)
  : parents(parse_edges(edges)), caller(env("TF2_SHM_BROADCAST_CALLER")),
    order(mode()), writers(shared_namespace()) {}

  bool matches(const Transform & transform) const
  {
    const auto it = parents.find(transform.child_frame_id);
    return it != parents.end() && it->second == transform.header.frame_id;
  }

  bool matches_caller(const void * address) const
  {
    if (caller.empty()) {return true;}
    Dl_info info{};
    if (!dladdr(address, &info) || !info.dli_fname) {return false;}
    const std::string_view path(info.dli_fname);
    const auto slash = path.find_last_of('/');
    return (slash == std::string_view::npos ? path : path.substr(slash + 1)) == caller;
  }

  void report(const Transform & transform, const char * reason)
  {
    const auto now = Clock::now();
    if (now < report_after) {return;}
    report_after = now + std::chrono::seconds(1);
    std::fprintf(stderr, "tf2_shm_broadcaster_preload: %s -> %s: %s\n",
      transform.header.frame_id.c_str(), transform.child_frame_id.c_str(), reason);
  }

  void write(const Transform * transforms, std::size_t count)
  {
    std::lock_guard lock(mutex);
    for (std::size_t i = 0; i < count; ++i) {
      const auto & transform = transforms[i];
      if (!matches(transform)) {continue;}
      const auto & stamp = transform.header.stamp;
      const auto & t = transform.transform.translation;
      const auto & q = transform.transform.rotation;
      try {
        const auto result = writers.insert(transform.header.frame_id, transform.child_frame_id,
            static_cast<tf2_shm::Timestamp>(stamp.sec) * 1000000000 + stamp.nanosec,
            {{q.w, q.x, q.y, q.z}, {t.x, t.y, t.z}});
        if (!result) {
          report(transform, "no configured shared-memory ring available");
        } else if (*result == InsertStatus::busy) {
          report(transform, "shared-memory ring is claimed or resetting");
        } else if (*result != InsertStatus::accepted && *result != InsertStatus::duplicate) {
          report(transform, "shared-memory write rejected");
        }
      } catch (const std::exception & error) {
        report(transform, error.what());
      }
    }
  }

  const std::unordered_map<std::string, std::string> parents;
  const std::string caller;
  const Mode order;
  tf2_shm::detail::DirectWriterCache writers;
  std::mutex mutex;
  Clock::time_point report_after{};
};

Runtime * runtime()
{
  // Loading the library without any configured edge is a stock TF passthrough.
  static const auto state = []() -> std::unique_ptr<Runtime> {
      const auto edges = env("TF2_SHM_BROADCAST_EDGES");
      if (edges.empty()) {return {};}
      try {
        return std::make_unique<Runtime>(edges);
      } catch (const std::exception & error) {
        std::fprintf(stderr, "tf2_shm_broadcaster_preload: %s. Using stock TF2.\n", error.what());
        return {};
      }
    }();
  return state.get();
}

// These are the non-inline Itanium C++ ABI symbols from libtf2_ros. The
// implicit object parameter is passed explicitly without accessing its layout.
template<typename Message>
using Send = void (*)(Broadcaster *, const Message &);

template<typename Message>
Send<Message> symbol(const char * name)
{
  dlerror();
  const auto result = reinterpret_cast<Send<Message>>(dlsym(RTLD_NEXT, name));
  if (const auto * error = dlerror()) {throw std::runtime_error(error);}
  if (!result) {throw std::runtime_error("could not resolve original TF2 broadcaster symbol");}
  return result;
}

Send<Transform> stock_single()
{
  static const auto send = symbol<Transform>(
    "_ZN7tf2_ros20TransformBroadcaster13sendTransformERKN13geometry_msgs3msg17TransformStamped_ISaIvEEE");
  return send;
}

Send<Batch> stock_batch()
{
  static const auto send = symbol<Batch>(
    "_ZN7tf2_ros20TransformBroadcaster13sendTransformERKSt6vectorIN13geometry_msgs3msg17TransformStamped_ISaIvEEESaIS6_EE");
  return send;
}

thread_local Broadcaster * forwarding_single = nullptr;

void forward(Broadcaster * broadcaster, const Transform & transform)
{
  // Stock single-message dispatch may call our batch hook through the PLT.
  struct Restore
  {
    Broadcaster * previous;
    ~Restore() {forwarding_single = previous;}
  } restore{forwarding_single};
  forwarding_single = broadcaster;
  stock_single()(broadcaster, transform);
}

template<typename Publish>
void write_and_publish(Runtime & state, const Transform * transforms, std::size_t count,
  Publish publish)
{
  if (state.order == Mode::tf_then_shm) {
    try {
      publish();
    } catch (...) {
      state.write(transforms, count);
      throw;
    }
    state.write(transforms, count);
  } else {
    state.write(transforms, count);
    publish();
  }
}
}  // namespace

void Broadcaster::sendTransform(const Transform & transform)
{
  const auto * caller = __builtin_extract_return_addr(__builtin_return_address(0));
  auto * state = runtime();
  if (!state || !state->matches(transform) || !state->matches_caller(caller)) {
    forward(this, transform);
    return;
  }
  write_and_publish(*state, &transform, 1, [&] {
      if (state->order != Mode::shm_only) {forward(this, transform);}
    });
}

void Broadcaster::sendTransform(const Batch & transforms)
{
  const auto * caller = __builtin_extract_return_addr(__builtin_return_address(0));
  auto * state = forwarding_single == this ? nullptr : runtime();
  if (!state || !std::any_of(transforms.begin(), transforms.end(),
    [&](const Transform & transform) {return state->matches(transform);}) ||
    !state->matches_caller(caller))
  {
    stock_batch()(this, transforms);
    return;
  }
  write_and_publish(*state, transforms.data(), transforms.size(), [&] {
      if (state->order == Mode::shm_only) {
        Batch ordinary;
        std::copy_if(transforms.begin(), transforms.end(), std::back_inserter(ordinary),
          [&](const Transform & transform) {return !state->matches(transform);});
        if (!ordinary.empty()) {stock_batch()(this, ordinary);}
      } else {
        stock_batch()(this, transforms);
      }
    });
}
