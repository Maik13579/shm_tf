// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Feed TF messages and confirmed clock changes into the single writer.

#include "tf2_shm_ros/listener.hpp"

#include <charconv>
#include <cmath>
#include <limits>
#include <mutex>
#include <set>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/qos.hpp>

#include "tf2_shm_core/graph.hpp"
#include "tf2_shm_model/model.hpp"
#include "tf2_shm_core/detail/trace.hpp"

namespace tf2_shm_ros
{
namespace
{
using TfMessage = tf2_msgs::msg::TFMessage;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;

template<typename T>
T parameter(rclcpp::Node & node, const std::string & name, T value, std::string description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.description = std::move(description);
  return node.declare_parameter<T>(name, value, descriptor);
}

tf2_shm::Model load_model(rclcpp::Node & node)
{
  const auto files = parameter<std::vector<std::string>>(node, "model.files", {},
      "Ordered static transform files (.urdf, .yaml, .yml, .json)");
  const auto prefix = parameter<std::string>(node, "model.frame_prefix", "",
      "Prepend this string to both frame names of every model transform");
  const auto description = parameter<std::string>(node, "robot_description", "",
      "Optional expanded URDF XML, loaded after model.files");
  auto model = tf2_shm::Model::from_files(files, prefix);
  if (!description.empty()) {
    model.merge(tf2_shm::Model::from_string(description, "urdf", prefix));
  }
  return model;
}

tf2_shm::WriterOptions writer_options(rclcpp::Node & node)
{
  tf2_shm::WriterOptions options;
  options.shm_prefix = parameter<std::string>(node, "common.shm_prefix", "tf2_shm", "POSIX name prefix");
  options.domain_id = node.get_node_base_interface()->get_context()->get_domain_id();
  options.shm_namespace = parameter<std::string>(node, "common.shm_namespace", "default",
      "Shared memory namespace within this ROS domain");
  const auto max_frames = parameter<std::int64_t>(node, "registry.max_frames", 4096,
      "Maximum total frames, including roots");
  if (max_frames <= 0 || max_frames > tf2_shm::max_registry_frames) {
    throw std::invalid_argument("registry.max_frames must be between 1 and 1048576");
  }
  options.max_frames = static_cast<std::uint32_t>(max_frames);
  const auto capacity = parameter<std::int64_t>(node, "buffer.default_capacity", 1024,
      "Dynamic history sample count, a positive power of two");
  if (capacity <= 0 || capacity > std::numeric_limits<std::uint32_t>::max() ||
    !tf2_shm::valid_capacity(static_cast<std::uint32_t>(capacity)))
  {
    throw std::invalid_argument("buffer.default_capacity must be a positive uint32 power of two");
  }
  options.default_capacity = static_cast<std::uint32_t>(capacity);
  const auto max_shm_bytes = parameter<std::int64_t>(node, "buffer.max_shm_bytes", 0,
      "Maximum page-rounded shared memory for this listener (0 is unlimited)");
  if (max_shm_bytes < 0) {throw std::invalid_argument("buffer.max_shm_bytes must be nonnegative");}
  options.max_shm_bytes = static_cast<std::uint64_t>(max_shm_bytes);
  options.preallocate_configured = parameter<bool>(node, "buffer.preallocate_configured", false,
      "Reserve rings at startup for configured child frames");

  const std::string prefix = "buffer.capacities.";
  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  // ROS flattens nested YAML leaves into dotted names. Declare only configured entries.
  for (auto it = overrides.lower_bound(prefix);
    it != overrides.end() && it->first.compare(0, prefix.size(), prefix) == 0; ++it)
  {
    const auto value = parameter<std::int64_t>(node, it->first, 0,
        "Dynamic ring capacity for this child frame");
    if (value <= 0 || value > std::numeric_limits<std::uint32_t>::max() ||
      !tf2_shm::valid_capacity(static_cast<std::uint32_t>(value)))
    {
      throw std::invalid_argument(it->first + " must be a positive uint32 power of two");
    }
    options.capacities.emplace(it->first.substr(prefix.size()), static_cast<std::uint32_t>(value));
  }
  if (overrides.count("buffer.direct_writers")) {
    throw std::invalid_argument("buffer.direct_writers must map child frame names to parents");
  }
  const std::string direct_prefix = "buffer.direct_writers.";
  for (auto it = overrides.lower_bound(direct_prefix);
    it != overrides.end() && it->first.compare(0, direct_prefix.size(), direct_prefix) == 0; ++it)
  {
    auto parent = parameter<std::string>(node, it->first, "",
        "Fixed parent for the child written directly into shared memory");
    options.direct_writers.emplace(it->first.substr(direct_prefix.size()), std::move(parent));
  }
  const std::string queue_prefix = "buffer.transform_writers.";
  std::set<std::string> queues;
  if (overrides.count("buffer.transform_writers")) {
    throw std::invalid_argument("buffer.transform_writers must map queue names to options");
  }
  for (auto it = overrides.lower_bound(queue_prefix);
    it != overrides.end() && it->first.compare(0, queue_prefix.size(), queue_prefix) == 0; ++it)
  {
    const auto suffix = it->first.substr(queue_prefix.size());
    const auto dot = suffix.find('.');
    if (dot == std::string::npos || !dot) {
      throw std::invalid_argument("expected buffer.transform_writers.<name>.<option>");
    }
    const auto field = suffix.substr(dot + 1);
    if (field != "child_prefixes" && field != "queue_capacity" &&
      field != "ring_capacity" && field != "max_children")
    {
      throw std::invalid_argument("unknown transform writer option " + it->first);
    }
    queues.insert(suffix.substr(0, dot));
  }
  for (const auto & name : queues) {
    auto & config = options.transform_writers[name];
    const auto root = queue_prefix + name + ".";
    const auto number = [&](const char * field, std::uint32_t fallback, const char * description) {
        const auto value = parameter<std::int64_t>(node, root + field, fallback, description);
        if (value < 0 || value > std::numeric_limits<std::uint32_t>::max()) {
          throw std::invalid_argument(root + field + " must be a nonnegative uint32");
        }
        return static_cast<std::uint32_t>(value);
      };
    config.child_prefixes = parameter<std::vector<std::string>>(node, root + "child_prefixes", {},
        "Exclusive child frame prefixes, independent of parent frame");
    config.queue_capacity = number("queue_capacity", config.queue_capacity, "Pending samples");
    config.ring_capacity = number("ring_capacity", 0, "Samples per dynamic child, 0 inherits default");
    config.max_children = number("max_children", 0, "Child ring limit, 0 uses graph limits");
  }
  // Accept existing parameter files using the former string-array format.
  if (overrides.count("buffer.capacities")) {
    const auto legacy = parameter<std::vector<std::string>>(node, "buffer.capacities", {},
        "Legacy per-frame dynamic capacity overrides in frame_name=capacity format");
    for (const auto & setting : legacy) {
      const auto split = setting.rfind('=');
      std::uint32_t value{};
      if (split == std::string::npos || split == 0) {
        throw std::invalid_argument("invalid frame capacity override: " + setting);
      }
      const auto end = setting.data() + setting.size();
      const auto parsed = std::from_chars(setting.data() + split + 1, end, value);
      if (parsed.ec != std::errc{} || parsed.ptr != end || !tf2_shm::valid_capacity(value) ||
        !options.capacities.emplace(setting.substr(0, split), value).second)
      {
        throw std::invalid_argument("invalid or duplicate frame capacity override: " + setting);
      }
    }
  }
  return options;
}

template<class T>
void metric(Diagnostic & output, const std::string & name, T value)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = name;
  item.value = std::to_string(value);
  output.values.push_back(std::move(item));
}

void field(Diagnostic & output, const std::string & name, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = name;
  item.value = value;
  output.values.push_back(std::move(item));
}
}  // namespace

struct Listener::State
{
  State(rclcpp::Node & node)
  : writer(writer_options(node)), logger(node.get_logger()), clock(node.get_clock()),
    future_tolerance(parameter<double>(node, "buffer.sim_time_future_tolerance", 1.0,
      "Seconds dynamic TF may lead the active ROS simulation clock (-1 disables the check)")),
    throttle_ms(parameter<std::int64_t>(node, "diagnostics.warning_throttle_ms", 5000,
      "Minimum interval between warnings for the same frame and reason"))
  {
    if (!std::isfinite(future_tolerance) || (future_tolerance < 0 && future_tolerance != -1.0)) {
      throw std::invalid_argument("buffer.sim_time_future_tolerance must be nonnegative or -1");
    }
    if (throttle_ms < 0) {throw std::invalid_argument("warning throttle must be nonnegative");}
  }

  // ROS clock changes can arrive on the TimeSource thread, outside TF callbacks.
  // Serialize all access to the writer, including diagnostics.
  std::mutex mutex;
  tf2_shm::GraphWriter writer;
  rclcpp::Logger logger;
  rclcpp::Clock::SharedPtr clock;
  double future_tolerance;
  std::atomic<std::uint64_t> clock_epoch{0};
  std::uint64_t future_rejected{0};
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostic_publisher;
  rclcpp::Subscription<TfMessage>::SharedPtr dynamic_sub, static_sub;
  rclcpp::TimerBase::SharedPtr timer, heartbeat;
  std::int64_t throttle_ms;
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> old_warnings;
  rclcpp::Clock warning_clock{RCL_STEADY_TIME};

  void receive(const TfMessage & message, bool is_static)
  {
    std::unique_lock lock(mutex, std::defer_lock);
    long double future_limit;
    for (;;) {
      // Query the clock outside the writer mutex. TimeSource can reset the writer
      // from its clock callback. Retry if it reset between sampling and locking.
      const auto epoch = clock_epoch.load(std::memory_order_acquire);
      future_limit = std::numeric_limits<long double>::infinity();
      if (!is_static && future_tolerance >= 0 && clock->ros_time_is_active()) {
        future_limit = clock->now().nanoseconds() + static_cast<long double>(future_tolerance) * 1.0e9L;
      }
      lock.lock();
      if (clock_epoch.load(std::memory_order_relaxed) == epoch) {break;}
      lock.unlock();
    }
    try {
      store_message(message, is_static, future_limit);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(logger, warning_clock, throttle_ms,
        "Could not process shared-memory TF message: %s", error.what());
    }
    TF2_SHM_TRACE(tf_message_end, message.transforms.size());
  }

  void store_message(const TfMessage & message, bool is_static, long double future_limit)
  {
    const bool single = message.transforms.size() == 1;
    std::vector<tf2_shm::TransformUpdate> updates;
    if (!single) {updates.reserve(message.transforms.size());}
    for (const auto & transform : message.transforms) {
      const auto & parent = transform.header.frame_id;
      const auto & child = transform.child_frame_id;
      if (writer.is_delegated(child)) {
        if (is_static) {
          RCLCPP_WARN_THROTTLE(logger, warning_clock, throttle_ms,
            "Ignoring static TF for '%s', which is reserved for another writer", child.c_str());
        }
        continue;
      }
      const auto & timestamp = transform.header.stamp;
      const auto stamp = static_cast<std::int64_t>(timestamp.sec) * 1000000000 +
        timestamp.nanosec;
      TF2_SHM_TRACE(tf_received, stamp, parent.c_str(), child.c_str(), is_static);
      if (stamp > future_limit) {
        ++future_rejected;
        RCLCPP_WARN_THROTTLE(logger, warning_clock, throttle_ms,
          "Rejected future-dated simulation TF for '%s': %lld ns exceeds the clock tolerance",
          child.c_str(), static_cast<long long>(stamp));
        continue;
      }
      const auto & t = transform.transform.translation;
      const auto & q = transform.transform.rotation;
      const tf2_shm::Pose pose{Eigen::Quaterniond(q.w, q.x, q.y, q.z), {t.x, t.y, t.z}};
      if (single) {
        try {
          report_insertion(parent, child, stamp, writer.insert(parent, child, stamp, pose, is_static));
        } catch (const std::exception & error) {
          report_error(child, error);
        }
        return;
      }
      updates.push_back({parent, child, stamp, pose, is_static});
    }
    if (updates.empty()) {return;}
    const auto results = writer.insert_batch(updates);
    for (std::size_t i = 0; i < results.size(); ++i) {
      const auto & update = updates[i];
      const auto & result = results[i];
      if (result.error) {
        try {
          std::rethrow_exception(result.error);
        } catch (const std::exception & error) {
          report_error(update.child, error);
        }
      } else {
        report_insertion(update.parent, update.child, update.timestamp, result.result);
      }
    }
  }

  void report_insertion(const std::string & parent, const std::string & child,
    tf2_shm::Timestamp stamp, const tf2_shm::Insertion & result)
  {
    if (result.status == tf2_shm::InsertStatus::older) {
      const auto now = std::chrono::steady_clock::now();
      auto & last = old_warnings[child];
      if (last == std::chrono::steady_clock::time_point{} ||
        std::chrono::duration_cast<std::chrono::milliseconds>(now - last).count() >= throttle_ms)
      {
        RCLCPP_WARN(logger, "Rejected out-of-order TF for '%s': %lld ns < %lld ns",
          child.c_str(), static_cast<long long>(stamp), static_cast<long long>(result.previous));
        last = now;
      }
    } else if (result.status == tf2_shm::InsertStatus::registry_full) {
      RCLCPP_ERROR_THROTTLE(logger, warning_clock, throttle_ms,
        "TF shared memory registry is full; rejected '%s' -> '%s'", parent.c_str(), child.c_str());
    } else if (result.status == tf2_shm::InsertStatus::shm_budget_exceeded) {
      RCLCPP_ERROR_THROTTLE(logger, warning_clock, throttle_ms,
        "TF shared memory budget exceeded creating a ring for '%s'", child.c_str());
    } else if (result.status == tf2_shm::InsertStatus::invalid ||
      result.status == tf2_shm::InsertStatus::exhausted)
    {
      RCLCPP_WARN_THROTTLE(logger, warning_clock, throttle_ms,
        "Rejected invalid or incompatible TF from '%s' to '%s'", parent.c_str(), child.c_str());
    }
  }

  void report_error(const std::string & child, const std::exception & error)
  {
    RCLCPP_ERROR_THROTTLE(logger, warning_clock, throttle_ms,
      "Could not store shared-memory TF for '%s': %s", child.c_str(), error.what());
  }

  Diagnostics diagnostics()
  {
    std::lock_guard lock(mutex);
    Diagnostics report;
    const auto graph_snapshot = writer.graph();
    const auto & stats = writer.stats();
    auto & summary = report.status.emplace_back();
    summary.name = "tf2_shm listener";
    summary.hardware_id = graph_snapshot.instance_id;
    summary.level = (stats.registry_full || stats.shm_budget_rejected) ? Diagnostic::ERROR :
      (stats.rejected || future_rejected ? Diagnostic::WARN : Diagnostic::OK);
    summary.message = stats.rejected || future_rejected ? "Transform rejections recorded" : "Collecting transforms";
    metric(summary, "known_frames", graph_snapshot.frames.size());
    metric(summary, "dynamic_frames", stats.dynamic_frames);
    metric(summary, "static_frames", stats.static_frames);
    metric(summary, "reserved_rings", stats.reserved_rings);
    metric(summary, "allocated_bytes", stats.allocated);
    metric(summary, "reserved_shm_bytes", stats.reserved_bytes);
    metric(summary, "received", stats.received + future_rejected);
    metric(summary, "accepted", stats.accepted);
    metric(summary, "rejected", stats.rejected + future_rejected);
    metric(summary, "future_dated_sim_time", future_rejected);
    metric(summary, "out_of_order", stats.out_of_order);
    metric(summary, "duplicates", stats.duplicates);
    metric(summary, "invalid", stats.invalid);
    metric(summary, "registry_full", stats.registry_full);
    metric(summary, "shm_budget_rejected", stats.shm_budget_rejected);
    metric(summary, "overwrites", stats.overwrites);
    metric(summary, "clock_resets", stats.resets);
    std::uint64_t woken = 0, calls = 0;
    for (const auto & frame : graph_snapshot.frames) {
      const auto view = writer.frame_stats(frame.id);
      woken += view.woken;
      calls += view.wake_calls;
    }
    metric(summary, "ring_futex_wake_calls", calls);
    metric(summary, "ring_futex_waiters_woken", woken);
    for (const auto & queue : writer.queue_stats()) {
      auto & item = report.status.emplace_back();
      item.name = "tf2_shm input " + queue.name;
      item.hardware_id = graph_snapshot.instance_id;
      item.level = queue.refused || queue.rejected || queue.discarded ? Diagnostic::WARN : Diagnostic::OK;
      item.message = item.level == Diagnostic::OK ? "Collecting samples" : "Input losses recorded";
      metric(item, "depth", queue.depth);
      metric(item, "high_water", queue.high_water);
      metric(item, "submitted", queue.submitted);
      metric(item, "refused", queue.refused);
      metric(item, "accepted", queue.accepted);
      metric(item, "rejected", queue.rejected);
      metric(item, "stale_epoch", queue.stale_epoch);
      metric(item, "discarded", queue.discarded);
      metric(item, "children", queue.children);
    }
    for (const auto & frame : graph_snapshot.frames) {
      const auto view = writer.frame_stats(frame.id);
      auto & item = report.status.emplace_back();
      item.name = "tf2_shm frame " + frame.name;
      item.hardware_id = graph_snapshot.instance_id;
      item.level = view.out_of_order ? Diagnostic::WARN : Diagnostic::OK;
      item.message = frame.has_buffer ? (frame.is_static ? "Static frame" : "Dynamic frame") :
        "Root frame";
      field(item, "parent", frame.parent ? graph_snapshot.frames.at(frame.parent - 1).name : "");
      metric(item, "capacity", frame.capacity);
      metric(item, "retained_samples", view.retained);
      metric(item, "latest_ns", view.newest);
      metric(item, "oldest_ns", view.oldest);
      const auto duration = (static_cast<long double>(view.newest) - view.oldest) * 1.0e-9L;
      metric(item, "history_seconds", duration);
      metric(item, "estimated_hz", duration > 0 ? (view.retained - 1) / duration : 0.0L);
      metric(item, "out_of_order", view.out_of_order);
    }
    return report;
  }
};

Listener::Listener(const rclcpp::NodeOptions & options) : Node("tf2_shm_listener", options)
{
  const auto dynamic_topic = parameter<std::string>(*this, "common.tf_topic", "/tf", "Dynamic TF topic");
  const auto static_topic = parameter<std::string>(*this, "common.tf_static_topic", "/tf_static", "Static TF topic");
  const auto diagnostics_enabled = parameter<bool>(*this, "diagnostics.enabled", true,
      "Publish standard ROS diagnostics");
  const auto rate = parameter<double>(*this, "diagnostics.publish_rate", 1.0,
      "Diagnostics frequency in Hz");
  if (!std::isfinite(rate) || rate < 0.001 || rate > 1000.0) {
    throw std::invalid_argument("diagnostics.publish_rate must be between 0.001 and 1000 Hz");
  }

  // Parse all files before claiming the namespace. Apply one batch before
  // subscriptions start, leaving normal /tf_static duplicate handling intact.
  const auto model = load_model(*this);
  state_ = std::make_shared<State>(*this);
  model.apply(state_->writer);
  std::weak_ptr<State> weak_state = state_;
  state_->dynamic_sub = create_subscription<TfMessage>(dynamic_topic, tf2_ros::DynamicListenerQoS(),
    [weak_state](TfMessage::ConstSharedPtr message) {
      if (auto state = weak_state.lock()) {state->receive(*message, false);}
    });
  state_->static_sub = create_subscription<TfMessage>(static_topic, tf2_ros::StaticListenerQoS(),
    [weak_state](TfMessage::ConstSharedPtr message) {
      if (auto state = weak_state.lock()) {state->receive(*message, true);}
    });
  state_->heartbeat = create_wall_timer(std::chrono::milliseconds(500), [weak_state] {
      if (auto state = weak_state.lock()) {
        std::lock_guard lock(state->mutex);
        state->writer.heartbeat();
      }
    });
  if (diagnostics_enabled) {
    state_->diagnostic_publisher = create_publisher<Diagnostics>("/diagnostics", rclcpp::QoS(10));
    auto clock = get_clock();
    state_->timer = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
      [weak_state, clock]() {
        if (auto state = weak_state.lock()) {
          auto message = state->diagnostics();
          message.header.stamp = clock->now();
          state->diagnostic_publisher->publish(message);
        }
      });
  }
  rcl_jump_threshold_t threshold{};
  threshold.on_clock_change = true;
  threshold.min_backward.nanoseconds = -1;
  clock_jump_ = get_clock()->create_jump_callback(nullptr,
    [weak_state](const rcl_time_jump_t &) {
      if (auto state = weak_state.lock()) {
        std::lock_guard lock(state->mutex);
        try {
          state->writer.reset();
        } catch (const std::exception & error) {
          RCLCPP_ERROR(state->logger, "TF shared-memory clock reset failed: %s", error.what());
        }
        state->clock_epoch.fetch_add(1, std::memory_order_release);
      }
    }, threshold);
}

Listener::~Listener()
{
  clock_jump_.reset();
  std::lock_guard lock(state_->mutex);
  state_->writer.stop();
}
}  // namespace tf2_shm_ros

RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_ros::Listener)
