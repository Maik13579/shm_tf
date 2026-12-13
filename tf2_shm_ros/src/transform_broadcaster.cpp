// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "tf2_shm_ros/transform_broadcaster.hpp"

#include "rclcpp/clock.hpp"
#include "rclcpp/context.hpp"
#include "rclcpp/logging.hpp"
#include "tf2_shm_core/detail/direct_writer_cache.hpp"

#include <mutex>
#include <stdexcept>

namespace tf2_shm_ros
{
namespace
{
tf2_shm::NamespaceOptions writer_space(BroadcasterOptions options,
  const TransformBroadcaster::NodeTopicsInterface::SharedPtr & topics)
{
  if (!options.domain_id) {
    options.domain_id = topics->get_node_base_interface()->get_context()->get_domain_id();
  }
  return options;
}

const char * write_error(tf2_shm::InsertStatus status)
{
  using tf2_shm::InsertStatus;
  switch (status) {
    case InsertStatus::older: return "older timestamp";
    case InsertStatus::conflict: return "parent mismatch or conflicting sample";
    case InsertStatus::invalid: return "invalid transform";
    case InsertStatus::exhausted: return "ring sequence exhausted";
    case InsertStatus::busy: return "ring is claimed or resetting";
    default: return "shared-memory writer unavailable";
  }
}
}  // namespace

struct TransformBroadcaster::Impl
{
  Impl(const NodeTopicsInterface::SharedPtr & topics, const BroadcasterOptions & options)
  : mode(options.mode), writers(writer_space(options, topics)) {}

  void write(const Transform * transforms, std::size_t count, BroadcastResult * output)
  {
    std::string first_error;
    const auto report = [&](std::size_t i, const char * reason) {
        const auto & tf = transforms[i];
        if (output) {
          output[i].error = reason;
        } else if (mode == BroadcastMode::shm_only) {
          if (first_error.empty()) {
            first_error = "Could not write " + tf.header.frame_id + " to " +
              tf.child_frame_id + " in shared memory (" + reason + ")";
          }
        } else {
          RCLCPP_WARN_THROTTLE(logger, warning_clock, 1000,
            "Could not write %s to %s in shared memory (%s)",
            tf.header.frame_id.c_str(), tf.child_frame_id.c_str(), reason);
        }
      };

    for (std::size_t i = 0; i < count; ++i) {
      const auto & tf = transforms[i];
      const auto & pos = tf.transform.translation;
      const auto & rot = tf.transform.rotation;
      const auto & stamp = tf.header.stamp;
      std::optional<tf2_shm::InsertStatus> result;
      try {
        result = writers.insert(tf.header.frame_id, tf.child_frame_id,
            static_cast<tf2_shm::Timestamp>(stamp.sec) * 1000000000 + stamp.nanosec,
            {{rot.w, rot.x, rot.y, rot.z}, {pos.x, pos.y, pos.z}});
      } catch (const std::exception & error) {
        report(i, error.what());
        continue;
      }
      if (output) {output[i].status = result;}
      if (!result) {
        if (mode == BroadcastMode::shm_only) {report(i, "no configured ring available");}
      } else if (*result != tf2_shm::InsertStatus::accepted &&
        *result != tf2_shm::InsertStatus::duplicate)
      {
        report(i, write_error(*result));
      }
    }
    if (!first_error.empty()) {throw std::runtime_error(first_error);}
  }

  BroadcastMode mode;
  tf2_shm::detail::DirectWriterCache writers;
  std::mutex mutex;
  rclcpp::Logger logger{rclcpp::get_logger("tf2_shm_broadcaster")};
  rclcpp::Clock warning_clock{RCL_STEADY_TIME};
};

TransformBroadcaster::TransformBroadcaster(ImplTag,
  const NodeTopicsInterface::SharedPtr & node_topics, const BroadcasterOptions & options)
: impl_(std::make_unique<Impl>(node_topics, options)) {}

TransformBroadcaster::~TransformBroadcaster() = default;

void TransformBroadcaster::sendTransform(const Transform & transform)
{
  send(&transform, 1);
}

void TransformBroadcaster::sendTransform(const std::vector<Transform> & transforms)
{
  send(transforms.data(), transforms.size());
}

std::vector<BroadcastResult> TransformBroadcaster::sendTransformBatch(
  const std::vector<Transform> & transforms)
{
  std::vector<BroadcastResult> results(transforms.size());
  if (!transforms.empty()) {send(transforms.data(), transforms.size(), results.data());}
  return results;
}

void TransformBroadcaster::send(const Transform * transforms, std::size_t count,
  BroadcastResult * output)
{
  std::lock_guard lock(impl_->mutex);
  if (impl_->mode == BroadcastMode::tf_then_shm) {
    try {
      publish_(transforms, count);
    } catch (...) {
      // The local path can still deliver a sample when ROS publication fails.
      impl_->write(transforms, count, output);
      throw;
    }
    impl_->write(transforms, count, output);
    return;
  }
  impl_->write(transforms, count, output);
  if (publish_) {publish_(transforms, count);}
}
}  // namespace tf2_shm_ros
