// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "tf2_shm_bridge/writer.hpp"

#include "tf2_shm_core/detail/direct_writer_cache.hpp"

#include <exception>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace tf2_shm_bridge
{
namespace
{
using tf2_shm::InsertStatus;
using tf2_shm::Timestamp;
namespace msg = geometry_msgs::msg;

// Copy just the seven pose values. The direct writer checks finiteness and
// normalizes near-unit quaternions using the same rules as the listener.
tf2_shm::Pose pose(const msg::Pose & input)
{
  const auto & p = input.position;
  const auto & q = input.orientation;
  return {{q.w, q.x, q.y, q.z}, {p.x, p.y, p.z}};
}

tf2_shm::Pose pose(const msg::Transform & input)
{
  const auto & p = input.translation;
  const auto & q = input.rotation;
  return {{q.w, q.x, q.y, q.z}, {p.x, p.y, p.z}};
}

tf2_shm::Pose pose(const msg::PoseWithCovariance & input) {return pose(input.pose);}
tf2_shm::Pose pose(const msg::PoseStamped & input) {return pose(input.pose);}
tf2_shm::Pose pose(const msg::PoseWithCovarianceStamped & input) {return pose(input.pose);}
tf2_shm::Pose pose(const nav_msgs::msg::Odometry & input) {return pose(input.pose);}
tf2_shm::Pose pose(const msg::TransformStamped & input) {return pose(input.transform);}

bool valid_frame(const std::string & frame)
{
  return !frame.empty() && frame.size() < tf2_shm::frame_name_bytes &&
         frame.front() != '/' && frame.find('\0') == std::string::npos;
}
}  // namespace

WriteResult::operator bool() const noexcept
{
  return status == InsertStatus::accepted || status == InsertStatus::duplicate;
}

const char * WriteResult::description() const noexcept
{
  if (!error.empty()) {return error.c_str();}
  if (!status) {return "no listener or direct writer reservation";}
  switch (*status) {
    case InsertStatus::accepted: return "accepted";
    case InsertStatus::duplicate: return "identical sample";
    case InsertStatus::invalid: return "invalid frame, timestamp or pose";
    case InsertStatus::older: return "older timestamp";
    case InsertStatus::conflict: return "parent mismatch or conflicting sample";
    case InsertStatus::busy: return "ring already claimed or resetting";
    case InsertStatus::exhausted: return "ring sequence exhausted";
    default: return "shared-memory writer unavailable";
  }
}

struct Writer::Impl
{
  explicit Impl(WriterOptions config)
  : options(std::move(config)), cache(options)
  {
    if ((!options.frame_id.empty() && !valid_frame(options.frame_id)) ||
      (!options.child_frame_id.empty() && !valid_frame(options.child_frame_id)) ||
      (!options.frame_id.empty() && options.frame_id == options.child_frame_id))
    {
      throw std::invalid_argument("Invalid or identical frame_id and child_frame_id");
    }
    for (const auto & child : options.child_frame_ids) {
      if (!valid_frame(child) || child == options.frame_id) {
        throw std::invalid_argument("Invalid child_frame_ids entry");
      }
    }
  }

  WriteResult insert(const std::string & parent, const std::string & child,
    Timestamp stamp, const tf2_shm::Pose & value)
  {
    // Reject malformed names before indexing the claim cache by child frame.
    if (!valid_frame(parent) || !valid_frame(child) || parent == child) {
      return {InsertStatus::invalid, {}};
    }
    try {
      return {cache.insert(parent, child, stamp, value), {}};
    } catch (const std::exception & ex) {
      return {std::nullopt, ex.what()};
    }
  }

  template<class Message>
  WriteResult put(const Message & input, const std::string & child, Timestamp stamp)
  {
    return insert(options.frame_id, child, stamp, pose(input));
  }

  template<class Message>
  WriteResult put(const Message & input, const std::string & child)
  {
    const auto & header = input.header;
    if (header.stamp.nanosec >= 1000000000U) {return {InsertStatus::invalid, {}};}
    const Timestamp stamp = static_cast<Timestamp>(header.stamp.sec) * 1000000000 +
      header.stamp.nanosec;
    const auto & parent = options.frame_id.empty() ? header.frame_id : options.frame_id;
    if constexpr (std::is_same_v<Message, nav_msgs::msg::Odometry> ||
      std::is_same_v<Message, msg::TransformStamped>)
    {
      return insert(parent, child.empty() ? input.child_frame_id : child, stamp, pose(input));
    } else {
      return insert(parent, child, stamp, pose(input));
    }
  }

  template<class Message, class... Time>
  WriteResult single(const Message & input, Time... stamp)
  {
    std::lock_guard lock(mutex);
    return put(input, options.child_frame_id, stamp...);
  }

  template<class Message, class... Time>
  std::vector<WriteResult> batch(const std::vector<Message> & messages, Time... stamp)
  {
    const auto & children = options.child_frame_ids;
    if (!children.empty() && children.size() != messages.size()) {
      throw std::invalid_argument("child_frame_ids must match the batch length");
    }
    std::vector<WriteResult> results;
    results.reserve(messages.size());
    // Serialize a whole call so concurrent callers cannot interleave samples.
    // Readers can still see each successful insert as soon as it completes.
    std::lock_guard lock(mutex);
    for (std::size_t i = 0; i < messages.size(); ++i) {
      const auto & child = children.empty() ? options.child_frame_id : children[i];
      results.push_back(put(messages[i], child, stamp...));
    }
    return results;
  }

  const WriterOptions options;
  tf2_shm::detail::DirectWriterCache cache;
  std::mutex mutex;
};

Writer::Writer(WriterOptions options) : impl_(std::make_unique<Impl>(std::move(options))) {}
Writer::~Writer() = default;

WriteResult Writer::write(const nav_msgs::msg::Odometry & input)
{
  return impl_->single(input);
}

WriteResult Writer::write(const geometry_msgs::msg::PoseStamped & input)
{
  return impl_->single(input);
}

WriteResult Writer::write(const geometry_msgs::msg::PoseWithCovarianceStamped & input)
{
  return impl_->single(input);
}

WriteResult Writer::write(const geometry_msgs::msg::TransformStamped & input)
{
  return impl_->single(input);
}

WriteResult Writer::write(const geometry_msgs::msg::Pose & input, Timestamp stamp)
{
  return impl_->single(input, stamp);
}

WriteResult Writer::write(const geometry_msgs::msg::PoseWithCovariance & input, Timestamp stamp)
{
  return impl_->single(input, stamp);
}

WriteResult Writer::write(const geometry_msgs::msg::Transform & input, Timestamp stamp)
{
  return impl_->single(input, stamp);
}

std::vector<WriteResult> Writer::writeBatch(
  const std::vector<nav_msgs::msg::Odometry> & messages)
{
  return impl_->batch(messages);
}

std::vector<WriteResult> Writer::writeBatch(
  const std::vector<geometry_msgs::msg::PoseStamped> & messages)
{
  return impl_->batch(messages);
}

std::vector<WriteResult> Writer::writeBatch(
  const std::vector<geometry_msgs::msg::PoseWithCovarianceStamped> & messages)
{
  return impl_->batch(messages);
}

std::vector<WriteResult> Writer::writeBatch(
  const std::vector<geometry_msgs::msg::TransformStamped> & messages)
{
  return impl_->batch(messages);
}

std::vector<WriteResult> Writer::writeBatch(
  const std::vector<geometry_msgs::msg::Pose> & messages, Timestamp stamp)
{
  return impl_->batch(messages, stamp);
}

std::vector<WriteResult> Writer::writeBatch(
  const std::vector<geometry_msgs::msg::PoseWithCovariance> & messages, Timestamp stamp)
{
  return impl_->batch(messages, stamp);
}

std::vector<WriteResult> Writer::writeBatch(
  const std::vector<geometry_msgs::msg::Transform> & messages, Timestamp stamp)
{
  return impl_->batch(messages, stamp);
}
}  // namespace tf2_shm_bridge
