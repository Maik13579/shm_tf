// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Expose the native buffer and array operations through pybind11.

#include <type_traits>

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "shm_tf_core/buffer.hpp"
#include "shm_tf_core/ring.hpp"
#include "async_results.hpp"
#include "writer_bindings.hpp"

namespace py = pybind11;
using namespace shm_tf;
using namespace pybind11::literals;

namespace
{
template<typename T>
using Input = py::array_t<T, py::array::c_style | py::array::forcecast>;

py::array_t<double> matrix(const Pose & pose)
{
  py::array_t<double> output({4, 4});
  Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::RowMajor>> mapped(output.mutable_data());
  mapped = pose.matrix();
  return output;
}

py::tuple pose(const Pose & transform)
{
  py::array_t<double> translation(3), quaternion(4);
  Eigen::Map<Eigen::Vector3d>(translation.mutable_data()) = transform.translation;
  Eigen::Map<Eigen::Vector4d>(quaternion.mutable_data()) = transform.rotation.coeffs();
  return py::make_tuple(std::move(translation), std::move(quaternion));
}

void check_signals()
{
  py::gil_scoped_acquire acquire;
  if (PyErr_CheckSignals() < 0) {throw py::error_already_set();}
}

template<class Frame>
void expose_lookup(py::class_<Buffer, std::shared_ptr<Buffer>> & api)
{
  api.def("lookup", [](const Buffer & buffer, const Frame & target, const Frame & source,
    Timestamp time, Timestamp timeout) {
      py::gil_scoped_release release;
      if constexpr (std::is_same_v<Frame, std::string>) {
        return buffer.lookupTransform(target, source, time, Buffer::Timeout(timeout), nullptr,
          check_signals);
      } else {
        return buffer.lookupTransform(target, source, time, Buffer::Timeout(timeout), check_signals);
      }
    });
  api.def("lookup_full", [](const Buffer & buffer, const Frame & target, Timestamp target_time,
    const Frame & source, Timestamp source_time, const Frame & fixed, Timestamp timeout) {
      py::gil_scoped_release release;
      if constexpr (std::is_same_v<Frame, std::string>) {
        return buffer.lookupTransform(target, target_time, source, source_time, fixed,
          Buffer::Timeout(timeout), nullptr, check_signals);
      } else {
        return buffer.lookupTransform(target, target_time, source, source_time, fixed,
          Buffer::Timeout(timeout), check_signals);
      }
    });
  api.def("transform_status", [](const Buffer & buffer, const Frame & target, const Frame & source,
    Timestamp time, Timestamp timeout) {
      py::gil_scoped_release release;
      if constexpr (std::is_same_v<Frame, std::string>) {
        return buffer.transformStatus(target, source, time, Buffer::Timeout(timeout), nullptr,
          check_signals);
      } else {
        return buffer.transformStatus(target, source, time, Buffer::Timeout(timeout), check_signals);
      }
    });
  api.def("transform_status_full", [](const Buffer & buffer, const Frame & target, Timestamp target_time,
    const Frame & source, Timestamp source_time, const Frame & fixed, Timestamp timeout) {
      py::gil_scoped_release release;
      if constexpr (std::is_same_v<Frame, std::string>) {
        return buffer.transformStatus(target, target_time, source, source_time, fixed,
          Buffer::Timeout(timeout), nullptr, check_signals);
      } else {
        return buffer.transformStatus(target, target_time, source, source_time, fixed,
          Buffer::Timeout(timeout), check_signals);
      }
    });
}

py::tuple batch(const Buffer & buffer, FrameHandle target, FrameHandle source,
  const Input<Timestamp> & times, const py::object & points, FrameHandle fixed,
  Timestamp target_time, bool advanced)
{
  if (times.ndim() != 1) {throw py::value_error("timestamps_ns must be one-dimensional");}
  const auto count = times.shape(0);
  Input<double> point_array;
  const bool transform_points = !points.is_none();
  if (transform_points) {
    point_array = Input<double>::ensure(points);
    if (!point_array || point_array.ndim() != 2 || point_array.shape(0) != count ||
      point_array.shape(1) != 3)
    {
      throw py::value_error("points must have shape (len(timestamps_ns), 3)");
    }
  }
  std::vector<py::ssize_t> shape{count, transform_points ? 3 : 4};
  if (!transform_points) {shape.push_back(4);}
  py::array_t<double> output(shape);
  auto * output_data = output.mutable_data();
  const auto * timestamps = times.data();
  const double * point_data = transform_points ? point_array.data() : nullptr;
  BatchResult result;
  {
    py::gil_scoped_release release;
    result = advanced ? buffer.batch(target, target_time, source, fixed, timestamps, count,
        output_data, point_data) : buffer.batch(target, source, timestamps, count, output_data,
        point_data);
  }
  return py::make_tuple(result.status, result.completed, std::move(output));
}

py::tuple buffer_info(const Buffer & buffer)
{
  Buffer::BufferInfo info;
  std::optional<std::uint32_t> incompatible_abi;
  Status status;
  {
    py::gil_scoped_release release;
    status = buffer.bufferInfo(info, &incompatible_abi);
  }
  py::object mismatch = py::none();
  if (incompatible_abi) {mismatch = py::make_tuple(*incompatible_abi, registry_abi_version);}
  return py::make_tuple(status, mismatch, info.instance, info.revision, info.max_frames, info.known_frames,
    info.static_frames, info.dynamic_frames, info.registry_bytes, info.published_ring_bytes,
    info.reserved_shm_bytes);
}

py::tuple frame_topology(const Buffer & buffer, bool include_types)
{
  std::vector<FrameInfo> frames;
  Status status;
  {
    py::gil_scoped_release release;
    status = buffer.frameTopology(frames);
  }
  py::dict parents;
  for (const auto & frame : frames) {
    const py::object parent = frame.parent ?
      py::cast(frames.at(frame.parent - 1).name) : py::none();
    if (include_types) {
      const py::object is_static = frame.has_buffer ? py::cast(frame.is_static) : py::none();
      parents[py::str(frame.name)] = py::make_tuple(parent, is_static);
    } else {
      parents[py::str(frame.name)] = parent;
    }
  }
  return py::make_tuple(status, std::move(parents));
}

py::tuple frame_info(const Buffer & buffer, const std::string & name)
{
  Buffer::FrameHistory entry;
  std::string parent;
  Status status;
  {
    py::gil_scoped_release release;
    status = buffer.frameHistory(name, entry, &parent);
  }
  return py::make_tuple(status, parent, entry.frame.capacity, entry.frame.has_buffer,
    entry.frame.is_static, entry.history.retained, entry.history.oldest, entry.history.newest);
}

py::tuple inspect_lookup(const Buffer & buffer, const std::string & target,
  const std::string & source, Timestamp stamp)
{
  Buffer::LookupInspection details;
  {
    py::gil_scoped_release release;
    details = buffer.inspectLookup(target, source, stamp);
  }
  return py::make_tuple(details.result.status, details.result.timestamp, details.unknown_target,
    details.unknown_source, details.child, details.current_parent, details.requested,
    details.history ? py::cast(details.history->oldest) : py::none(),
    details.history ? py::cast(details.history->newest) : py::none());
}

py::list frame_history(const Buffer & buffer)
{
  std::vector<Buffer::FrameHistory> frames;
  {
    py::gil_scoped_release release;
    frames = buffer.frameHistory();
  }
  py::list records;
  for (const auto & [frame, history] : frames) {
    const auto parent = frame.parent ? frames.at(frame.parent - 1).frame.name : std::string{};
    records.append(py::make_tuple(frame.name, parent, history.oldest, history.newest, history.retained));
  }
  return records;
}

}  // namespace

PYBIND11_MODULE(_native, module)
{
  module.doc() = "Native shared memory TF readers and writers";
  bind_writer(module);
  py::enum_<Status>(module, "Status")
  .value("OK", Status::ok)
  .value("UNKNOWN_FRAME", Status::unknown_frame)
  .value("DISCONNECTED", Status::disconnected)
  .value("PAST", Status::past)
  .value("FUTURE", Status::future)
  .value("EMPTY", Status::empty)
  .value("BUSY", Status::busy)
  .value("CYCLE", Status::cycle)
  .value("LISTENER_UNAVAILABLE", Status::listener_unavailable)
  .value("MAPPING_ERROR", Status::mapping_error)
  .value("STALE_HANDLE", Status::stale_handle)
  .value("STOPPED", Status::stopped)
  .value("TIMEOUT", Status::timeout)
  .value("INVALID_ARGUMENT", Status::invalid_argument)
  .value("WAIT_ERROR", Status::wait_error)
  .value("CANCELLED", Status::cancelled);

  module.def("describe", &describe);
  module.def("ring_size_bytes", [](std::uint32_t capacity) {
    if (!valid_capacity(capacity)) {
      throw py::value_error("ring capacity must be a positive power of two");
    }
    return ring_size(capacity);
  }, py::arg("capacity"), "Return the logical shared-memory bytes for a ring.");
  py::class_<Cancellation>(module, "Cancellation")
  .def(py::init<>())
  .def("cancel", &Cancellation::cancel, py::call_guard<py::gil_scoped_release>());
  py::class_<FrameHandle>(module, "FrameHandle")
  .def_readonly("id", &FrameHandle::id)
  .def("__bool__", [](FrameHandle handle) {return static_cast<bool>(handle);});

  py::class_<Result>(module, "Result")
  .def_readonly("status", &Result::status)
  .def_readonly("timestamp", &Result::timestamp)
  .def("matrix", [](const Result & result) {return matrix(result.pose);})
  .def("pose_values", [](const Result & result) {
      const auto & t = result.pose.translation;
      const auto & q = result.pose.rotation;
      return py::make_tuple(t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w());
    })
  .def("pose", [](const Result & result) {return pose(result.pose);});

  auto api = py::class_<Buffer, std::shared_ptr<Buffer>>(module, "Buffer")
    .def(py::init([](std::optional<std::uint64_t> domain, const std::string & name,
      const std::string & prefix,
      bool eager, bool prefault, unsigned retries, unsigned depth, unsigned recent,
      bool use_shared_backend) {
      BufferOptions options;
      options.domain_id = domain;
      options.shm_namespace = name;
      options.shm_prefix = prefix;
      options.eager_mapping = eager;
      options.prefault = prefault;
      options.max_retries = retries;
      options.max_depth = depth;
      options.recent_samples = recent;
      options.use_shared_backend = use_shared_backend;
      return std::make_shared<Buffer>(std::move(options));
    }), "domain_id"_a = py::none(), "shm_namespace"_a = "default", "shm_prefix"_a = "shm_tf",
    "eager_mapping"_a = false, "prefault"_a = false, "max_retries"_a = 8,
    "max_depth"_a = 1024, "recent_samples"_a = 4, "use_shared_backend"_a = true)
    .def("close", &Buffer::close, py::call_guard<py::gil_scoped_release>())
    .def("clear_cache", &Buffer::clearCache, py::call_guard<py::gil_scoped_release>())
    .def("buffer_info", &buffer_info)
    .def_property_readonly("discovery_name", &Buffer::discoveryName)
    .def("inspect_lookup", &inspect_lookup)
    .def("frame_topology", &frame_topology, py::arg("include_types") = false)
    .def("wait_for_graph_change", [](const Buffer & buffer, std::uint64_t instance,
      std::uint64_t revision, Timestamp timeout, const Cancellation * cancellation) {
        Buffer::GraphVersion current;
        Status status;
        {
          py::gil_scoped_release release;
          status = buffer.waitForGraphChange({instance, revision}, current,
              Buffer::Timeout(timeout), cancellation, check_signals);
        }
        return py::make_tuple(status, current.instance, current.revision);
      }, "instance"_a, "revision"_a, "timeout_ns"_a, "cancellation"_a = py::none())
    .def("wait_for_transform_change", [](const Buffer & buffer, const std::string & target,
      const std::string & source, const Result * previous) {
        py::gil_scoped_release release;
        return buffer.waitForTransformChange(
          target, source, previous, Buffer::Timeout::max(), nullptr, check_signals);
      }, "target"_a, "source"_a, "previous"_a = py::none())
    .def("frame_info", &frame_info)
    .def("frame_history", &frame_history)
    .def("lookup_cancellable", [](const Buffer & buffer, const std::string & target,
      const std::string & source, Timestamp stamp, Timestamp timeout,
      const Cancellation & cancellation) {
        py::gil_scoped_release release;
        return buffer.lookupTransform(target, source, stamp, Buffer::Timeout(timeout), &cancellation);
      })
    .def("lookup_full_cancellable", [](const Buffer & buffer, const std::string & target,
      Timestamp target_stamp, const std::string & source, Timestamp source_stamp,
      const std::string & fixed, Timestamp timeout, const Cancellation & cancellation) {
        py::gil_scoped_release release;
        return buffer.lookupTransform(target, target_stamp, source, source_stamp, fixed,
          Buffer::Timeout(timeout), &cancellation);
      })
    .def("lookup_velocity", [](const Buffer & buffer, const std::string & tracking,
      const std::string & observation, const std::string & reference,
      const std::array<double, 3> & point, const std::string & point_frame,
      Timestamp time, Timestamp interval) {
        VelocityResult result;
        {
          py::gil_scoped_release release;
          result = buffer.lookupVelocity(tracking, observation, reference,
              {point[0], point[1], point[2]}, point_frame, time, Buffer::Timeout(interval));
        }
        return py::make_tuple(result.status,
          py::make_tuple(result.linear.x(), result.linear.y(), result.linear.z()),
          py::make_tuple(result.angular.x(), result.angular.y(), result.angular.z()));
      })
    .def("frame_chain", [](const Buffer & buffer, const std::string & target, Timestamp target_time,
      const std::string & source, Timestamp source_time, const std::string & fixed) {
        Status status;
        std::vector<std::string> path;
        {
          py::gil_scoped_release release;
          status = buffer.frameChain(target, target_time, source, source_time, fixed, path);
        }
        return py::make_tuple(status, std::move(path));
      })
    .def("get_frame_id", &Buffer::getFrameId, py::call_guard<py::gil_scoped_release>())
    .def("preload", &Buffer::preload, py::call_guard<py::gil_scoped_release>())
    .def("prepare", &Buffer::prepare, py::call_guard<py::gil_scoped_release>())
    .def("batch", &batch, "target"_a, "source"_a, "times"_a, "points"_a,
      "fixed"_a, "target_time"_a, "advanced"_a);
  expose_lookup<std::string>(api);
  expose_lookup<FrameHandle>(api);
  shm_tf_py::expose_async(module);
}
