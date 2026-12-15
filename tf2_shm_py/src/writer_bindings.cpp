// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Expose the native writer and serialize its use by Python threads.

#include "writer_bindings.hpp"

#include <array>
#include <mutex>
#include <stdexcept>
#include <utility>

#include <pybind11/stl.h>

#include "tf2_shm_core/direct_ring_writer.hpp"
#include "tf2_shm_core/detail/direct_writer_cache.hpp"
#include "tf2_shm_core/graph.hpp"
#include "tf2_shm_core/transform_writer.hpp"
#ifdef TF2_SHM_WITH_MODEL
#include "tf2_shm_model/model.hpp"
#endif

namespace py = pybind11;
using namespace pybind11::literals;
using namespace tf2_shm;

namespace
{
Pose native_pose(const std::array<double, 3> & position, const std::array<double, 4> & xyzw)
{
  return {{xyzw[3], xyzw[0], xyzw[1], xyzw[2]}, {position[0], position[1], position[2]}};
}

class Writer
{
public:
  explicit Writer(WriterOptions options)
  : writer_(std::make_unique<GraphWriter>(std::move(options))) {}

  Insertion insert(const std::string & parent, const std::string & child, Timestamp stamp,
    const std::array<double, 3> & position, const std::array<double, 4> & xyzw, bool is_static)
  {
    return use([&](GraphWriter & writer) {
      return writer.insert(parent, child, stamp, native_pose(position, xyzw), is_static);
    });
  }

  std::vector<BatchInsertion> insert_batch(const std::vector<TransformUpdate> & updates)
  {
    return use([&](GraphWriter & writer) {return writer.insert_batch(updates);});
  }

#ifdef TF2_SHM_WITH_MODEL
  // Copy while holding the GIL so another thread can safely edit its model.
  void apply(Model model)
  {
    use([&](GraphWriter & writer) {model.apply(writer);});
  }
#endif

  std::vector<QueueStats> queue_stats()
  {
    return use([](GraphWriter & writer) {return writer.queue_stats();});
  }

  void heartbeat() {use([](GraphWriter & writer) {writer.heartbeat();});}
  void reset() {use([](GraphWriter & writer) {writer.reset();});}

  void close()
  {
    py::gil_scoped_release release;
    std::lock_guard lock(mutex_);
    writer_.reset();
  }

private:
  template<typename Operation>
  auto use(Operation operation) -> decltype(operation(std::declval<GraphWriter &>()))
  {
    // Drop the GIL before taking the writer lock so another Python thread can close it.
    py::gil_scoped_release release;
    std::lock_guard lock(mutex_);
    if (!writer_) {throw std::runtime_error("graph writer is closed");}
    return operation(*writer_);
  }

  std::mutex mutex_;
  std::unique_ptr<GraphWriter> writer_;
};

struct QueueHandle
{
  std::unique_ptr<TransformWriter> writer;

  TransformWriter & get()
  {
    if (!writer) {throw std::runtime_error("transform writer is closed");}
    return *writer;
  }
};

class RingWriterHandle
{
public:
  RingWriterHandle(const NamespaceOptions & options, const std::string & parent,
    const std::string & child)
  : writer_(std::make_unique<DirectRingWriter>(options, parent, child)) {}

  InsertStatus insert(Timestamp stamp,
    const std::array<double, 3> & position, const std::array<double, 4> & xyzw)
  {
    py::gil_scoped_release release;
    std::lock_guard lock(mutex_);
    if (!writer_) {throw std::runtime_error("direct ring writer is closed");}
    return writer_->insert(stamp, native_pose(position, xyzw));
  }

  void close()
  {
    py::gil_scoped_release release;
    std::lock_guard lock(mutex_);
    writer_.reset();
  }

private:
  std::mutex mutex_;
  std::unique_ptr<DirectRingWriter> writer_;
};
}  // namespace

void bind_writer(py::module_ & module)
{
  py::enum_<InsertStatus>(module, "InsertStatus")
  .value("ACCEPTED", InsertStatus::accepted)
  .value("OLDER", InsertStatus::older)
  .value("DUPLICATE", InsertStatus::duplicate)
  .value("CONFLICT", InsertStatus::conflict)
  .value("INVALID", InsertStatus::invalid)
  .value("EXHAUSTED", InsertStatus::exhausted)
  .value("REGISTRY_FULL", InsertStatus::registry_full)
  .value("SHM_BUDGET_EXCEEDED", InsertStatus::shm_budget_exceeded)
  .value("DELEGATED", InsertStatus::delegated)
  .value("BUSY", InsertStatus::busy)
  .value("LISTENER_UNAVAILABLE", InsertStatus::listener_unavailable)
  .value("STALE_HANDLE", InsertStatus::stale_handle);

  py::class_<Insertion>(module, "Insertion", "Result of attempting to publish one transform.")
  .def_readonly("status", &Insertion::status)
  .def_readonly("topology_changed", &Insertion::topology_changed)
  .def_readonly("previous_timestamp_ns", &Insertion::previous);

  py::class_<TransformUpdate>(module, "TransformUpdate", "One parent-from-child pose in a batch.")
  .def(py::init([](std::string parent, std::string child, Timestamp stamp,
    const std::array<double, 3> & position, const std::array<double, 4> & xyzw, bool is_static) {
      return TransformUpdate{std::move(parent), std::move(child), stamp,
        native_pose(position, xyzw), is_static};
    }), "parent"_a, "child"_a, "timestamp_ns"_a, "translation"_a, "quaternion_xyzw"_a,
    py::kw_only(), "is_static"_a = false)
  .def_readonly("parent", &TransformUpdate::parent)
  .def_readonly("child", &TransformUpdate::child)
  .def_readonly("timestamp_ns", &TransformUpdate::timestamp)
  .def_readonly("is_static", &TransformUpdate::is_static)
  .def_property_readonly("translation", [](const TransformUpdate & update) {
      const auto & t = update.pose.translation;
      return py::make_tuple(t.x(), t.y(), t.z());
    })
  .def_property_readonly("quaternion_xyzw", [](const TransformUpdate & update) {
      const auto & q = update.pose.rotation;
      return py::make_tuple(q.x(), q.y(), q.z(), q.w());
    });

  py::class_<BatchInsertion>(module, "BatchInsertion", "Outcome for one update in a writer batch.")
  .def_readonly("result", &BatchInsertion::result)
  .def_property_readonly("error", [](const BatchInsertion & insertion) -> py::object {
      if (!insertion.error) {return py::none();}
      try {
        std::rethrow_exception(insertion.error);
      } catch (const std::exception & error) {
        return py::str(error.what());
      }
    });

  py::class_<TransformWriterOptions>(module, "TransformWriterOptions")
  .def(py::init([](std::vector<std::string> prefixes, std::uint32_t capacity,
    std::uint32_t history, std::uint32_t limit) {
      return TransformWriterOptions{std::move(prefixes), capacity, history, limit};
    }), "child_prefixes"_a, py::kw_only(), "queue_capacity"_a = 128,
    "ring_capacity"_a = 0, "max_children"_a = 0);

  py::class_<QueueStats>(module, "QueueStats")
  .def_readonly("name", &QueueStats::name)
  .def_readonly("submitted", &QueueStats::submitted)
  .def_readonly("depth", &QueueStats::depth)
  .def_readonly("high_water", &QueueStats::high_water)
  .def_readonly("refused", &QueueStats::refused)
  .def_readonly("accepted", &QueueStats::accepted)
  .def_readonly("rejected", &QueueStats::rejected)
  .def_readonly("stale_epoch", &QueueStats::stale_epoch)
  .def_readonly("discarded", &QueueStats::discarded)
  .def_readonly("children", &QueueStats::children);

  py::enum_<EnqueueStatus>(module, "EnqueueStatus")
  .value("QUEUED", EnqueueStatus::queued)
  .value("FULL", EnqueueStatus::full)
  .value("INVALID", EnqueueStatus::invalid)
  .value("BUSY", EnqueueStatus::busy)
  .value("LISTENER_UNAVAILABLE", EnqueueStatus::listener_unavailable)
  .value("STALE_HANDLE", EnqueueStatus::stale_handle);

  // The GIL serializes short, nonblocking producer operations and close.
  py::class_<QueueHandle>(module, "TransformWriter")
  .def(py::init([](const std::string & queue, std::optional<std::uint64_t> domain,
    std::string name, std::string prefix) {
      NamespaceOptions space{domain, std::move(name), std::move(prefix)};
      return QueueHandle{std::make_unique<TransformWriter>(space, queue)};
    }), "name"_a, py::kw_only(), "domain_id"_a = py::none(),
    "shm_namespace"_a = "default", "shm_prefix"_a = "tf2_shm")
  .def("try_enqueue", [](QueueHandle & self, const std::string & parent,
    const std::string & child, Timestamp stamp, const std::array<double, 3> & position,
    const std::array<double, 4> & xyzw) {
      return self.get().try_enqueue(parent, child, stamp, native_pose(position, xyzw));
    }, "parent"_a, "child"_a, "timestamp_ns"_a, "translation"_a, "quaternion_xyzw"_a)
  .def("try_enqueue_static", [](QueueHandle & self, const std::string & parent,
    const std::string & child, const std::array<double, 3> & position,
    const std::array<double, 4> & xyzw) {
      return self.get().try_enqueue_static(parent, child, native_pose(position, xyzw));
    }, "parent"_a, "child"_a, "translation"_a, "quaternion_xyzw"_a)
  .def("try_enqueue_batch", [](QueueHandle & self, const std::vector<TransformUpdate> & updates) {
      return self.get().try_enqueue_batch(updates);
    }, "updates"_a)
  .def("close", [](QueueHandle & self) {self.writer.reset();})
  .def("__enter__", [](QueueHandle & self) -> QueueHandle & {return self;},
    py::return_value_policy::reference)
  .def("__exit__", [](QueueHandle & self, py::object, py::object, py::object) {self.writer.reset();});

  py::class_<Writer>(module, "GraphWriter", "Native writer for one shared-memory namespace.")
  .def(py::init([](std::optional<std::uint64_t> domain, std::string name, std::string prefix,
    std::uint32_t max_frames, std::uint32_t default_capacity,
    std::unordered_map<std::string, std::uint32_t> capacities, bool preallocate_configured,
    std::uint64_t max_shm_bytes, std::uint32_t liveness_lease_ms,
    std::unordered_map<std::string, std::string> direct_writers,
    std::map<std::string, TransformWriterOptions> transform_writers) {
      WriterOptions options;
      options.domain_id = domain;
      options.shm_namespace = std::move(name);
      options.shm_prefix = std::move(prefix);
      options.max_frames = max_frames;
      options.default_capacity = default_capacity;
      options.capacities = std::move(capacities);
      options.preallocate_configured = preallocate_configured;
      options.max_shm_bytes = max_shm_bytes;
      options.liveness_lease = std::chrono::milliseconds(liveness_lease_ms);
      options.direct_writers = std::move(direct_writers);
      options.transform_writers = std::move(transform_writers);
      py::gil_scoped_release release;
      return std::make_unique<Writer>(std::move(options));
    }), py::kw_only(), "domain_id"_a = py::none(), "shm_namespace"_a = "default",
    "shm_prefix"_a = "tf2_shm", "max_frames"_a = 4096, "default_capacity"_a = 1024,
    "capacities"_a = std::unordered_map<std::string, std::uint32_t>{},
    "preallocate_configured"_a = false, "max_shm_bytes"_a = 0, "liveness_lease_ms"_a = 3000,
    "direct_writers"_a = std::unordered_map<std::string, std::string>{},
    "transform_writers"_a = std::map<std::string, TransformWriterOptions>{})
  .def("queue_stats", &Writer::queue_stats, "Snapshot all input queues in name order.")
  .def("insert", &Writer::insert, "parent"_a, "child"_a, "timestamp_ns"_a,
    "translation"_a, "quaternion_xyzw"_a, py::kw_only(), "is_static"_a = false,
    "Publish a pose mapping points from child to parent.")
  .def("insert_batch", &Writer::insert_batch, "updates"_a,
    "Insert updates in order and publish all topology changes in one revision.")
  .def("heartbeat", &Writer::heartbeat, "Refresh the listener lease.")
  .def("reset", &Writer::reset, "Clear dynamic history and advance the clock epoch.")
  .def("close", &Writer::close, "Stop the writer, wake readers, and release the namespace.")
  .def("__enter__", [](Writer & self) -> Writer & {return self;}, py::return_value_policy::reference)
  .def("__exit__", [](Writer & self, py::object, py::object, py::object) {self.close();});

#ifdef TF2_SHM_WITH_MODEL
  py::class_<Model>(module, "Model", "Ordered fixed transforms for a graph writer.")
  .def(py::init<>())
  .def_static("supports", &Model::supports, "format"_a)
  .def_static("from_file", &Model::from_file, "path"_a, "frame_prefix"_a = "",
    py::call_guard<py::gil_scoped_release>())
  .def_static("from_files", &Model::from_files, "paths"_a, "frame_prefix"_a = "",
    py::call_guard<py::gil_scoped_release>())
  .def_static("from_string", &Model::from_string, "text"_a, "format"_a, "frame_prefix"_a = "",
    py::call_guard<py::gil_scoped_release>())
  .def("merge", &Model::merge, "other"_a)
  .def("add", [](Model & self, const std::string & parent, const std::string & child,
    const std::array<double, 3> & position, const std::array<double, 4> & xyzw) {
      self.add(parent, child, native_pose(position, xyzw));
    }, "parent"_a, "child"_a, "translation"_a, "quaternion_xyzw"_a)
  .def_property_readonly("transforms", &Model::transforms, py::return_value_policy::copy)
  .def("__len__", [](const Model & model) {return model.transforms().size();})
  .def("apply", [](const Model & model, Writer & writer) {writer.apply(model);}, "writer"_a);
#endif

  py::class_<RingWriterHandle>(module, "DirectRingWriter", "Claim and append to a configured ring.")
  .def(py::init([](const std::string & parent, const std::string & child,
    std::optional<std::uint64_t> domain, std::string name, std::string prefix) {
      NamespaceOptions options{domain, std::move(name), std::move(prefix)};
      py::gil_scoped_release release;
      return std::make_unique<RingWriterHandle>(options, parent, child);
    }), "parent"_a, "child"_a, py::kw_only(), "domain_id"_a = py::none(),
    "shm_namespace"_a = "default", "shm_prefix"_a = "tf2_shm")
  .def("insert", &RingWriterHandle::insert, "timestamp_ns"_a, "translation"_a, "quaternion_xyzw"_a)
  .def("close", &RingWriterHandle::close, "Release this writer's claim.")
  .def("__enter__", [](RingWriterHandle & self) -> RingWriterHandle & {return self;},
    py::return_value_policy::reference)
  .def("__exit__", [](RingWriterHandle & self, py::object, py::object, py::object) {self.close();});

  py::class_<detail::DirectWriterCache>(module, "_DirectWriterCache")
  .def(py::init([](std::uint64_t domain, std::string name, std::string prefix) {
      return std::make_unique<detail::DirectWriterCache>(
        NamespaceOptions{domain, std::move(name), std::move(prefix)});
    }))
  .def("insert", [](detail::DirectWriterCache & writers, const std::string & parent,
    const std::string & child, Timestamp stamp, const std::array<double, 3> & position,
    const std::array<double, 4> & xyzw) {
      py::gil_scoped_release release;
      return writers.insert(parent, child, stamp, native_pose(position, xyzw));
    });
}
