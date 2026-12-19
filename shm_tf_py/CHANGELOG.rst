^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Expose translation and quaternion components as a flat tuple through
  the native lookup result while keeping the NumPy pose API.
* Skip pose composition for cached ``can_transform()`` and
  ``can_transform_full()`` checks.
* Remove ``GraphWriter.heartbeat()`` and the ``liveness_lease_ms``
  constructor argument. Keep the writer open with a ``with`` block
  for the lifetime of the graph.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_py`` to ``shm_tf_py``.
* Import the native Python API from ``shm_tf`` and update any explicit
  shared memory prefix to match the graph owner.

0.5.0 (2026-12-15)
------------------
* Configure named queues on ``GraphWriter`` and inspect them with
  ``queue_stats()``. Use ``TransformWriter`` to submit static and dynamic
  transforms individually or in mixed batches.

0.4.0 (2026-12-15)
------------------
* Add optional ``shm_tf_model.Model`` bindings to load, merge and inspect
  fixed transforms and apply them to a ``GraphWriter``.

0.3.0 (2026-12-13)
------------------
* Add ``TransformUpdate`` and ``GraphWriter.insert_batch()`` for ordered static
  and dynamic writes with individual outcomes.
* Report incompatible listener registry versions from ``Buffer.buffer_info()``
  through ``RegistryAbiMismatch``.
* Document the Python reader and writer APIs under ``docs/api``.

0.2.0 (2026-12-13)
------------------
* Export ``DirectRingWriter`` and let ``GraphWriter`` reserve direct edges
  with the ``direct_writers`` option.
* Test ownership and retained history for direct writes without requiring
  NumPy.

0.1.0 (2026-12-13)
------------------
* Expose the native read-only buffer and GraphWriter through Python bindings
  that run without ROS.
* Return poses and matrices as NumPy arrays and support batch point
  transformations and two-time lookups.
* Provide waits for graph and pose changes, with Ctrl+C support for synchronous
  waits.
