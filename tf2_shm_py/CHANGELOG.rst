^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Add optional ``tf2_shm_model.Model`` bindings to load and apply static transforms.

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
