^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-13)
------------------
* Expose the native read-only buffer and GraphWriter through Python bindings
  that run without ROS.
* Return poses and matrices as NumPy arrays and support batch point
  transformations and two-time lookups.
* Provide waits for graph and pose changes, with Ctrl+C support for synchronous
  waits.
