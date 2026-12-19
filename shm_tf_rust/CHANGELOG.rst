^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for the shm-tf Rust crates
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Update both crates and the exact ``shm-tf-sys`` dependency to 0.7.0.
* Remove ``GraphWriter::heartbeat()`` and the ``liveness_lease_ms`` field
  from ``WriterOptions``. Keep the writer alive for the lifetime of the graph.

0.6.1 (2026-12-18)
------------------
* Align ``shm-tf`` and its pinned ``shm-tf-sys`` dependency with the
  ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Add the ``shm-tf`` crate for reading transforms, owning the graph and
  publishing through direct rings or transform writer queues without ROS.
* Generate raw bindings from the installed C headers in ``shm-tf-sys``.
  Enable the ``model`` feature to load static transforms when the C library
  includes model support.
