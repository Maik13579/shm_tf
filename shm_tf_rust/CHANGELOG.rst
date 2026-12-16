^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for the shm-tf Rust crates
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.6.0 (2026-12-16)
------------------
* Add the ``shm-tf`` crate for reading transforms, owning the graph and
  publishing through direct rings or transform writer queues without ROS.
* Generate raw bindings from the installed C headers in ``shm-tf-sys``.
  Enable the ``model`` feature to load static transforms when the C library
  includes model support.
