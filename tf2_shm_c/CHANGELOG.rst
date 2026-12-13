^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_c
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.2.0 (2026-12-13)
------------------
* Allow a C graph writer to reserve fixed-parent edges at startup.
* Add an opaque ring writer handle for opening, updating, and releasing
  one reserved edge.

0.1.0 (2026-12-13)
------------------
* Expose the native buffer through a C header and a shared library, with opaque
  handles and status codes.
* Support timed pose lookups, transform insertion, writer heartbeats, and clock
  resets.
* Provide a standalone CMake target and an example that reads a transform from
  a Python writer.
