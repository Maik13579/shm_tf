^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_robot_state_publisher
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Write movable joint transforms directly to shared memory from joint
  states. Keep fixed joints on ``/tf_static``.
* Add ``generate_direct_writers`` to generate listener reservations from
  an expanded URDF, including mimic joints and an optional frame prefix.
