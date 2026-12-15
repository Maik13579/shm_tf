^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_robot_state_publisher
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.4.0 (2026-12-15)
------------------
* Write movable joint transforms directly to shared memory from joint
  states. Keep fixed joints on ``/tf_static``.
* Add ``generate_direct_writers`` to generate listener reservations from
  an expanded URDF, including mimic joints and an optional frame prefix.
