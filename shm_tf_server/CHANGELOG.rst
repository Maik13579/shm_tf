^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_server
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_server`` to ``shm_tf_server``.
* Update startup scripts to run ``shm_tf_server``. The default shared
  memory prefix is now ``shm_tf``.

0.5.0 (2026-12-15)
------------------
* Add a standalone graph owner for applications running without ROS.
  Configure static model files, direct rings and transform writer queues
  in YAML. The server maintains the heartbeat while clients read shared
  memory directly.
