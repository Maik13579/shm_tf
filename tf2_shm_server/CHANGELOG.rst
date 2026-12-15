^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_server
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-15)
------------------
* Add a standalone graph owner for applications running without ROS.
  Configure static model files, direct rings and transform writer queues
  in YAML. The server maintains the heartbeat while clients read shared
  memory directly.
