^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_relay
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Relay newly discovered children and historical parents by producer prefix.

0.4.0 (2026-12-15)
------------------
* Relay preconfigured dynamic transforms with fixed parents over TCP
  between computers on one robot. Send the latest sample on connection
  and forward new samples without replaying the full history.
* Pause an export independently if its parent or transform type changes.
  Report rejected imports per edge.
* Add ``--print-reservations`` to derive a host's direct writer reservations
  from the shared robot configuration.
