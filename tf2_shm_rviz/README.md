# tf2_shm_rviz

**Shared Memory TF** is an RViz transformer plugin for applications that already
run a local [tf2_shm listener](../tf2_shm_ros/README.md). The plugin reads TF
from shared memory and uses RViz’s existing ROS node for callback delivery.

The [starter configuration](config/shared_memory_map.rviz) selects the plugin
at startup and displays `/map`. It is installed under
`share/tf2_shm_rviz/config/shared_memory_map.rviz`.

An RViz config stores the selection under `Visualization Manager`:

```yaml
Visualization Manager:
  Global Options:
    Fixed Frame: map
  Transformation:
    Current:
      Class: tf2_shm_rviz/Shared Memory TF
```

By default the plugin attaches to the listener in RViz’s ROS domain with the
`default` namespace and `tf2_shm` prefix. Match a different listener by setting
the RViz parameters `tf2_shm.shm_namespace` and `tf2_shm.shm_prefix`. The plugin
reads these settings when selected. The parameters it declares are read-only.

For example, the RViz node parameters for a listener with
`common.shm_namespace: robot_a` are:

```yaml
rviz2:
  ros__parameters:
    tf2_shm.shm_namespace: robot_a
```

## Compatibility

The transformer supports frame discovery, single-time and advanced temporal
lookups, pose transforms, and asynchronous waits for stamped messages. Displays
using RViz’s generic transformer interface can use those operations.

The built-in **TF**, **RobotModel**, and **LaserScan** displays in stock RViz
currently require RViz’s standard TF transformer. They need upstream changes
to work with the shared-memory transformer.

## Known issues

RViz can crash when you click **Save** in the **Transformation** panel while a
display is waiting for TF. This can happen when switching in either direction
between **TF** and **Shared Memory TF**.

To switch safely, close RViz and reopen it with the desired transformer already
selected in the RViz configuration. The shared-memory listener can stay running.
