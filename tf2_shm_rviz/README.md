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

Stock RViz's **TF**, **RobotModel**, and **LaserScan** displays check for the
concrete standard TF transformer. TF also reads parents and timestamps through
its concrete buffer, and LaserScan uses that buffer for motion compensation.
This package ships adapted versions that run with either **TF** or
**Shared Memory TF** while keeping the stock controls, icons, and rendering.

| Display in the `tf2_shm_rviz` group | Class ID for `.rviz` files |
| --- | --- |
| **TF (tf2_shm)** | `tf2_shm_rviz/TF (tf2_shm)` |
| **RobotModel (tf2_shm)** | `tf2_shm_rviz/RobotModel (tf2_shm)` |
| **LaserScan (tf2_shm)** | `tf2_shm_rviz/LaserScan (tf2_shm)` |

When adding a scan display through **Add → By topic**, expand the scan topic
and select **LaserScan (tf2_shm)**. RViz lists both the stock and adapted displays
for the same message type.

The [starter configuration for all three displays](config/default_displays.rviz)
selects **Shared Memory TF** at startup. Existing configurations can use the
class IDs above and keep the rest of each display's properties. To use these
displays with the standard buffer, select `rviz_default_plugins/TF` under
`Visualization Manager → Transformation → Current → Class` before starting RViz.

The stock display source and icons come from
[`ros2/rviz`, tag `14.1.24`](https://github.com/ros2/rviz/tree/14.1.24/rviz_default_plugins).
The adaptations are in [`src/displays`](src/displays). Source files retain their
original notices, and the package installs the [RViz licenses](licenses).
The stock rendering libraries still draw the robot, frames, and point cloud.

The Humble, Jazzy, Lyrical, and Rolling default-plugin source inventories were
checked for references to the concrete TF transformer, buffer, or connector.
These three displays were the only consumers outside RViz's own TF transformer
implementation. Use the other displays, tools, and view controllers from stock RViz.

RViz's standard `TransformationManager` still owns the active transformer.
Displays that call `FrameManagerIface` or use `FrameTransformer` for lookups and
message filters can work with either backend. Plugins that call the concrete
`TFWrapper` or `tf2::BufferCore` need an adapter for Shared Memory TF.

## Known issues

RViz can crash when you click **Save** in the **Transformation** panel while a
display is waiting for TF. This can happen when switching in either direction
between **TF** and **Shared Memory TF**.

To switch safely, close RViz and reopen it with the desired transformer already
selected in the RViz configuration. The shared-memory listener can stay running.
