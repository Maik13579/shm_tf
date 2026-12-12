# Shared Memory TF Tree for rqt

Browse the TF tree held by a local `tf2_shm` listener. The plugin reads
the registry directly from shared memory and creates no TF subscriptions.

Open **Plugins → Visualization → Shared Memory TF Tree** in rqt, or
open it on its own:

```bash
ros2 run rqt_gui rqt_gui --standalone tf2_shm_rqt.plugin.SharedMemoryTfTree
```

By default the viewer uses `ROS_DOMAIN_ID` (or 0), namespace `default`,
and prefix `tf2_shm`. To inspect a listener running in another namespace,
enter its settings and click **Connect**. See the [listener configuration](../tf2_shm_ros/README.md)
for the corresponding parameters.

Arrows point from each parent to its child. Drag the graph to pan, scroll to
zoom, or click **Fit graph** to see the whole tree. Type part of a frame name
to highlight matches and their ancestors. Press Enter to focus the next match.
Static frames are green, dynamic frames are blue, and frames without a ring are gray.

Click a frame to see its current parent,
whether it is static or dynamic, how many samples are retained, and the ring’s
capacity and timestamp bounds. A root without a ring is shown as **No ring**.

The estimated rate is based on the number of retained intervals between the
oldest and newest dynamic samples. The timestamps come from TF, so simulated
time is shown as recorded. The tree tracks current parent relationships,
including reparenting, and the selected frame’s history refreshes once per second.
The header shows the listener instance and its total reserved shared memory.
