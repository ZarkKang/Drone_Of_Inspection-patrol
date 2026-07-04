# Local Mission Task Schema

This stage does not implement a ground-station network task service. It only
keeps a clean UAV-side function and CLI entry point that a future HTTP handler
can call.

## Input JSON

```json
{
  "task_id": "TASK-20260627-001",
  "drone_code": "DRONE001",
  "shelf_ids": ["A01", "A03", "B02"]
}
```

Rules:

- `task_id` must be non-empty.
- `drone_code` must be non-empty.
- `shelf_ids` must be a non-empty list.
- `shelf_ids` must not contain duplicates.
- Every `shelf_id` must exist in `config/shelves.yaml`.
- `shelves.yaml` must contain `coordinate_frame`.

## Generated Active Mission

`apply_mission_task.py` generates:

```text
src/payload/uav_ground_bridge/config/active_mission.yaml
```

The generated file contains the requested shelf order, shelf metadata, hover
scan position, yaw, arrival radius, and dwell time. The long-term
`shelves.yaml` shelf library is never modified by normal task generation.

If an existing `active_mission.yaml` is marked as `running`, `executing`, or
`in_progress`, the script refuses to overwrite it unless `--force-replace` is
explicitly used.

## Planner Export

`export_active_mission_to_planner.py` converts the active mission into the
current EGO mode 4 waypoint format:

```yaml
mode: 4
points:
  - [x, y, z, yaw, time]
```

The output file is:

```text
src/payload/uav_ground_bridge/config/generated/active_planner_waypoints.yaml
```

This does not auto take off and does not auto start inspection. It only means
the mission files are prepared.
