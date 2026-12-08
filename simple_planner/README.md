# `simple_planner`

Generates route-following reference trajectories with safe-stop, regulatory-element, occupancy-grid, turn-signal, and object-aware speed handling.

## Nodes

### `simple_planner_node`

```mermaid
flowchart LR
    NODE("simple_planner_node")
    S0:::hidden -->|~/ego_data| NODE
    S1:::hidden -->|~/object_list| NODE
    S2:::hidden -->|~/route| NODE
    S3:::hidden -->|~/grid_map| NODE
    NODE o--o|~/enable_left_turn_indicator| SC0:::hidden
    NODE o--o|~/enable_right_turn_indicator| SC1:::hidden
    NODE o--o|~/enable_hazard_lights| SC2:::hidden
    NODE -->|~/trajectory| P0:::hidden
    NODE -->|~/viz/object_interaction_markers| P1:::hidden
    classDef hidden display: none;
```

#### Subscribed Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/ego_data` | `perception_msgs/msg/EgoData` | Current ego state used for planning, timeout checks, and safe-stop fallback |
| `~/object_list` | `perception_msgs/msg/ObjectList` | Perceived objects with predictions used for object-aware speed reduction |
| `~/route` | `route_planning_msgs/msg/Route` | Route with lane, speed-limit, lane-change, and regulatory information |
| `~/grid_map` | `nav_msgs/msg/OccupancyGrid` | Occupancy grid used to stop before blocked cells when grid-map handling is enabled |

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/trajectory` | `trajectory_planning_msgs/msg/Trajectory` | Planned reference trajectory for the ego vehicle |
| `~/viz/object_interaction_markers` | `visualization_msgs/msg/MarkerArray` | RViz markers for object-conflict positions during the speed-reduction loop |

#### Service Clients

| Service | Type | Description |
| --- | --- | --- |
| `~/enable_left_turn_indicator` | `std_srvs/srv/SetBool` | Request to enable the left turn indicator |
| `~/enable_right_turn_indicator` | `std_srvs/srv/SetBool` | Request to enable the right turn indicator |
| `~/enable_hazard_lights` | `std_srvs/srv/SetBool` | Request to enable the hazard lights |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `vehicle_frame_id` | `string` | `"base_link"` | Frame ID of local vehicle frame in which the trajectory is planned |
| `trajectory_frame_id` | `string` | `"base_link"` | Frame ID of published reference trajectory |
| `fixed_over_time_frame_id` | `string` | `"map"` | Frame ID of frame that is fixed over time for finding temporal transforms |
| `frequency` | `float` | `10.0` | Frequency of reference planning cycle (Hz) |
| `route_timeout` | `float` | `1.0` | Time after which a received route is considered invalid (s) (use -1 for no timeout) |
| `ego_data_timeout` | `float` | `1.0` | Time after which a received ego vehicle data is considered invalid (s) (use -1 for no timeout) |
| `object_timeout` | `float` | `1.0` | Time after which a received object list is considered invalid (s) (use -1 for no timeout) |
| `grid_map_timeout` | `float` | `1.0` | Time after which a received grid map is considered invalid (s) (use -1 for no timeout) |
| `trajectory_horizon` | `float` | `10.0` | Time horizon of the reference trajectory (s) |
| `n_states` | `int` | `51` | Number of states in the output trajectory |
| `interpolation_type` | `int` | `1` | 0: linear, 1: cubic spline |
| `v_ref` | `float` | `13.89` | Reference velocity (m/s); set for all states in the trajectory. Set to '-1.0' to use velocity from route. |
| `v_offset` | `float` | `0.0` | Offset added to the reference velocity (m/s); may be negative |
| `a_decel` | `float` | `-0.5` | Desired deceleration for braking at stop points, e.g. stop lines, objects, or end of route (m/s^2) - must be < 0.0 |
| `a_max_decel` | `float` | `-1.0` | Maximum deceleration for safe-stop trajectories and for stop points that cannot be reached with a_decel (m/s^2) - must be < 0.0 and <= a_decel |
| `stop_move_up_distance` | `float` | `2.0` | While standing, keep standing until the next stop point is more than this distance ahead (m) |
| `trigger_turn_signals` | `bool` | `true` | True: planner will trigger turn signal services; false: planner will not request turn signals |
| `consider_grid_map` | `bool` | `false` | True: planner will consider grid map; false: planner will ignore grid map |
| `grid_occupied_threshold` | `int` | `50` | Minimum occupancy value that is considered as blocked within the grid map |
| `consider_out_of_grid` | `bool` | `false` | True: path points falling outside the grid map are treated as blocked; false: points outside the grid map are treated as free to drive |
| `grid_longitudinal_safety_distance` | `float` | `1.5` | Longitudinal ego-box margin for occupied-cell collision checks; negative values shrink the box (m) |
| `grid_lateral_safety_distance` | `float` | `0.0` | Lateral ego-box margin for occupied-cell collision checks; negative values shrink the box (m) |
| `consider_traffic_lights` | `bool` | `true` | True: planner will consider traffic lights; false: planner will ignore traffic lights |
| `consider_stop_signs` | `bool` | `true` | True: planner will consider stop signs; false: planner will ignore stop signs |
| `consider_yield_signs` | `bool` | `true` | True: planner will consider yield signs; false: planner will ignore yield signs |
| `offset_to_stop_line` | `float` | `0.0` | Additional distance to stop in front of a regulatory-element stop line (m) (default: 0.0 -> stops with front of vehicle at stop line) |
| `ignore_stop_line_threshold` | `float` | `0.5` | A stop line will be ignored if the front of the vehicle has already passed the stop line by more than this threshold (m) |
| `consider_future_states` | `bool` | `false` | True: trajectory will consider forecast states of supported regulatory elements; false: trajectory will only consider their current state |
| `consider_objects` | `bool` | `true` | True: planner will consider perceived objects on the route; false: planner will ignore objects |
| `ignore_objects_behind_ego` | `bool` | `true` | Exclude objects with reference-point x < 0 in vehicle_frame_id |
| `min_prediction_probability` | `float` | `0.0` | Consider predictions with probability > this threshold; otherwise use the most likely one |
| `object_longitudinal_safety_distance` | `float` | `1.5` | Longitudinal ego-box margin for object conflict detection, applied along the path (follows curves, not beyond a stop point); negative values shrink the box (m) |
| `object_lateral_safety_distance` | `float` | `0.0` | Lateral ego-box margin for object conflict detection; negative values shrink the box (m) |
| `object_interaction_time_window` | `float` | `0.5` | Maximum time offset for counting a spatial overlap as interaction (s) |
| `object_velocity_reduction_step` | `float` | `0.1` | Velocity decrement per object-avoidance iteration (m/s) |
| `object_velocity_release_step` | `float` | `0.5` | Maximum velocity increase per cycle after hysteresis cleared object conflicts (m/s) |
| `object_standstill_speed_threshold` | `float` | `0.2` | Publish standstill if object avoidance would require a lower speed cap (m/s) |
| `object_velocity_release_hysteresis_cycles` | `int` | `3` | Number of conflict-free cycles required before increasing the remembered object speed cap |
| `object_stop_speed_threshold` | `float` | `2.0` | Objects slower than this (now or on average over their prediction, or without prediction) get a stop point in front of the conflict instead of a speed cap (m/s) |
| `publish_object_interaction_markers` | `bool` | `true` | Publish RViz markers for the conflict explaining the final speed reduction |
| `lane_change_distance_factor` | `float` | `6.0` | Factor multiplied with the current velocity to determine the lane change distance (m) |
| `lane_change_min_distance_factor` | `float` | `2.0` | Factor multiplied with the vehicle length to determine the minimum lane change distance (m) |
| `diagnostic_updater.topic_diagnostics.ego_data.min_frequency` | `float` | - | Minimum frequency for incoming ego-data messages |
| `diagnostic_updater.topic_diagnostics.ego_data.max_frequency` | `float` | - | Maximum frequency for incoming ego-data messages |
| `diagnostic_updater.topic_diagnostics.ego_data.min_acceptable_timestamp_delta` | `float` | - | Minimum acceptable timestamp delta for incoming ego-data messages |
| `diagnostic_updater.topic_diagnostics.ego_data.max_acceptable_timestamp_delta` | `float` | - | Maximum acceptable timestamp delta for incoming ego-data messages |
| `diagnostic_updater.topic_diagnostics.object_list.min_frequency` | `float` | - | Minimum frequency for incoming object-list messages |
| `diagnostic_updater.topic_diagnostics.object_list.max_frequency` | `float` | - | Maximum frequency for incoming object-list messages |
| `diagnostic_updater.topic_diagnostics.object_list.min_acceptable_timestamp_delta` | `float` | - | Minimum acceptable timestamp delta for incoming object-list messages |
| `diagnostic_updater.topic_diagnostics.object_list.max_acceptable_timestamp_delta` | `float` | - | Maximum acceptable timestamp delta for incoming object-list messages |
| `diagnostic_updater.topic_diagnostics.route.min_frequency` | `float` | - | Minimum frequency for incoming route messages |
| `diagnostic_updater.topic_diagnostics.route.max_frequency` | `float` | - | Maximum frequency for incoming route messages |
| `diagnostic_updater.topic_diagnostics.route.min_acceptable_timestamp_delta` | `float` | - | Minimum acceptable timestamp delta for incoming route messages |
| `diagnostic_updater.topic_diagnostics.route.max_acceptable_timestamp_delta` | `float` | - | Maximum acceptable timestamp delta for incoming route messages |
| `diagnostic_updater.topic_diagnostics.grid_map.min_frequency` | `float` | - | Minimum frequency for incoming grid-map messages |
| `diagnostic_updater.topic_diagnostics.grid_map.max_frequency` | `float` | - | Maximum frequency for incoming grid-map messages |
| `diagnostic_updater.topic_diagnostics.grid_map.min_acceptable_timestamp_delta` | `float` | - | Minimum acceptable timestamp delta for incoming grid-map messages |
| `diagnostic_updater.topic_diagnostics.grid_map.max_acceptable_timestamp_delta` | `float` | - | Maximum acceptable timestamp delta for incoming grid-map messages |
| `diagnostic_updater.diagnosed_publishers.trajectory.min_frequency` | `float` | - | Minimum frequency for published trajectory messages |
| `diagnostic_updater.diagnosed_publishers.trajectory.max_frequency` | `float` | - | Maximum frequency for published trajectory messages |
| `diagnostic_updater.diagnosed_publishers.trajectory.min_acceptable_timestamp_delta` | `float` | - | Minimum acceptable timestamp delta for published trajectory messages |
| `diagnostic_updater.diagnosed_publishers.trajectory.max_acceptable_timestamp_delta` | `float` | - | Maximum acceptable timestamp delta for published trajectory messages |

## Launch Files

### [`simple_planner.launch.py`](launch/simple_planner.launch.py)

| Argument | Default | Description |
| --- | --- | --- |
| `ego_data_topic` | `"~/ego_data"` | Remapped input topic for ego state |
| `object_list_topic` | `"~/object_list"` | Remapped input topic for perceived objects |
| `route_topic` | `"~/route"` | Remapped input topic for the route |
| `grid_map_topic` | `"~/grid_map"` | Remapped input topic for the occupancy grid |
| `trajectory_topic` | `"~/trajectory"` | Remapped output topic for the planned trajectory |
| `object_interaction_markers_topic` | `"~/viz/object_interaction_markers"` | Remapped output topic for object-conflict RViz markers |
| `left_turn_indicator_service` | `"~/enable_left_turn_indicator"` | Remapped service for requesting the left turn indicator |
| `right_turn_indicator_service` | `"~/enable_right_turn_indicator"` | Remapped service for requesting the right turn indicator |
| `hazard_lights_service` | `"~/enable_hazard_lights"` | Remapped service for requesting hazard lights |
| `name` | `"simple_planner"` | node name |
| `namespace` | `""` | node namespace |
| `params` | `os.path.join(get_package_share_directory("simple_planner"), "config", "params.yml")` | path to parameter file |
| `log_level` | `"info"` | ROS logging level (debug, info, warn, error, fatal) |
| `use_sim_time` | `"false"` | use simulation clock |
| `ros_tracing` | `"false"` | Enable tracing |
