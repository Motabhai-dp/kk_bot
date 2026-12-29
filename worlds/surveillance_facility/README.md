# Surveillance facility world

An indoor office and research facility for LiDAR SLAM and autonomous surveillance with `kk_bot`.

One self-contained file, `surveillance_facility.sdf`: SDF 1.7, box geometry and plain colours only. No meshes, textures, downloaded models or plugins.

## Floor plan

25 x 20 m, walls 3 m high and 0.15 m thick. x points east, y north. The robot spawns at (0, 0).

```
 y=10 ┌──────────┬───────┬───────┬───────────────────────────────┐
      │          │       │       │ B        L corridor           │
      │Conference│Office │Office │ r ┌──────────────┬────────────┤
      │  7 x 6   │   1   │   2   │ a │   Office 3   │  Storage   │
  y=4 ├───┤ ├────┴─┤ ├───┴─┤ ├───┘   └─────┤ ├──────┴────┤ ├─────┤
      │                     Main corridor (2 m)                  │
  y=2 ├──────────┤ ├─────┐                ┌──────────┤    ├──────┤
      │                  ░                │                      │
      │  Research lab    ░  Central lobby                        │
      │                  ░   (0,0) spawn     Surveillance area   │
      │                  ░                │                      │
 y=-6 │                  ░───┐        ┌───┤                      │
      │                  ░      Reception │                      │
y=-10 └──────────────────┴─────┤entrance├─┴──────────────────────┘
    x=-12.5              x=-4          x=4                    x=12.5
                                   ░ = glazed partition
```

| Area | Size (m) | Purpose |
| --- | --- | --- |
| Entrance and reception | 8 x 4 | Reception desk, sofa, closed entrance doors |
| Central lobby | 8 x 8 | Start area, two pillars, open for turning |
| Main corridor | 25 x 2 | Long straight walls for scan matching |
| Branch and L corridor | 1.5 wide | T-junction with the main corridor, then a right-angle turn |
| Conference room | 7 x 6 | Table and six chairs |
| Office 1, Office 2 | 4 x 6 | Desk, chair, cabinet |
| Office 3 | 4 x 4.5 | Desk, two doors |
| Storage | 4.5 x 4.5 | Shelves and boxes, two doors |
| Research lab | 8.5 x 12 | Benches, rack, pillar, dead-end passage |
| Surveillance area | 8.5 x 12 | Monitoring consoles, two pillars, open floor |

Doors are 1.2 to 1.4 m openings with frames; leaves stand open inside the rooms.

**Loops:** main corridor, storage, L corridor, branch, back to the corridor. Also corridor, lab, lobby, corridor.

## Run

With ROS 2 Humble and Gazebo Classic 11 (what the robot's plugins use):

```bash
source /opt/ros/humble/setup.bash && source ~/kk_ws/install/setup.bash
ros2 launch kk_bot sim.launch.py world:=$HOME/kk_ws/src/kk_bot/worlds/surveillance_facility/surveillance_facility.sdf
```

World only, without the robot: `gazebo surveillance_facility.sdf`.

Then, each in its own terminal: `my_holo_control.py` to drive, `mapping.launch.py` to map, and `rviz2` with `config/nav.rviz`, as in the main README. Save the map under its own name, for example `-f ~/kk_maps/surveillance`.

Gazebo Fortress: `ign gazebo surveillance_facility.sdf`.

## Navigation challenges

Robot footprint assumed: about 0.7 m across (radius 0.35 m).

| Challenge | Where (x, y) | What it exercises | Clearance |
| --- | --- | --- | --- |
| A. Corridor chicanes | Main corridor: x = -11.0 and -9.6; x = 8.1 and 11.5 | Sideways repositioning without turning | 1.15 m beside each box |
| B. Offset doorways | Office 3 doors at x = 5.0 and 7.0; storage doors at x = 9.2 and 11.5 | Lateral shift between two doors | 1.2 m openings |
| C. Obstacle zone | Surveillance area, x 4 to 10, y -8.5 to 0.5 | Omnidirectional avoidance, several routes | about 1 m or more |
| D. Junctions and loops | T at (3.25, 4); L at (3.25, 9.25); pilasters at (9, 9.85) and (3.85, 7) | Scan matching and loop closure | pilasters leave 1.2 m |
| E. Dead end | Lab north side, x -12.4 to -9.4, y 0.3 to 1.9 | Recovery: back out or strafe out | 1.65 m wide, 1.3 m entrance |

(F, the surveillance checkpoints, are listed below.)

## Surveillance checkpoints

Painted floor squares, visual only, so the LiDAR ignores them. The number of pips gives the checkpoint number.

| No. | Location | (x, y) | Colour |
| --- | --- | --- | --- |
| 1 | Reception | (0.5, -8.0) | red |
| 2 | Conference room | (-7.0, 5.2) | orange |
| 3 | Office 1 | (-3.5, 6.3) | yellow |
| 4 | Storage | (10.2, 6.0) | green |
| 5 | Surveillance area | (10.0, -1.8) | blue |
| 6 | West end of the main corridor | (-11.9, 3.0) | purple |

## Integration notes (not applied)

- Use a holonomic setup. The project's `config/nav2.yaml` already uses the MPPI `Omni` motion model; a differential-drive configuration would not use sideways movement.
- A patrol node could send the six checkpoint positions to Nav2 in turn.
- Old maps of this facility no longer match. Make a new one before localising.

## Validation

**The upgraded world has not been tested or validated.** Gaps above were worked out from the coordinates, not measured in simulation. The earlier results (syntax, overlaps, reachability, robot tour) were for the version before this upgrade, and the images in `screenshots/` also show that earlier version.

## Dependencies

The world needs nothing beyond Gazebo itself. Driving the robot needs the packages listed in the main README.

## Assumptions and limitations

- **Fortress is not tested.** It was not installed on the development machine. The robot itself uses Gazebo Classic plugins (`libgazebo_ros_*`), so in Fortress only the world would work; the robot would need Fortress plugins and `ros_gz_bridge`.
- Robot footprint assumed: radius about 0.35 m (the 4x scaled model).
- The LiDAR sits about 0.38 m high. It sees table and console legs, not table tops.
- Glazed partitions have a solid 1 m lower panel, so the LiDAR treats them as walls.
- No ceiling, so the layout can be viewed from above. Lamps are decorative.
- Colours only, no textures; floor tiles are drawn as joint lines.
- The entrance doors are closed: the robot cannot leave the building.
