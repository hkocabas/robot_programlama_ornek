# frontier_explore

A **from-scratch Python** implementation of *Frontier-Based autonomous exploration*
(Yamauchi, 1997) for the **TurtleBot3** in **ROS 1 Noetic + Gazebo**, built on top of
`gmapping` SLAM and `move_base`.

No third-party C++ exploration package is required — the whole algorithm is in one
readable file: `scripts/frontier_explore.py`.

---

## 1. The idea (how Frontier Exploration works)

A **frontier** is the boundary between **known free space** and **unknown space**
on the occupancy grid. The robot keeps driving to frontiers until none are left,
at which point the map is complete.

The loop (repeated at `exploration_rate` Hz):

1. **Read the map** — `gmapping` publishes a `nav_msgs/OccupancyGrid` on `/map`.
   Each cell is `-1` (unknown), `0` (free) or `100` (occupied).
2. **Detect frontier cells** — a cell is a frontier if it is **free (0)** and has
   at least one **unknown (-1)** neighbour (8-connectivity). This is vectorised
   with numpy by shifting the "unknown" mask in 8 directions.
3. **Cluster frontiers** — adjacent frontier cells are grouped into regions with
   an iterative **flood fill (BFS)**. One physical frontier can be hundreds of cells.
4. **Select the best frontier** — `nearest` (closest to the robot) or `largest`
   (most cells → reveals the most area). See `selection_strategy`.
5. **Navigate** — the centroid of the chosen frontier is sent to `move_base` as a
   `MoveBaseGoal`; the robot plans a path and drives there.
6. **Repeat** until `find_frontiers()` returns nothing → *"MAP COMPLETE"*.

If a goal aborts or times out, it is **blacklisted** for a while so the robot does
not get stuck retrying an unreachable frontier. A frontier also counts as
*explored* (and is skipped) once the robot gets within `goal_reached_tolerance`
of it, so the robot never hovers next to a goal it cannot exactly reach.

### ROS data flow

```
Gazebo ── /scan, /odom ──> gmapping ── /map (+ map->odom TF) ──┐
                                                               v
                                       frontier_explore.py  (this package)
                                                               │ MoveBaseGoal
                                                               v
                              move_base ── /cmd_vel ──> TurtleBot3 wheels
                                                               │
                                            /frontiers (MarkerArray) -> RViz
```

---

## 2. Package layout

```
frontier_explore/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── frontier_explore.yaml        # tunable parameters
├── launch/
│   ├── frontier_explore.launch       # SLAM + move_base + explorer + rviz
│   └── frontier_explore_demo.launch  # also starts the Gazebo world (1 command)
├── rviz/
│   └── frontier_explore.rviz         # Map + LaserScan + /frontiers markers
└── scripts/
    └── frontier_explore.py           # <-- the algorithm
```

---

## 3. Installation & Build

First, setup the turtlebot workspace as instructed in our class powerpoint slides.

```bash
cd ~
mkdir -p turtlebot_ws/src/
cd ~/turtlebot_ws/src/
git clone -b noetic https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
git clone -b noetic https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git
git clone -b noetic https://github.com/ROBOTIS-GIT/turtlebot3.git
cd ~/turtlebot_ws
catkin_make
```

Add following lines into .bashrc file to be able to use this workspace in terminal.
```bash
export TURTLEBOT3_MODEL=burger
source ~/turtlebot_ws/devel/setup.bash
```

Now, copy our ROS package into the turtlebot_ws directory and compile the workspace one more time.

```bash
cp -r /DOWNLOADED_FRONTIER_ROS_PACKAGE_DIR ~/turtlebot_ws/src/
cd ~/turtlebot_ws
catkin_make
source devel/setup.bash
```

---

## 4. Run

Always pick a robot model first (you already use `burger`):

```bash
export TURTLEBOT3_MODEL=burger
```

### Option A — one command (also starts Gazebo)

```bash
roslaunch frontier_explore frontier_explore_demo.launch
```

### Option B — the usual two-terminal workflow

```bash
# Terminal 1: world + robot
roslaunch turtlebot3_gazebo turtlebot3_world.launch

# Terminal 2: SLAM + navigation + frontier explorer + rviz
roslaunch frontier_explore frontier_explore.launch
```

> **Why this works out of the box:** `frontier_explore.launch` also starts
> `robot_state_publisher` (via `turtlebot3_bringup/launch/turtlebot3_remote.launch`).
> `turtlebot3_world.launch` only spawns the model in Gazebo — it does **not**
> publish the `base_footprint -> base_link -> base_scan` TF. Without that TF,
> `gmapping` silently drops every laser scan (`MessageFilter [target=odom]
> Dropped 100.00% of messages`), never builds a `/map`, and the robot appears
> frozen. Starting `robot_state_publisher` here fixes that for both the
> two-terminal and the one-command demo workflows.

> Tip: `turtlebot3_house.launch` makes a much more interesting map than the
> default `turtlebot3_world`.

---

## 5. What to observe

* The **grey map** in RViz grows as the robot moves.
* **Blue spheres** (`/frontiers`) mark every detected frontier region.
* The **green sphere** is the frontier currently selected as the navigation goal.
* The robot drives itself, the blue/green markers jump around, the map fills in,
  and when nothing unknown is reachable any more the terminal prints
  `No frontiers remain -> MAP COMPLETE.`

To save the finished map:

```bash
rosrun map_server map_saver -f ~/my_frontier_map
```

(or set `auto_save: true` in `config/frontier_explore.yaml`).

---

## 6. Parameters (`config/frontier_explore.yaml`)

| Param | Default | Meaning |
|---|---|---|
| `map_topic` | `/map` | Occupancy grid to explore from |
| `minimum_frontier_size` | `10` | Min cells for a frontier to count (filters noise) |
| `selection_strategy` | `nearest` | `nearest` or `largest` |
| `exploration_rate` | `1.0` | Re-decision frequency (Hz) |
| `goal_timeout` | `60.0` | Abandon a goal after this many seconds |
| `goal_reached_tolerance` | `0.5` | Treat a frontier as explored within this distance (m) |
| `stuck_timeout` | `15.0` | Cancel the goal if no progress for this many seconds |
| `stuck_distance` | `0.1` | ...where "progress" means moving at least this far (m) |
| `blacklist_radius` | `0.5` | Skip failed goals within this radius (m) |
| `auto_save` | `false` | Save the map on completion |
| `save_map_path` | `""` | Output prefix for `map_saver` (empty → `~/frontier_map`) |

Try `selection_strategy:=largest` to see a different exploration order.

---

## 7. Troubleshooting

* **Robot does not move / map never appears** — first confirm the laser is in TF
  and gmapping is not dropping scans:
  ```bash
  rosrun tf tf_echo odom base_scan      # must resolve, not "does not exist"
  rosrun tf tf_echo map base_footprint
  ```
  If `base_scan` is missing, `robot_state_publisher` is not running — that is
  the classic cause of a frozen robot. Our launch starts it for you; make sure
  you are using `frontier_explore.launch` (not only `turtlebot3_world.launch` +
  a bare `gmapping` node). A healthy run prints `Registering Scans:Done` and
  `/map` grows (`rostopic echo /map/info`).
* **"Waiting for the move_base action server ..." for ~10 s** — normal on start‑up:
  `move_base` blocks until its global costmap receives the first `/map` from
  gmapping. Give it 10–15 s; do **not** Ctrl‑C.
* **"Waiting for a map on /map"** — gmapping needs a moment; also check that
  Gazebo published `/scan` and `/odom`.
* **Robot gets close to the green goal and then waits there** — the goal is a
  frontier *centroid*, which frequently lands in the costmap's inflated band
  next to a wall/opening. `move_base` uses a tight `xy_goal_tolerance` (5 cm) and
  can never quite reach it, so it would drive/oscillate in place. The explorer
  now treats the frontier as *explored* once the robot is within
  `goal_reached_tolerance` (default 0.5 m), cancels the goal and immediately
  drives to the next frontier. Lower it (e.g. `0.3`) to get closer before
  moving on; raise it for a faster, coarser sweep.
* **Robot spins in place / cannot plan** — the frontier centroid can land on an
  obstacle. Lower `minimum_frontier_size` or raise `inflation_radius` in the
  costmap. Failed goals are blacklisted and skipped automatically, and
  `stuck_timeout` abandons goals that make no progress.
* **Exploration stops early** — the map is considered complete once no frontiers
  remain; that is the intended end condition.
# robot_programlama_ornek
