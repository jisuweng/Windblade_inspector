# Rotor skeleton benchmark

## Directory layout

```text
rotor_skeleton_experiment/
├── scripts/                 # Offline benchmark, live node and GT generator
├── config/                  # RViz configuration
├── data/                    # Bag and CAD centerline reference
├── results/
│   ├── baseline/            # Results before algorithm optimization
│   ├── optimized_intermediate/
│   ├── optimized_final/     # 60-degree reference results
│   ├── angle_30/            # 30-degree bag results
│   ├── online_windows/      # 24 window-sensitivity runs and per-update logs
│   ├── online_analysis/     # Selected configs, task metrics and plots
│   └── robustness/          # 366 single-variable robustness runs
├── docs/comparison.md       # Chinese experiment report
└── README.md
```

`rotor_skeleton_benchmark.py` performs an offline, repeatable comparison of
M1--M5 on a ROS1 bag. It reads `/wtb/cloud_without_tower`, interpolates the
recorded rotor TF, transforms every scan into `wind_generator_rotor_link`, and
then accumulates and processes temporal windows.

## Quick check

From the workspace root:

```bash
source /opt/ros/noetic/setup.bash
python3 rotor_skeleton_experiment/scripts/rotor_skeleton_benchmark.py \
  rotor_skeleton_experiment/data/rotor_skeleton_test_60.bag \
  --start 25 --duration 6 --window 5 --methods all \
  --output rotor_skeleton_experiment/results/smoke
```

The first roughly 20 seconds of this particular bag contain no points on
`/wtb/cloud_without_tower`, which is why the smoke test begins at 25 seconds.

## Live RViz comparison

### Best online profile

The deployment profile selected by the window-sensitivity experiment is:

```text
M1: 1.0 s window, 0.1 s update attempt
M4: 1.0 s window, 0.1 s update attempt
M5: 0.5 s window, 0.1 s update attempt
```

Run the 60-degree bag with one command:

```bash
./rotor_skeleton_experiment/run_best_live_demo.sh
```

Run the 30-degree bag starting near its useful rotor interval:

```bash
./rotor_skeleton_experiment/run_best_live_demo.sh \
  rotor_skeleton_experiment/data/rotor_skeleton_test_30.bag 65
```

Each panel shows `SEARCHING`, `CANDIDATE`, or `CONFIRMED`, confidence,
topology, extraction/cycle time, deadline status, completed updates and dropped
update attempts. The best profile deliberately displays real overload rather
than queueing stale results: if a full three-method cycle exceeds 100 ms, the
next timer attempt is counted as dropped.

The rotor cloud is rotated upright into the RViz XZ plane for display only;
algorithm coordinates and metrics remain in `wind_generator_rotor_link`. Use
`--no-display-upright` when starting the Python node manually to restore the
original orientation.

### Manual startup

Open four terminals from the workspace root. Terminal 1:

```bash
source /opt/ros/noetic/setup.bash
roscore
```

Terminal 2:

```bash
source /opt/ros/noetic/setup.bash
rosparam set use_sim_time true
python3 rotor_skeleton_experiment/scripts/rotor_skeleton_live.py --window 5 --rate 2
```

Terminal 3:

```bash
source /opt/ros/noetic/setup.bash
rviz -d rotor_skeleton_experiment/config/rotor_skeleton_live.rviz
```

Terminal 4:

```bash
source /opt/ros/noetic/setup.bash
rosbag play --clock --start 20 \
  rotor_skeleton_experiment/data/rotor_skeleton_test_60.bag
```

The panels are ordered M1 through M5. Gray points are the phase-aligned input;
colored lines are skeletons. Each label reports processing time, endpoints,
branch points and cycles. Use `--rate 1` if the machine cannot sustain all five
methods at 2 Hz, or `--methods M1,M4,M5` to display a subset.

### M4 standalone flight test

For the simulator, start the existing mapping and turbine simulation first,
then run the selected M4 deployment configuration from the workspace root:

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
python3 rotor_skeleton_experiment/scripts/m4_online_test.py
```

Open the project RViz configuration in another terminal:

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rviz -d src/wtb_pointcloud_mapping/rviz/wtb_inspection.rviz
```

The M4 node uses the fixed selected parameters: 1.0 s accumulation window,
0.1 s update period, 0.20 m voxel and 0.60 m short-branch pruning threshold.
The `M4 Rotor Skeleton Online` display is enabled in RViz and subscribes to
`/wtb/rotor_m4/markers`. Cyan lines are the skeleton, red is the hub, yellow
arrows are the three branch directions, and the floating label shows the
candidate/confirmation state and online processing time.

Machine-readable outputs are:

- `/wtb/rotor_m4/candidate` (`std_msgs/Bool`)
- `/wtb/rotor_m4/confirmed` (`std_msgs/Bool`)
- `/wtb/rotor_m4/hub` (`geometry_msgs/PointStamped`)
- `/wtb/rotor_m4/status` (`std_msgs/String`, JSON)

The defaults expect `/wtb/cloud_without_tower`, `map`, and
`wind_generator_rotor_link`. Override only the simulation interface when it is
different, for example `--cloud-topic /another/cloud` or
`--rotor-frame another_rotor_link`; the M4 deployment parameters remain fixed.

Run the complete bag:

```bash
source /opt/ros/noetic/setup.bash
python3 rotor_skeleton_experiment/scripts/rotor_skeleton_benchmark.py \
  rotor_skeleton_experiment/data/rotor_skeleton_test_60.bag \
  --window 5 --stride 5 --voxel 0.20 \
  --output rotor_skeleton_experiment/results/latest
```

Outputs include one PLY skeleton per method/window, a projected PNG preview,
`metrics.csv`, and `run_config.json`. The PLY contains vertices and graph edges
and can be opened in CloudCompare or MeshLab.

## Ground truth

Pass an `Nx3` CSV/TXT containing samples of the CAD centerlines in the
`wind_generator_rotor_link` frame:

```bash
python3 rotor_skeleton_experiment/scripts/generate_rotor_ground_truth.py \
  src/fans_model/wind_generator_description/meshes/link1_pitched_90.STL \
  --output rotor_skeleton_experiment/data/rotor_ground_truth.csv

python3 rotor_skeleton_experiment/scripts/rotor_skeleton_benchmark.py \
  rotor_skeleton_experiment/data/rotor_skeleton_test_60.bag \
  --reference rotor_skeleton_experiment/data/rotor_ground_truth.csv \
  --output rotor_skeleton_experiment/results/latest
```

The generator reads binary or ASCII STL without requiring `trimesh`. It finds
the three dominant blade directions and computes the mean CAD surface position
in radial slices. Inspect the generated centerlines once before treating them
as publication ground truth; a manually curated CAD centerline remains the
strongest reference.

This adds bidirectional mean distance, Chamfer distance, HD95, precision and
recall to the CSV. Without ground truth, topology, length, time and graph-size
metrics are still produced.

## Method definitions

- M1: rotor-plane projection, binary closing and Zhang--Suen thinning.
- M2: 3-D occupied-voxel distance ridge followed by topology-preserving tree construction.
- M3: TEASAR-style farthest geodesic path extraction on an occupied-voxel graph.
- M4: radial layers, DBSCAN components and centroid connection.
- M5: iterative point-cloud Laplacian contraction, clustering and graph construction.

The implementations deliberately share preprocessing and graph pruning. They
use only NumPy, SciPy, scikit-learn, NetworkX and Matplotlib available in the
current workspace; no Open3D or scikit-image installation is required.

## Important controls

- Keep `--voxel`, `--window`, input topic and selected time windows identical
  when comparing methods.
- Tune parameters on separate windows before reporting test results.
- M1 uses a planar-rotor prior; state this when comparing it with general 3-D
  methods.
- The recorded TF is evaluated at scan timestamp. Point-level motion distortion
  cannot be removed because the stored PointCloud2 has no per-point time field.
