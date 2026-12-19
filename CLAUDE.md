# CLAUDE.md

## What this is

ElC-OIS (IROS 2023, Deng et al.): open-world instance segmentation of LiDAR scans
(SemanticKITTI). A close-set panoptic network (DS-Net or Panoptic-PolarNet, *not* in this repo;
their predictions are read from `closeset_PS_labels/`) removes background and gives raw known
instances. The rest of the non-background points are grouped into unknown instances by
**ellipsoidal clustering** (ElC): region growing whose neighbourhood is an ellipsoid with a
fixed radial axis `rho/2` and azimuth/elevation axes that grow with range (`theta`, `phi`
in degrees). Raw known instances are then **refined** by diffuse searching (0.5 m radius
search over neighbouring known instances, at most `--max_diffusing_times` merges) and
re-clustered by ElC.

## Layout

- `ois_framework.py` - whole pipeline. Inputs: `--dataset_dir <kitti>/sequences` (velodyne
  `.bin`), `closeset_PS_labels/<DS-net|Panoptic-PolarNet>/<seq>/predictions/*.label` relative to
  the working directory. Output: `output/sequences/<seq>/predictions/*.label` (SemanticKITTI
  format: semantic in low 16 bits, instance in high 16 bits). `--target_set val` = seq 08,
  `test` = 11-21. ElC parameters are hard-coded: `(rho, theta, phi) = (2.0, 2.0, 7.5)`.
- `pc_cluster/ellipsoidal_clustering/main.cpp` - ElC in C++ (PCL KdTree, Boost.Graph connected
  components to merge touching region IDs), exposed with pybind11 as module
  `ellipsoidalClustering`. Returns a fixed 64x2048 int matrix; point `i` is at
  `[i // 2048][i % 2048]` (so at most 131072 points per call; 0 = unlabelled).
- `installation.sh` - upstream install (apt, builds PCL 1.11.1 from source, clones pybind11).

## Build (outside Docker)

```
git clone https://github.com/pybind/pybind11 pc_cluster/ellipsoidal_clustering/third_party/pybind11
cmake -S pc_cluster/ellipsoidal_clustering -B pc_cluster/ellipsoidal_clustering/build -DCMAKE_BUILD_TYPE=Release
cmake --build pc_cluster/ellipsoidal_clustering/build -j3
pip3 install numpy tqdm open3d
```
The build dir is imported as a namespace package (`from pc_cluster.ellipsoidal_clustering.build import ...`).

## Docker

- `Dockerfile` - Ubuntu 20.04, apt PCL 1.10 (instead of the 1.11.1 source build), pybind11
  v2.10.4, open3d 0.17.0; CPU only; runs as non-root user `elc`.
- `docker/demo/run_demo.sh` (default CMD) - fetches 10 SemanticKITTI seq-08 scans + GT labels
  (`fetch_semantickitti.py`, HTTP range reads from an ungated Hugging Face mirror, cached in
  `$DATA_DIR`), turns GT into a DS-Net-format "oracle" close-set input
  (`make_oracle_labels.py`), runs `ois_framework.py --use_refinement`, then `evaluate.py`
  checks the outputs and scores ElC alone on the GT thing instances. Prints `[demo] RESULT: PASS|FAIL`.

```
docker build -t osrr/nubot-nudt__elc-ois:demo .
mkdir -p data && docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/data:/data" osrr/nubot-nudt__elc-ois:demo
```

## Caveats

- The authors' close-set predictions (OneDrive/Baidu) could not be downloaded anonymously,
  so the demo does not reproduce the benchmark numbers (which come from the hidden test set
  on CodaLab anyway).
- `main.cpp` compares PCL `radiusSearch` distances (squared) with `min_axis` (not squared).
