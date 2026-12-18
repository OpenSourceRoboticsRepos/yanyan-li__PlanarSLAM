# CLAUDE.md

## What this is

PlanarSLAM (Li, Yunus, Brasch, Navab, Tombari, "RGB-D SLAM with Structural Regularities", ICRA 2021; also called
ManhattanSLAM): RGB-D SLAM for structured (Manhattan-world) indoor scenes, built on ORB-SLAM2. Points (ORB), lines
(LSD + LBD from opencv_contrib `line_descriptor`) and planes (PEAC-style plane extraction on the depth map) are
extracted per frame; rotation is estimated drift-free against the Manhattan frame and decoupled from translation,
then refined jointly with point/line/plane (plus parallel/perpendicular plane) constraints in g2o. A PCL-based
mesh viewer triangulates planar regions (Shewchuk's `triangle`) into an instance-wise planar mesh.

## Layout

- `src/`, `include/` - ORB-SLAM2-derived system (`System`, `Tracking`, `LocalMapping`, `LoopClosing`, `Optimizer`, ...)
  plus `LSDextractor`/`LSDmatcher`/`MapLine` (lines), `PlaneExtractor`/`PlaneMatcher`/`MapPlane` (planes),
  `MeshViewer`/`Mesh.h` (PCL mesh), `include/peac` (plane extraction), `Config` (plane parameters from the YAML).
- `g2oAddition/` - extra g2o edges/vertices for lines and planes.
- `Thirdparty/DBoW2`, `Thirdparty/g2o` (modified ORB-SLAM2 copies), `Thirdparty/triangle`.
- `Examples/RGB-D/main.cc` -> `Planar_SLAM` (TUM-style associations file; viewer always on); settings
  `TUM1/2/3.yaml`, `ICL.yaml`, `TAMU.yaml`. Writes `CameraTrajectory.txt`, `KeyFrameTrajectory.txt`, `MeshMap.ply`
  to the current directory; the mesh viewer also saves `mesh/%06d.png` screenshots if `./mesh` exists.
- `Vocabulary/ORBvoc.txt.tar.gz`. Note: the repo tracks build artefacts (`Thirdparty/*/build`, `*/lib`, a prebuilt
  `Examples/RGB-D/Planar_SLAM`); `.dockerignore` excludes them so the image builds from source.

## Build / run (upstream)

Ubuntu 16.04/18.04, OpenCV 3.x with contrib, Eigen3, Pangolin, PCL >= 1.7.

```bash
./build.sh   # DBoW2, g2o, untar vocabulary, PlanarSLAM (make -j)
./Examples/RGB-D/Planar_SLAM Vocabulary/ORBvoc.txt Examples/RGB-D/TUM3.yaml SEQ_DIR SEQ_DIR/associations.txt
```

## Docker (replication)

- `Dockerfile` (`ubuntu:18.04`): apt OpenCV 3.2 + `libopencv-contrib-dev`, PCL 1.8, VTK 6, Eigen 3.3, Boost, GLEW,
  Xvfb/Mesa; Pangolin v0.5 from source; then the `build.sh` steps with `make -j3` and `-march=native` stripped
  (in the image copy only) for a portable binary. Non-root user `slam`. CPU only.
- `docker/run_demo.sh` (default CMD): downloads TUM RGB-D `rgbd_dataset_freiburg3_${SEQUENCE}` (default
  `structure_texture_far`, as in the README; ~0.5 GB) into `$DATA_DIR` (/data) if missing, associates RGB/depth
  (`docker/associate.py`), runs `Planar_SLAM` under `xvfb-run` (Pangolin and PCL viewers need a display) in
  `$OUTPUT_DIR` (/out, else a temp dir), then computes ATE RMSE against `groundtruth.txt`
  (`docker/evaluate_ate.py`, rigid alignment as in TUM `evaluate_ate.py`) and prints `[demo] RESULT: PASS|FAIL`
  (PASS: >= 90% of frames have poses and ATE RMSE <= `ATE_MAX`, default 0.10 m). Env: `SEQUENCE`, `SETTINGS`,
  `MAX_FRAMES`, `ATE_MAX`, `DATA_DIR`, `OUTPUT_DIR`.

```bash
docker build --progress=plain -t osrr/yanyan-li__planarslam:demo .
mkdir -p data out
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v "$PWD/data:/data" -v "$PWD/out:/out" osrr/yanyan-li__planarslam:demo
# paper Table I sequence (snot-far, reported 0.022 m):
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e SEQUENCE=structure_notexture_far \
  -v "$PWD/data:/data" -v "$PWD/out:/out" osrr/yanyan-li__planarslam:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/yanyan-li__planarslam:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/yanyan-li__planarslam:demo osrr/yanyan-li__planarslam:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
