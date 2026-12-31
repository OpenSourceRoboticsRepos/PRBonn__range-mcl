# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What it is

Code of "Range Image-based LiDAR Localization for Autonomous Vehicles" (Chen et al., ICRA 2021). A particle filter
localises a car (x, y, yaw) in a triangular mesh map: for each particle OpenGL renders the range image the LiDAR
would see, and the mean absolute difference to the real range image gives the weight. Python only, plus an optional
C++ library (pybind11) for fast normals when building maps. No ROS, no neural network.

## Run (upstream)

```bash
cd src
python3 main_range_mcl.py [config.yml]   # default ../config/localization.yml, needs a display
python3 evaluate.py [config.yml]         # the README calls it evaluation.py
python3 build_mesh_map.py                # mesh map from scans and poses; stops if the mesh file exists
```

Data: `data/07` (scans, `poses.txt`, `calib.txt`) and `data/mesh_kitti_07.ply`, links in the README.

## Architecture (`src/`)

- `main_range_mcl.py`: loop over the scans: motion model, weights, resampling; writes `particles` (frames x N x 4) to an npz.
- `map_module.py`: cuts the mesh into 100 m tiles in one vertex buffer; one mean height per tile.
  Tiles are cropped to 5 m above and below the first pose (`crop_mesh_with_bbox`, `z_level=5`): on hilly drives
  (KITTI 05: 8 m) parts of the map disappear and the filter diverges.
- `map_renderer/`: OpenGL wrapper (`glow.py`), shaders, renderer for one particle and for 50 instances at once.
- `sensor_model.py`: range image difference -> weight; the filter is "converged" when all particles are in one tile,
  then only 100 particles are kept (constant in the code, `num_reduced` in the config is not read).
- `motion_model.py`: odometry commands are the ground-truth motion plus noise.
- `initialization.py`, `utils.py`: both set the NumPy seed 0 when imported.

## Docker

`Dockerfile` (Ubuntu 20.04, Python 3.8, versions of `requirements.txt`) and `docker/`, upstream files unchanged:

- `egl_window.py`: EGL context instead of the hidden GLFW window, so no display is needed. NVIDIA, or Mesa software (about 6 s per scan).
- `run_mcl.py`: runs `main_range_mcl.py` with a chosen seed, start frame, particle count, map.
- `evaluate_independent.py`: location and yaw RMSE with its own code, and dead reckoning for comparison.
- `build_map.py`: runs `build_mesh_map.py` without the viewer.
- `run_demo.py`, `fetch_data.sh`: default command; fetches the data and ends with `[demo] RESULT: PASS|FAIL`.

```bash
docker build -t range-mcl:demo .
mkdir -p range_mcl_data && chmod 777 range_mcl_data
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -v "$PWD/range_mcl_data:/data" range-mcl:demo
```
