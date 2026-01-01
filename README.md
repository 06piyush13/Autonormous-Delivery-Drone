# Quad Mission & Simple Quadcopter

[![Build Status](https://img.shields.io/badge/build-unknown-lightgrey)](https://example.com)
[![License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

A compact repository containing ROS packages and launch files for quadcopter missions and a simple quadcopter stack. It provides simulation-ready missions, example launch configurations, and utilities to build and test using `colcon`.

**Repository Layout**
- `src/quad_mission/`: mission planning and mission scripts
- `src/simple_quadcopter/`: lightweight quadcopter nodes, drivers, and launch files
- `build/`, `install/`, `log/`: standard workspace outputs (ignored in source)

**Key Features**
- Small, focused ROS packages for learning and prototyping quadcopter missions
- Example launch files for quickly spinning up simulation or hardware nodes
- `colcon`-based build and test workflow

**Requirements**
- OS: Linux recommended (Ubuntu 20.04 / 22.04) for ROS tooling. Windows users may use WSL2.
- ROS 2 (Foxy/Galactic/Humble) — match your distro to package APIs
- Python 3.8+ (for supporting scripts)
- `colcon` build tool

**Quick Start**

1. Clone the repository into a ROS 2 workspace (if you haven't already):

```bash
# from your workspace root
git clone <repo-url> src/your-repo-name
```

2. Install dependencies (example command — adjust for your ROS distro):

```bash
# Ubuntu + ROS 2
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

3. Build the workspace with `colcon`:

```bash
colcon build --symlink-install
```

4. Source the workspace and run an example launch (replace `distro` with your shell script if needed):

```bash
source install/setup.bash
# Example launch — replace package and launch file names with ones present in this repo
ros2 launch simple_quadcopter gazebo_launch.py
```

5. Run tests:

```bash
colcon test
colcon test-result --verbose
```

**Development notes**
- Keep `--symlink-install` during development for faster edit/run cycles.
- Follow ROS 2 package layout conventions: keep nodes under `src/` and add `package.xml` / `CMakeLists.txt` for each package.
- Use `ros2 topic echo`, `ros2 service call`, and `ros2 node info` to inspect runtime state.

**Examples & Recipes**
- Launch simulation: source install and run a gazebo launch included in `simple_quadcopter`.
- Run a mission script: `ros2 run quad_mission mission_runner --params-file path/to/params.yaml`

**Contributing**
- Issues: open issues for bugs or feature requests, label them appropriately.
- PRs: fork → feature branch → open pull request. Keep changes small and focused.
- Coding style: follow ROS 2 Python and C++ style guides. Include unit tests when adding functionality.

**License**
This project is distributed under the MIT License. See the `LICENSE` file for details.

**Maintainers & Contact**
- Project: Quad Mission / Simple Quadcopter
- Maintainer: (add name and contact email here)

---

If you'd like, I can add a short example params file, a simple diagram, or CI badges wired to your repo. Tell me which you'd prefer next.

