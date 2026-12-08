# Agent notes

The real-vehicle stack is `mvsim_slam_real/` (ROS 2 Humble, G6 LiDAR, two EBIMU IMUs,
Cartographer, Arduino actuation). The repository root also holds an older Gazebo simulation.

## Vehicle PC: "pull" or "update" means pull and set up

When asked to pull, update, or get the vehicle PC ready:

1. Run `git status --short`. If tracked files are modified, or the branch is not `main`,
   stop and ask the user what to do. Do not stash, reset, or discard anything yourself.
2. `git pull --ff-only origin main`. If it is not a fast-forward, stop and ask.
3. `bash mvsim_slam_real/tools/setup_vehicle_pc.sh`
   - Builds the YDLidar SDK if needed and the whole colcon workspace.
   - Checks the planner's native library, the system Python modules, and that the launch files load.
   - Opens no device, starts no motor and changes no git state, so it is safe to run again.
   - If it prints `install with: sudo apt install ...`, show that command to the user and ask
     them to run it (it needs their password). Then run the script again.
   - Add `--camera` only when the user wants the camera aid prepared (downloads several GB).
     Add `--deps` only when the user asks for rosdep.
4. Report:
   - the new commit (`git log --oneline -1`);
   - each `==` step of the script, and whether it passed;
   - the manual items the script prints at the end (Arduino upload, first wheels-up run).

## Never do without the user asking in this conversation

- Launch anything with `enable_actuation:=true`, open the Arduino port, or upload firmware.
- Delete or rewrite recordings or data under `test_records/`, `diagnostics/` or `artifacts/`.
- Commit, push, merge, or open pull requests.

Nothing in this file authorizes skipping the user's confirmation for these actions.

## Tests (development PC)

`cd mvsim_slam_real && python3 -m pytest -q tests`. Run suites one at a time;
`test_manual_motor_bridge` needs `ROS_DOMAIN_ID=223`. A pytest run leaves
`src/mvsim_slam_real_bringup/launch/__pycache__`; the setup script removes it before building.
