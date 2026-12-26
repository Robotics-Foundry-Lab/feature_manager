# Feature Manager

Monitors the robot's feature containers (navigation, motor_control, rplidar, ...) and starts,
stops and restarts them, with selectable options, from a web UI and over ROS topics.

* **Web UI:** `http://<robot-ip>:8080`, with one card per container showing state, uptime, CPU/RAM,
  restarts, the options it runs with, and a live log tail.
* **ROS:** status as JSON on `/feature_manager/status`; commands on `/feature_manager/cmd`, e.g.
  `ros2 topic pub --once /feature_manager/cmd std_msgs/String "data: 'start navigation USE_NVBLOX=false'"`
* **Boot:** features with `autostart: true` are started once per boot of the robot.
* **Navigation goals:** in the 3D Map tab, press *Set goal*, then press on the goal and drag towards
  the heading (mouse or one finger; two fingers still zoom/pan). The feature manager sends it to Nav2
  as `NavigateToPose` action on `/navigate_to_pose` and shows distance/ETA; *Stop* cancels all Nav2
  goals. Without `ros-humble-nav2-msgs` in the image the goal goes to `/goal_pose` without progress.
* **Robot model:** the 3D Map shows the robot as
  [`web/models/roberta.stl`](src/feature_manager/web/models/roberta.stl) (2.6 MB, in base_link),
  made from the 159 MB CAD export with
  [`tools/compress_robot_model.py`](src/feature_manager/tools/compress_robot_model.py). After a CAD
  change, export it again as colored binary STL and rerun the script.
* **Trajectories:** in the 3D Map tab, press *Trajectory*, tap the map to add waypoints, drag one to
  move it, and tap waypoint 1 (or tick *Closed loop*) to close the loop; a closed loop can *Repeat
  until stopped*. *Drive* sends the robot to waypoint 1 and then through all others without
  stopping (Nav2 `NavigateThroughPoses`, always the next few waypoints, see
  [`trajectory.py`](src/feature_manager/feature_manager/trajectory.py)). Named trajectories are
  stored on the robot in `.state/trajectories.json`. Their coordinates belong to the current map:
  after *Reset 2D map* they point somewhere else.
* **Detection:** the Detection tab shows the annotated image of Object Detection live (MJPEG from
  `/nanoowl_processed_image/compressed` or `/yolov8_processed_image/compressed`, only while the tab
  is open, ~1 MB/s). With Detector *nanoowl* it has a text field for the query: it is sent on
  `/nanoowl/query`, the node confirms it on `/nanoowl/active_query`, and the feature manager sends
  it again whenever NanoOWL restarts (which otherwise falls back to `NANOOWL_QUERY`). See
  [`detection.py`](src/feature_manager/feature_manager/detection.py).

* **Terminal:** the Terminal tab opens bash shells in the browser (xterm.js): on the Jetson itself, in
  the feature manager container (user `ros`, in the workspace, with the docker CLI) or, via *Shell*
  on a card, `docker exec` into a running feature container. The Jetson shell is a login as the
  owner of the workspace folder (`labor`; `sudo` asks for the password): a short-lived helper
  container `fm-host-shell-*` (the feature manager's image, `--privileged --pid=host`) enters the
  host with `nsenter` and is removed when the shell ends. Shells keep running when the tab is closed and can
  be reopened from any browser until they exit or are ended there; at most 8 at once, and one nobody
  opened for a day is closed. Output streams over SSE, keystrokes are JSON POSTs, see
  [`terminal.py`](src/feature_manager/feature_manager/terminal.py). **Anyone who can reach port 8080
  gets this shell, and with the docker socket that means root on the robot.** Only run it on a
  trusted network, or turn it off with `--no-terminal` in `entrypoint.sh`.

* **Maps:** in the 3D Map tab, *Maps* saves the current 2D map of slam_toolbox under a name and
  loads a stored one later. Loading finds the robot on the stored map by matching the current lidar
  scan against the whole map ([`localize.py`](src/feature_manager/feature_manager/localize.py),
  about 1 s), then hands the map and that pose to slam_toolbox, which keeps mapping from there.
  If the match is not clear (a second place fits almost as well, or the robot is outside the
  map), nothing is loaded: the map's picture opens with the best guess, and you confirm it or
  place the robot by pressing where it stands and dragging towards where it faces. *Move robot*
  does the same after a load. Maps are stored in `navigation/maps/` as slam_toolbox pose graph
  (`.posegraph`, `.data`) plus a map_server image (`.png`, `.yaml`), see
  [`maps.py`](src/feature_manager/feature_manager/maps.py). Loading stops a running goal; goals
  and trajectories are in the coordinates of the map that is loaded.
* **3D Scans:** the 3D point clouds (NVBLOX dots coloured from the photos) that a PC with an NVIDIA
  GPU builds from the recordings of *Environment Recording*, see
  [`env_reconstruction/README.md`](../env_reconstruction/README.md). The tab lists them and shows
  a model ([`web/scans/points.js`](src/feature_manager/web/scans/points.js): round dots with
  Eye-Dome Lighting): orbit, fly with W A S D, top view, replay the camera path (also as the real photos), build the
  model up as the robot saw it, colour by photo, height, distance from the viewer or part, dot size, hide above / below a height, measure
  distances (also along waypoints) and areas, cut it open with a box, screenshot, download the PLY. The
  recordings are managed on the PC (`./envrec.sh gui`), the tab gives the commands to set it up. If the PC also analysed the scan (`scene.json` and
  `points.bin` of the model), it shows the objects found with 3D boxes
  ([`insight.js`](src/feature_manager/web/scans/insight.js)), or without the dots as example 3D models
  of their kind ([`furniture.js`](src/feature_manager/web/scans/furniture.js)). The
  floor plan ([`plan.js`](src/feature_manager/web/scans/plan.js)) is computed in the browser from a slice of the
  dots. Objects of one kind are
  folded into one row of the list. A selected object shows up to three photos it was found
  in (`photo_*.jpg`), and *Min. confidence* hides the objects the detector was less sure of. The PC talks to
  `/api/reconstruction` ([`reconstruction.py`](src/feature_manager/feature_manager/reconstruction.py)):
  it downloads the recording and the pipeline itself (`pipeline.tar.gz`) and uploads the model.
  The tab uses three.js r180, scoped to `web/scans/` in the import map; the 3D Map
  stays on r160.
* **Camera tilt:** the *Robot Model (TF)* card shows the camera angle in use; *Set from camera IMU*
  measures it again while the robot stands still on level ground. The `camera_tilt` node of the
  transformations container does the work (it also measures once after its start, as soon as
  Navigation runs the camera); see
  [`camera_tilt.py`](../transformations/src/roberta/roberta/camera_tilt.py). Without the web UI:
  `ros2 topic pub --once /camera_tilt/measure std_msgs/msg/Empty`, result on `/camera_tilt/status`.
* **Switch off:** the power button at the top right shuts down the Jetson after a confirmation
  (`POST /api/power/off`). Like the Jetson shell it uses a short-lived privileged helper container,
  which asks the host's systemd to power off, see
  [`power.py`](src/feature_manager/feature_manager/power.py). A running navigation goal is canceled
  first. Switching on again is only possible at the robot.

Start it with `cd .devcontainer && docker compose up -d --build`. The container rebuilds the package on
every start and reads the config and web UI from the source tree, so edits only need
`docker restart feature_manager`.

## Adding a feature or an option

All features are listed in [`src/feature_manager/config/features.yml`](src/feature_manager/config/features.yml).
An option is an environment variable that is passed to `docker compose up`. For a new option:

1. Forward it in the feature's `docker-compose.yml`: `USE_FOO: ${USE_FOO:-true}`
2. Hand it to the launch file in the feature's `entrypoint.sh`: `use_foo:="${USE_FOO}"`
3. Describe it under the feature's `options:` in `features.yml` (type `bool` or `choice`).

---

# VSCode ROS2 Workspace Template

This template will get you set up using ROS2 with VSCode as your IDE.

See [how I develop with vscode and ros2](https://www.allisonthackston.com/articles/vscode_docker_ros2.html) for a more in-depth look on how to use this workspace.

## Features

### Style

ROS2-approved formatters are included in the IDE.  

* **c++** uncrustify; config from `ament_uncrustify`
* **python** autopep8; vscode settings consistent with the [style guide](https://docs.ros.org/en/humble/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html)

### Tasks

There are many pre-defined tasks, see [`.vscode/tasks.json`](.vscode/tasks.json) for a complete listing.  Feel free to adjust them to suit your needs.  

Take a look at [how I develop using tasks](https://www.allisonthackston.com/articles/vscode_tasks.html) for an idea on how I use tasks in my development.

### Debugging

This template sets up debugging for python files, gdb for cpp programs and ROS launch files.  See [`.vscode/launch.json`](.vscode/launch.json) for configuration details.

### Continuous Integration

The template also comes with basic continuous integration set up. See [`.github/workflows/ros.yaml`](/.github/workflows/ros.yaml).

To remove a linter just delete it's name from this line:

```yaml
      matrix:
          linter: [cppcheck, cpplint, uncrustify, lint_cmake, xmllint, flake8, pep257]
```

## How to use this template

### Prerequisites

You should already have Docker and VSCode with the remote containers plugin installed on your system.

* [docker](https://docs.docker.com/engine/install/)
* [vscode](https://code.visualstudio.com/)
* [vscode remote containers plugin](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers)

### Get the template

Click on "use this template"

![template_use](https://user-images.githubusercontent.com/6098197/91331899-43f23b80-e780-11ea-92c8-b4665ce126f1.png)

### Create your repository

On the next dialog, name the repository you would like to start and decide if you want all of the branches, or just the latest LTS: humble.

![template_new](https://user-images.githubusercontent.com/6098197/91332035-713ee980-e780-11ea-81d3-13b170f568b0.png)

Github will then create a new repository with the contents of this one in your account.  It grabs the latest changes as "initial commit".

### Clone your repo

Now you can clone your repo as normal

![template_download](https://user-images.githubusercontent.com/6098197/91332342-e4e0f680-e780-11ea-9525-49b0afa0e4bb.png)

### Open it in vscode

Now that you've cloned your repo onto your computer, you can open it in VSCode (File->Open Folder). 

When you open it for the first time, you should see a little popup that asks you if you would like to open it in a container.  Say yes!

![template_vscode](https://user-images.githubusercontent.com/6098197/91332551-36898100-e781-11ea-9080-729964373719.png)

If you don't see the pop-up, click on the little green square in the bottom left corner, which should bring up the container dialog

![template_vscode_bottom](https://user-images.githubusercontent.com/6098197/91332638-5d47b780-e781-11ea-9fb6-4d134dbfc464.png)

In the dialog, select "Remote Containers: Reopen in container"

VSCode will build the dockerfile inside of `.devcontainer` for you.  If you open a terminal inside VSCode (Terminal->New Terminal), you should see that your username has been changed to `ros`, and the bottom left green corner should say "Dev Container"

![template_container](https://user-images.githubusercontent.com/6098197/91332895-adbf1500-e781-11ea-8afc-7a22a5340d4a.png)

### Update the template with your code

1. Specify the repositories you want to include in your workspace in `src/ros2.repos` or delete `src/ros2.repos` and develop directly within the workspace.
2. If you are using a `ros2.repos` file, import the contents `Terminal->Run Task..->import from workspace file`
3. Install dependencies `Terminal->Run Task..->install dependencies`
4. (optional) Adjust scripts to your liking.  These scripts are used both within tasks and CI.
   * `setup.sh` The setup commands for your code.  Default to import workspace and install dependencies.
   * `build.sh` The build commands for your code.  Default to `--merge-install` and `--symlink-install`
   * `test.sh` The test commands for your code.
5. Develop!


## FAQ

### WSL2

#### The gui doesn't show up

This is likely because the DISPLAY environment variable is not getting set properly.

1. Find out what your DISPLAY variable should be

      In your WSL2 Ubuntu instance

      ```
      echo $DISPLAY
      ```

2. Copy that value into the `.devcontainer/devcontainer.json` file

      ```jsonc
      	"containerEnv": {
		      "DISPLAY": ":0",
         }
      ```

#### I want to use vGPU

If you want to access the vGPU through WSL2, you'll need to add additional components to the `.devcontainer/devcontainer.json` file in accordance to [these directions](https://github.com/microsoft/wslg/blob/main/samples/container/Containers.md)

```jsonc
	"runArgs": [
		"--network=host",
		"--cap-add=SYS_PTRACE",
		"--security-opt=seccomp:unconfined",
		"--security-opt=apparmor:unconfined",
		"--volume=/tmp/.X11-unix:/tmp/.X11-unix",
		"--volume=/mnt/wslg:/mnt/wslg",
		"--volume=/usr/lib/wsl:/usr/lib/wsl",
		"--device=/dev/dxg",
      		"--gpus=all"
	],
	"containerEnv": {
		"DISPLAY": "${localEnv:DISPLAY}", // Needed for GUI try ":0" for windows
		"WAYLAND_DISPLAY": "${localEnv:WAYLAND_DISPLAY}",
		"XDG_RUNTIME_DIR": "${localEnv:XDG_RUNTIME_DIR}",
		"PULSE_SERVER": "${localEnv:PULSE_SERVER}",
		"LD_LIBRARY_PATH": "/usr/lib/wsl/lib",
		"LIBGL_ALWAYS_SOFTWARE": "1" // Needed for software rendering of opengl
	},
```

### Repos are not showing up in VS Code source control

This is likely because vscode doesn't necessarily know about other repositories unless you've added them directly. 

```
File->Add Folder To Workspace
```

![Screenshot-26](https://github.com/athackst/vscode_ros2_workspace/assets/6098197/d8711320-2c16-463b-9d67-5bd9314acc7f)


Or you've added them as a git submodule.

![Screenshot-27](https://github.com/athackst/vscode_ros2_workspace/assets/6098197/8ebc9aac-9d70-4b53-aa52-9b5b108dc935)

To add all of the repos in your *.repos file, run the script

```bash
python3 .devcontainer/repos_to_submodules.py
```

or run the task titled `add submodules from .repos`
