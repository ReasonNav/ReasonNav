#  Human-like Navigation in a World Built for Humans 

[Website](https://reasonnav.github.io/) | [Paper](https://reasonnav.github.io/assets/paper.pdf) | [ArXiv]()

Bhargav Chandaka*, Gloria X. Wang*, Haozhe Chen, Henry Che, Albert J. Zhai, Shenlong Wang

University of Illinois Urbana-Champaign

CoRL 2025

## Hardware Requirements
- Nvidia GPU (Tested on 4070 and 4090)
- For robot hardware, look at our [hardware design doc]().

## Setup
> Our system uses ROS 2, which requires Linux either natively or through WSL 2.

### 🐳 Docker Setup
We use two docker containers: one for the [ROS 2 workspace](#ros-2-workspace) and the other for [Isaac Sim](#isaac-sim-4.5.0)

#### ROS 2 Workspace
- `make docker`: to build the docker container specified by `Dockerfile`
- `make`: to enter docker and builds packages under `src/` using `colcon build --symlink-install` so changes won't require rebuilding
- `make dev`: to enter docker **without** `colcon build`
- `make exit`: to close the container

#### Isaac Sim 4.5.0
- install [nvidia-container-toolkit](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/install_container.html#container-setup)
- `make isaacsim`: to start the Isaac Sim docker
- download Isaac Sim Streaming Client from the [release page](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/download.html#isaac-sim-latest-release)
- make the streaming client an executable `chmod +x isaacsim-webrtc-streaming-client-1.0.6-linux-x64.AppImage`
- launch the streaming client `./isaacsim-webrtc-streaming-client-1.0.6-linux-x64.AppImage`

### 🔑 API Keys
We use the OpenAI API key for VLM calls to GPT-4.1 and Bing Search API key for web search.

Add both keys in a `.env` file under `src/mm_dev/config/` with the format:
```bash
OPENAI_API_KEY=<your_key_here>
BING_API_KEY=<your_key_here>
```

### 🦉 NanoOWL Detector
Build the NanoOWL model (only need to do this once).
```bash
make docker
mkdir data
python3 -m nanoowl.build_image_encoder_engine data/owl_image_encoder_patch32.engine
```

## Usage

### ROS 2 Launch Nodes
Our system runs on ROS 2, and the launch commands are provided below. Run them in the order listed.

- Navigation and perception
  - For real: `ros2 launch mm_bringup nav_3d.launch.py`
  - For Isaac Sim: `ros2 launch mm_bringup nav_isaacsim_3d.launch.py`
- NPC chat (for **simulation only**): `ros2 launch gennav_sim_control npc_chat.launch.py`
- ReasonNav: `ros2 launch mm_dev vlm_nav.launch.py`

### Run Simulation
To run Isaac Sim:
- start the Isaac Sim docker in one terminal and launch the streaming client in another
- in the docker container, run `sh start_isaacsim_docker.sh`
- in the streaming client GUI, press `CONNECT`. if the screen is blank, go to `View -> Reload`. you may have to wait for a couple of seconds and reload
- in the navigation bar, go to `GenNav -> GenNav`. this will open up our extension
- scroll to `Scene Controls` and press `LOAD`. you may have to reload a couple times
- press `RESET`
- under `Run Scenario`, press `RUN`
- now you can run the ROS 2 commands

### Troubleshooting
- If running simulation, make sure you press `RUN` before launching any ROS 2 nodes. 
- Also ensure that you are restarting all ROS 2 nodes after reseting simulation, otherwise you may run into `Lookup would require extrapolation into the past` errors.
- for `target_frame does not exist`, restart the nodes and wait until the lidar scans show up in RViz before running `vlm_nav`.

Reach out with any other questions or feedback!


## Citation
Please cite our paper if you find this repo useful:
```bibtex
@inproceedings{chandaka2025reasonnav,
    author={Chandaka, Bhargav and Wang, Gloria and Chen, Haozhe and Che, Henry and Zhai, Albert and Wang, Shenlong},
    title={Human-like Navigation in a World Built for Humans}, 
    booktitle={Conference on Robot Learning},
    year={2025}
}
```