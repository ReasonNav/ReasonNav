.PHONY : default dev build_docker docker clean_docker run build clean exit
# add id for each ubuntu account (distinguish between uid/gid)
CONTAINER_NAME?=humble_haozhe
ROS_DATA?=./data
# DEVICE?=jetson
DEVICE?=pc
# DOCKER_BUILDKIT?=1
export CONTAINER_NAME
export ROS_DATA
# export DOCKER_BUILDKIT
export DEVICE

# Get the UID and GID of the user, make sure the persimssion to volume
UID := $(shell id -u)
GID := $(shell id -g)

# Outside the container
default:build_docker
	@docker compose run --rm ros2_$(DEVICE) tmuxinator start -p ./docker_settings/.tmuxinator.yaml

dev:
	@docker compose run --rm ros2_$(DEVICE) tmuxinator start -p ./docker_settings/.tmuxinator.yaml

build_docker:
	@docker compose run --rm ros2_$(DEVICE)  colcon build --symlink-install

docker:
	docker buildx build --target $(DEVICE)_base -t mm_system/humble:$(CONTAINER_NAME) . \
	--build-arg UID=$(UID) --build-arg GID=$(GID)

clean_docker:
	@docker compose run --rm ros2_$(DEVICE)  rm -r build install log

run:
	@docker compose run --rm ros2_$(DEVICE)
isaacsim:
	docker run --name isaac-sim --entrypoint bash -it --runtime=nvidia --gpus all -e "ACCEPT_EULA=Y" --rm --network=host \
    	-e "PRIVACY_CONSENT=Y" \
		-e "ROS_DOMAIN_ID=45"\
		-v ~/docker/isaac-sim/cache/kit:/isaac-sim/kit/cache:rw \
		-v ~/docker/isaac-sim/cache/ov:/root/.cache/ov:rw \
		-v ~/docker/isaac-sim/cache/pip:/root/.cache/pip:rw \
		-v ~/docker/isaac-sim/cache/glcache:/root/.cache/nvidia/GLCache:rw \
		-v ~/docker/isaac-sim/cache/computecache:/root/.nv/ComputeCache:rw \
		-v ~/docker/isaac-sim/logs:/root/.nvidia-omniverse/logs:rw \
		-v ~/docker/isaac-sim/data:/root/.local/share/ov/data:rw \
		-v ~/docker/isaac-sim/documents:/root/Documents:rw \
		-v ./src/simulation/isaacsim_env:/root/Documents/isaacsim_env:rw \
		-v ./src/simulation/isaacsim_env/start_isaacsim_docker.sh:/isaac-sim/start_isaacsim_docker.sh:rw \
		nvcr.io/nvidia/isaac-sim:4.5.0
isaacsim_privileged:
	docker run --name isaac-sim --privileged --entrypoint bash -it --runtime=nvidia --gpus all -e "ACCEPT_EULA=Y" --rm --network=host \
		-e "PRIVACY_CONSENT=Y" \
		-v ~/docker/isaac-sim/cache/kit:/isaac-sim/kit/cache:rw \
		-v ~/docker/isaac-sim/cache/ov:/root/.cache/ov:rw \
		-v ~/docker/isaac-sim/cache/pip:/root/.cache/pip:rw \
		-v ~/docker/isaac-sim/cache/glcache:/root/.cache/nvidia/GLCache:rw \
		-v ~/docker/isaac-sim/cache/computecache:/root/.nv/ComputeCache:rw \
		-v ~/docker/isaac-sim/logs:/root/.nvidia-omniverse/logs:rw \
		-v ~/docker/isaac-sim/data:/root/.local/share/ov/data:rw \
		-v ~/docker/isaac-sim/documents:/root/Documents:rw \
		-v ./src/simulation/isaacsim_env:/root/Documents/isaacsim_env:rw \
		-v ./src/simulation/isaacsim_env/start_isaacsim_docker.sh:/isaac-sim/start_isaacsim_docker.sh:rw \
		nvcr.io/nvidia/isaac-sim:4.5.0
# Inside the container
build:
	colcon build --symlink-install
	bash ./install/setup.bash
clean:
	rm -r build/ install/ log/
exit:
	tmux kill-server
nav:
	ros2 launch mm_bringup nav_isaacsim.launch.py
vlm:
	ros2 launch mm_dev vlm_nav.launch.py
teleop:
	ros2 launch gennav_sim_control teleop.launch.py