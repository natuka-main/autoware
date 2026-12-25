#!/usr/bin/env bash
set -euo pipefail

session=autoware
container=autoware-dev

# Create four panes for the container shell and three additional shells.
tmux new-session -d -s "$session" -n docker
for _ in 1 2 3; do
  tmux split-window -t "$session:docker"
  tmux select-layout -t "$session:docker" tiled >/dev/null
done
mapfile -t panes < <(tmux list-panes -t "$session:docker" -F '#{pane_id}')

docker_command=$(cat <<'COMMAND'
xhost +local:docker && docker run --rm -it --name autoware-dev \
  --net host --privileged --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e NVIDIA_VISIBLE_DEVICES=all \
  -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
  -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$HOME/autoware_data/maps:/home/aw/autoware_data/maps" \
  -v "$HOME/autoware_data/ml_models:/home/aw/autoware_data/ml_models" \
  -v "$HOME/autoware:/home/aw/autoware" \
  --mount "type=bind,src=$HOME/autoware/config/overrides/map_based_prediction.param.yaml,dst=/opt/autoware/autoware_perception_config/share/autoware_perception_config/config/object_recognition/prediction/map_based_prediction.param.yaml,readonly" \
  -w /home/aw/autoware --runtime=nvidia \
  ghcr.io/autowarefoundation/autoware:universe-devel-cuda-jazzy-2.1.0 \
  bash -c 'source /opt/autoware/setup.bash && exec bash'
COMMAND
)

simulation_command=$(cat <<'COMMAND'
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  vehicle_model:=sample_vehicle \
  sensor_model:=sample_sensor_kit
COMMAND
)

additional_shell_command=$(cat <<COMMAND
sleep 5
until [ "\$(docker inspect -f '{{.State.Running}}' $container 2>/dev/null)" = true ]; do
  sleep 1
done
docker exec -it $container bash -c 'source /opt/autoware/setup.bash && source /home/aw/autoware/install/setup.bash && exec bash'
COMMAND
)

# Start the container, then type the simulation command without pressing Enter.
tmux send-keys -t "${panes[0]}" -l "$docker_command"
tmux send-keys -t "${panes[0]}" Enter
tmux send-keys -t "${panes[0]}" -l "$simulation_command"

# Each additional pane waits for the container and opens a workspace shell.
for pane in "${panes[@]:1}"; do
  tmux send-keys -t "$pane" -l "$additional_shell_command"
  tmux send-keys -t "$pane" Enter
done

# Focus the container pane and enter the session.
tmux select-pane -t "${panes[0]}"
if [[ -n ${TMUX:-} ]]; then
  tmux switch-client -t "$session"
else
  tmux attach-session -t "$session"
fi
