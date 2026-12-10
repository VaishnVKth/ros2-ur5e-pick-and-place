# ROS 2 Lyrical — UR5e / TwoGrip TG-200 Pick-and-Place

A compact, containerized ROS 2 Python assessment implementation. It has three main ROS nodes: a simulated vision publisher, a dynamic IODD/MQTT gripper bridge, and a pick-and-place orchestrator. A lightweight joint-state digital twin publishes interpolated six-axis UR5e joint states; `robot_state_publisher` turns those states into TF.

> **Simulation scope:** this is a self-contained software-in-the-loop demo. The arm model is a minimal UR5e-named URDF with a joint-state simulator; it is not the manufacturer's full CAD/URDF, a collision-checked MoveIt plan, or a Gazebo physics model. This keeps the assessment runnable in one container without downloading robot meshes or vendor drivers. The ROS topics and adapter boundary are explicit so a Gazebo/MoveIt or UR driver can replace the joint-state simulator.

## Requirements

- Docker Engine with Linux containers.
- ROS 2 **Lyrical Luth** is the target distribution. Lyrical was released on 22 May 2026 and targets Ubuntu 26.04 as its Tier-1 Ubuntu platform. The Docker image is `ros:lyrical-ros-base`.
- No host ROS installation or physical robot is required.

## Build and run (one command)

From this directory:

```bash
docker build -t robotics-app . && docker run --rm --name tg200-demo robotics-app
```

The container starts Mosquitto, `robot_state_publisher`, and all three ROS nodes. The demo publishes a candidate pose every two seconds. Detections below 0.70 confidence are ignored. A successful cycle logs the states `Home`, `Pre-Grasp`, `Grasp`, `Close`, `Lift`, `Place`, `Open`, `Retreat`, and `Cycle complete`.

Stop with **Ctrl+C**. The entrypoint traps termination signals, sends SIGINT to ROS processes, terminates Mosquitto, and waits for child processes.

## Architecture

```text
vision_publisher_node
  ├─ /vision/object_pose   (geometry_msgs/PoseStamped, camera_link)
  ├─ /vision/confidence    (std_msgs/Float32)
  ├─ /vision/valid         (std_msgs/Bool)
  └─ TF: base_link -> camera_link
              |
              v
pick_place_node  <---- MQTT ---->  gripper_iodd_node  <----> Mosquitto
  ├─ TF transforms camera pose to base_link
  ├─ filters confidence and reach
  ├─ publishes /ur5e/joint_states
  └─ publishes /pick_place/state

robot_state_publisher consumes /ur5e/joint_states and publishes robot TF.
```

## IODD parsing and signal mapping

`config/TwoGrip-TG200-IODD1.1.xml` is parsed at node startup by `robotics_app/iodd.py`. The parser reads `ExternalTextCollection` labels, `ProcessDataIn` / `ProcessDataOut` bit offsets, parameter indexes, access rights, defaults, and datatype bit lengths. The code does not hardcode the TG-200 bit offsets or parameter indexes in its mapping logic.

The supplied file defines:

| IODD label | Direction | XML mapping |
|---|---|---|
| Part Gripped | ProcessDataIn | bit offset 0 |
| Gripper Fully Open | ProcessDataIn | bit offset 1 |
| Gripper Fully Closed | ProcessDataIn | bit offset 2 |
| Command: Close Gripper | ProcessDataOut | bit offset 0 |
| Command: Open Gripper | ProcessDataOut | bit offset 1 |
| Gripping Force (%) | Acyclic parameter | index 64, `rw`, default 50, UIntegerT 8-bit |
| Total Grip Cycles | Acyclic parameter | index 65, `ro`, UIntegerT 32-bit |

## MQTT topic contract

Broker: `localhost:1883` inside the container. Payloads are UTF-8 JSON.

| Topic | Direction | Payload / purpose |
|---|---|---|
| `tg200/commands/process_data_out` | Orchestrator → bridge | `{"Command: Close Gripper":true,"Command: Open Gripper":false}`; alternatively `{"raw":1}` for IODD-encoded output byte |
| `tg200/status/process_data_in` | Bridge → subscribers | Retained status: `raw`, decoded `bits`, state, and current parameter values |
| `tg200/commands/ack` | Bridge → subscribers | Accepted/rejected command acknowledgement |
| `tg200/parameters/write` | Client → bridge | `{"name":"Gripping Force (%)","value":60}` |
| `tg200/parameters/read` | Bridge → subscribers | Live parameter index, label, current value and access right; emitted periodically |
| `tg200/parameters/read/{index}` | Bridge → subscribers | Retained latest value for each parameter, using its IODD-derived index |
| `tg200/parameters/ack` | Bridge → client | Parameter write acknowledgement |
| `tg200/sim/part_present` | Simulator/orchestrator → bridge | `{"present":true}`; simulation-only grasp fixture signal |
| `tg200/errors` | Bridge → subscribers | Rejected request reason |

Example manual parameter update from another shell (while the container is running):

```bash
docker exec tg200-demo mosquitto_pub -h localhost -t tg200/parameters/write -m '{"name":"Gripping Force (%)","value":60}'
docker exec tg200-demo mosquitto_sub -h localhost -t 'tg200/#' -v
```

Trying to write `Total Grip Cycles` is rejected because its IODD access right is `ro`. A close+open request in the same command is rejected. Motion is not marked open/closed until the configurable travel delay elapses (default 0.8 s). `Part Gripped` is only true when closed and the simulation fixture reports a part present.

## Failure handling and test hooks

- Confidence filter: `confidence_threshold` defaults to `0.70`.
- Reach filter: transformed base-frame distance must be at most `max_reach` (default `1.15 m`).
- TF lookup failure: candidate is skipped, with a warning.
- Conflicting close/open bits: rejected with a negative acknowledgement.
- Actuator settling: state remains `moving` during the travel delay.
- Missed grasp: no lift/place occurs; the orchestrator reopens and retries once.
- To demonstrate a deterministic first-attempt missed grasp, run `docker run --rm -e MISS_FIRST_GRASP=true robotics-app`. The second attempt receives the simulated part.

Run the pure Python IODD unit tests without ROS:

```bash
PYTHONPATH=. python3 -m unittest discover -s tests -v
```

Expected: four tests pass, covering XML-derived bit mappings, parameter access/defaults, conflicting commands, and byte encode/decode. For an integration check, run the container and observe `/pick_place/state`, `/ur5e/joint_states`, and `tg200/status/process_data_in`.

## Repository layout

```text
config/TwoGrip-TG200-IODD1.1.xml   # supplied device description
config/ur5e_minimal.urdf           # compact joint model for the software-in-loop demo
robotics_app/iodd.py               # namespace-aware dynamic IODD reader
robotics_app/gripper_node.py       # MQTT + simulated TG-200 actuator
robotics_app/vision_node.py        # camera-frame detections + static TF
robotics_app/pick_place_node.py    # filtering, TF, cycle, retry, joint-state simulator
Dockerfile / entrypoint.sh         # one-container startup and clean shutdown
```

## GitHub submission

Create a **public** empty GitHub repository, then from this folder run:

```bash
git init
git add .
git commit -m "Implement ROS 2 Lyrical TG-200 pick-and-place demo"
git branch -M main
git remote add origin https://github.com/<YOUR-USERNAME>/<YOUR-REPO>.git
git push -u origin main
./scripts/record_git_history.sh git_push_history.txt
git add git_push_history.txt && git commit -m "Record repository commit and push history"
git push
```

Replace the URL placeholders with your own repository URL. The history script records actual local commits and configured push remotes; it does not fabricate push events. Submit the public repository URL to Eduplus / the assessment email.

## Additional files and reason

- `config/ur5e_minimal.urdf`: minimal six-joint robot description required for publishing a coherent robot TF tree without pulling in large mesh assets.
- `package.xml`, `setup.py`, `resource/robotics_app`: standard ROS 2 `ament_python` package metadata and entry points.
- `Dockerfile`, `entrypoint.sh`: reproducible one-command container startup and process cleanup.
- `tests/test_iodd.py`: focused tests for dynamic IODD interpretation and safety rules.
- `scripts/record_git_history.sh`: records real Git commit/remote history for the submission requirement.
