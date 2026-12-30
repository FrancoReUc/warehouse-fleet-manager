# Warehouse fleet manager (VDA 5050)

A master control that runs a fleet of simulated AGVs with VDA 5050 style messages: order assignment,
routing on one-way aisles, node reservation with a released base and a planned horizon, and handling
of closed aisles and vehicle failures.

![mixed fleet](docs/mixed.gif)

Three AGVs and a Unitree G1 humanoid under the same master. **[Interactive simulation in the browser](https://francoreuc.github.io/fleet/)**

## Run
    python3 -m fleet.sim --robots 4 --close-at 15 --fail-at 45
    python3 -m unittest

## Over MQTT, one process per vehicle
    pip install -r requirements.txt
    docker run -d --rm --name wfm-broker -p 127.0.0.1:1883:1883 eclipse-mosquitto:2 mosquitto -c /mosquitto-no-auth.conf
    PYTHONPATH=. python3 scripts/demo_mqtt.py               # kills one vehicle at 45 s
    PYTHONPATH=. python3 scripts/demo_mqtt.py --kill-at 0   # no failure

The killed process is detected through its MQTT last will. One run of each: 20/20 delivered without the failure,
19/20 with it (600 s limit).

## Mixed fleet: AGVs and a humanoid
A Unitree G1 takes the same VDA 5050 orders as the AGVs. It walks in MuJoCo with NVIDIA's SONIC controller
(pretrained, not trained here), through `fleet/humanoid.py`.

    MUJOCO_GL=egl PYTHONPATH=. python scripts/run_mixed.py --seed 0 --gif docs/mixed.gif

It needs the [humanoid-tote-carry-ros2](https://github.com/FrancoReUc/humanoid-tote-carry-ros2) checkout with the
SONIC models (`HUMANOID_REPO`) and that project's Python environment.

Five seeds, 3 AGVs and the G1, 12 transports: all delivered in every run, the G1 doing 2 or 3 of them, with no
falls and no contact with the racks.

Not modelled: the AGVs have no physics, so a collision between them and the robot would not be simulated, and
picking and placing are timed waits (the tote stays in the robot's arms and is drawn faded when "empty").

## Results
500 random task sequences per case, 4 AGVs, 20 transports, 600 s limit (`scripts/stress.py`).

| Case | Runs without a stuck transport | Median delivered | Minimum delivered |
|---|---|---|---|
| Normal | 500/500 | 20 | 20 |
| One aisle closed | 500/500 | 20 | 20 |
| One vehicle dies | 500/500 | 19 | 8 |
| Aisle closed and vehicle dies | 500/500 | 19 | 7 |

A transport does not count as stuck if its tote is on the dead vehicle or if that vehicle blocks its pick or drop
station: those wait for a repair, which these runs do not include.

`scripts/fuzz.py` closes and opens aisles and kills and repairs vehicles at random for 300 s, then repairs
everything. In 1500 runs every transport was delivered, every vehicle always stood on a node reserved for it, and
no two vehicles came within 1 m of each other.

## What went wrong on the way
- Vehicles waiting for each other in a ring. The master now refuses a reservation that would close one.
- Vehicles switching forever between two blocked routes. After three tries one steps aside and stays there a while.
- A dead vehicle whose route crossed its own node twice: the master released the node it was standing on, and two
  vehicles collided. The fuzz test found it; the reservation check above now guards against it.

## Browser demo
`scripts/build_web.sh OUTPUT_DIR` collects a static page that runs this Python code with Pyodide.

## Limits
- Vehicles are point masses at constant speed: no dynamics, localisation or obstacle sensing.
- Messages are a subset of VDA 5050 2.1.0. Those sent are checked against the official JSON schemas (`schemas/`,
  MIT, from github.com/VDA5050/VDA5050). Passing the schemas is not conformance with the whole guideline.
- After a failure a vehicle may be ordered against the aisle direction. A real site would need an operator.

## License
MIT. The files in `schemas/` are from the VDA 5050 project, under their own MIT license (`schemas/LICENSE.txt`).
