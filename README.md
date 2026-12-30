# RoboCell Algorithms

Run production target following, Search and Predictive on Python 3.12 or
later. Install [Core](https://github.com/robocell-org/robocell-core) 0.1.1
first, then run `python -m pip install .`. The two policies need only Core
and the standard library. Install `.[perception]` for NumPy and OpenCV
RGB-D processing. A ROS application that provides these libraries itself
can use the base package.

## Choose a policy

```python
from robocell_algorithms.lite import Lite

search = Lite("blue", False)
predictive = Lite("blue", True)
```

Each policy implements `robocell_core.contracts.Policy`. Call `reset()` for
a new trial and feed only delivered `Observation` records to `step`. The
returned `Action` carries a velocity command and diagnostic evidence.
The headless policy rounds capture and delivery seconds to nanoseconds.
It accepts newer matching detections up to 0.5 seconds old. It uses a 1 m
stand-off and expires 16 seconds after the last accepted capture. Reset
after expiry. Use the same observation stream for comparisons.

The headless adapter assumes coincident odometry and map frames. It tries
a straight target path and two right-angle alternatives within a verified
passage. Robot commands use direct steering. Collision protection and
actuation belong to the backend. These decisions do not predict the
physical performance of the ROS workshop or a real robot.

## Configure the headless policy

The second argument also accepts a named strategy, a motion profile and
an optional forecast factory. Run this with just Core and Algorithms.

```python
from robocell_algorithms.following.forecast import Forecast
from robocell_algorithms.lite import Lite, Strategy
from robocell_core import contracts as c
from robocell_core.limits import Limits


def first_segment(path, trail, distance, reachable):
    return Forecast(path[:2], trail, distance, reachable)


limits = Limits(0.22, 0.8, 2.0)
search = Lite("blue", Strategy("Search", limits))
predictive = Lite("blue", Strategy("Predictive", limits, first_segment))
pose = c.Pose(0, 0, 0)
floor = c.Map(c.Grid(c.Point(0, 0), 1, 1, 0.05), (0,))
view = c.Observation(0, pose, floor, c.Samples(()))
for policy in (search, predictive):
    policy.reset()
    print(policy.step(view)()["command"]())
```

The example uses the Lite Recovery-v0 limits in m/s, rad/s and rad/s².
The default profile allows a 1 rad/s scan at 1 rad/s². Ordinary steering
keeps the existing 0.22 m/s and 0.8 rad/s caps or tighter profile limits.
Predictive budgets acceleration, cruising and braking before the original
loss deadline. A turn needs measured yaw progress. Reaching the nominal
duration cannot establish a full revolution.

## Compose with other sensors and planners

- `following.search_session.Session` takes a Core `Searching` implementation
  such as `following.search.Search(timeout_ns)`. Enable a request, remember
  timestamped odometry sightings and call `advance` on each decision tick.
  Use `mapped=True` for Search with a viewpoint callback. Use
  `mapped="predictive"` to receive the same track for predictive recovery.
- `following.route.Route(cells, width, resolution, cell).resolve(trail, robot)`
  selects Predictive candidate cells and an allowed region for an observed
  grid. Supply a validated row-major grid, the world-to-cell conversion
  and a trail and robot position in grid cells. Coordinate transforms,
  sensor validation and path execution remain with each adapter.
- `following.recovery.Recovery(loss).update(plans, track, snapshot, timing)`
  accepts a Core `Plans` implementation for cancellable target paths. The
  snapshot carries occupancy, odometry-to-map and base transforms, and the
  chosen route. Supply a different route estimate there. Check ownership
  and capture deadlines before using a result. Retain the returned loss
  state until release. A new sighting or expiry ends the current episode.
- Pass `Recovery(loss, factory)` to change the forecasting model. The factory
  receives the validated path, observed trail, stand-off distance and
  reachability predicate. It returns a Core `Forecasting` object.
  The default is `following.forecast.Forecast`. The Predictive strategy
  calls the chosen factory for both the current decision and the next
  tick. Supply a stateless factory. The model's `predict` method receives
  the estimated motion, requested time in nanoseconds and current robot
  position. Return an empty tuple when the forecast is unsupported.
  Exhausted paths do not earn further prediction credit.
- Positions and distances are metres, angles are radians and velocities use
  seconds. Production tracking uses capture nanoseconds. Retain map and
  frame corrections at the adapter boundary. The braking footprint and
  RGB-D calibration in `detection.survey` target the original Waffle Pi.

## Verification

Run the following checks after installing Core in a fresh environment.

```sh
python -m pip install '.[dev,perception]'
python -m pytest
ruff check .
ruff format --check .
mypy --strict src tests
python -m pytest --eo -o required_plugins=pytest-eo==0.7.0 -o python_files= -q --tb=short
python -m build
```

## Source provenance

The implementations, protocols and characterization tests come from
[Sim at cf34c64](https://github.com/robocell-org/robocell-sim/tree/cf34c64e539e5fe407fe1735e0603d92ac1a093c/src/robocell_sim).
The source paths were `robot/implementations/{following,detection}`,
`robot/interfaces`, `lite.py`, `ros/implementations/latest.py`,
`ros/implementations/pose/unreachable.py` and `test/`. Imports now use
Core and this package. The projection tests use local geometry in place
of ROS messages. Recovery and Continuation accept a replacement forecast.
See [LICENSE](LICENSE) for the original Apache License 2.0.
