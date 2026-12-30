# RoboCell Algorithms

Run production target following, Search and Predictive on Python 3.12 or
later. Install [Core](https://github.com/robocell-org/robocell-core) 0.1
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

## Compose with other sensors and planners

- `following.search_session.Session` takes a Core `Searching` implementation
  such as `following.search.Search(timeout_ns)`. Enable a request, remember
  timestamped odometry sightings and call `advance` on each decision tick.
  Use `mapped=True` for Search with a viewpoint callback. Use
  `mapped="predictive"` to receive the same track for predictive recovery.
- `following.recovery.Recovery(loss).update(plans, track, snapshot, timing)`
  accepts a Core `Plans` implementation for cancellable target paths. The
  snapshot carries occupancy, odometry-to-map and base transforms, and the
  chosen route. Supply a different route estimate there. Check ownership
  and capture deadlines before using a result. Retain the returned loss
  state until release. A new sighting or expiry ends the current episode.
- Pass `Recovery(loss, factory)` to change the forecasting model. The factory
  receives the validated path, observed trail, stand-off distance and
  reachability predicate. It returns a Core `Forecasting` object.
  The default is `following.forecast.Forecast`. This injection applies to
  the recovery decision. The supplied `Lite` policy uses the default model
  for both that decision and the separate next-tick diagnostic projection.
  Missing predictions stay empty. Exhausted paths do not earn further
  prediction credit.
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
