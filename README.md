# AEB Test Bench

[![tests](https://github.com/smitsidapara/aeb-test-bench/actions/workflows/tests.yml/badge.svg)](https://github.com/smitsidapara/aeb-test-bench/actions/workflows/tests.yml)

When does an automatic emergency braking (AEB) system avoid a crash, and when does it fail? This project simulates rear-end scenarios, tests a braking function on them automatically, and measures what real camera errors do to it.

It is the follow-up to [monocular-adas-perception](https://github.com/smitsidapara/monocular-adas-perception), which measured how well a single camera judges distance and time-to-collision (TTC). Those measured errors are replayed here.

![Crash rate by speed for a perfect sensor, perfect distances through the filter, and real camera errors](docs/crash_rate.png)

## Results

- **With a perfect sensor, 20% of the collision cases still end in a crash. With real camera errors it is 43%** (95% interval 38-49%), and the mean impact speed rises from 3.0 to 13.4 km/h.
- **Much of that comes from the filter, not from the camera.** Perfect distances sent through the same Kalman filter already give 40%. When the car ahead brakes, the filter notices the closing speed too late: at 50 km/h, braking starts 0.3 s later, and that is enough to crash.
- **Camera errors do most harm where the filter copes.** Behind a standing car at 60 km/h, the filter alone avoids the crash, but with the camera 42% of the runs crash.
- **False alarms rise from 20% to 32%** of the normal-driving and lane-change cases. Even when simply following a car at 30 km/h, 25% of the tracks cause emergency braking. That would be unacceptable in a real car.

| Braking at TTC < 1.5 s | Crash rate | Mean impact speed (0 if avoided) | False alarms |
|---|---|---|---|
| Perfect sensor | 20.0% | 3.0 km/h | 20.4% |
| Perfect distance, through the filter | 40.0% | 10.0 km/h | 20.4% |
| Real camera errors | 43.4% (38.5-48.7%) | 13.4 km/h (11.4-15.7) | 31.9% (25.5-38.4%) |
| Same errors in random order | 36.6% (34.1-39.3%) | 10.5 km/h (9.7-11.6) | 34.6% (29.1-40.6%) |

20 collision cases and 49 cases without danger, each run with 72 real camera tracks. In brackets: 95% confidence intervals.

**Fewer crashes with the camera at 70-80 km/h is luck, not skill.** The perfect sensor always brakes slightly too late there. Camera errors sometimes trigger the brake too early, which happens to help. In 15.7% of the collision runs the camera brakes before a true TTC of 2.5 s, and in 7.6% it never brakes.

**The last row shows why real sequences matter.** Errors in neighbouring frames are related. With the same errors in random order, the filter averages more of them away and the crash rate looks better than it is.

### Two ways to decide when to brake

| Perfect sensor | Crashes | False alarms | Weak at |
|---|---|---|---|
| TTC < 1.5 s | 4 of 20 | 10 of 49 | high closing speed: stopping distance grows with v², this distance only with v |
| Required deceleration > 5 m/s² | 12 of 20 | 4 of 49 | low closing speed, because it ignores the brake delay; and a car ahead that brakes |

Both values and the rule for choosing were [written down before the first run](docs/decisions.md). TTC has fewer crashes, so it is used everywhere else. It also has a second advantage: if a camera reads all distances too far by the same factor, TTC does not change, but required deceleration does.

The threshold trades crashes for false alarms:

![Crashes against false alarms for different thresholds of both triggers](docs/threshold_tradeoff.png)

In this set, 1.7 s would avoid all crashes with 15 of 49 false alarms. The threshold was not changed after seeing this.

### Where the limits are

![Outcome by speed and starting distance on a dry and a wet road](docs/limits.png)

To the left of the vertical edge, the crash is avoided if the car ahead is seen early enough. To the right, 1.5 s is not enough to stop, however early it is seen. On a wet road this edge moves from about 70 to 40 km/h, because the system does not know that the road is wet. Above the dashed line and right of the edge, earlier braking would have avoided the crash. The ragged edge at 70 km/h comes from the 0.1 s sensor cycle.

### False alarms

![False alarms by how late the driver changes lane](docs/false_alarms.png)

The driver approaches a slower car and changes lane at the last moment. The perfect sensor only reacts to very late lane changes. The camera also brakes for drivers who change lane in good time.

## Scenarios

Modelled on the car-to-car rear tests in Euro NCAP's *Crash Avoidance: Frontal Collisions* protocol v1.0, simplified to a straight road with full overlap. This is not an official test, and the results are not a rating.

| Case | Car ahead | Our speed |
|---|---|---|
| CCRs | standing still | 10-80 km/h |
| CCRm | 20 km/h, constant | 30-80 km/h |
| CCRb | same speed, 1 s ahead, then brakes at 4 m/s² | 30-80 km/h |
| Follow | same speed, 1.5 s ahead; any braking is a false alarm | 30-130 km/h |
| Lane change | 20-80 km/h, constant; the driver changes lane at TTC 1-3 s; any braking is a false alarm | 50-130 km/h |

## How it works

1. **Simulation:** 100 Hz, with a new measurement every 0.1 s. The brake has a delay, a limited build-up and a maximum.
2. **Camera errors:** the true distance is multiplied by the camera / LiDAR ratio of a real KITTI track, frame by frame in its real order. Frames where the camera missed the car give no measurement.
3. **Filter:** the Kalman filter from Project 1 turns noisy distances into distance and closing speed. It bridges gaps of up to 0.5 s.
4. **Trigger:** rates the danger as none, warn or brake. The closing speed must be clearly above zero.
5. **State machine:** idle → warning → braking → released. Once braking starts, it holds until the gap opens, the car stands still, or the target has been gone for 0.5 s.
6. **Statistics:** one track counts as one independent sample. Wilson intervals for single points, and a bootstrap over whole tracks for averages.

The state machine also exists in [C++17](cpp/brake_state_machine.hpp), connected with pybind11. Tests check that it makes the same decisions as the Python version, for random inputs and in every scenario.

## Limitations

- **Errors from normal driving.** The KITTI tracks include parked cars and hardly any emergencies. Errors in real braking situations may differ.
- **Few and similar drives.** The 72 tracks come from four drives on one day, 43 of them from one drive. Crash rates by drive range from 38% to 59%, so the intervals, which treat tracks as independent, are probably too narrow.
- **Long tracks only.** At least 3 s of tracking is needed. Cars that the camera tracks badly are left out, which probably flatters the camera.
- **Errors don't depend on the simulated distance.** A track's errors are replayed at whatever distance the scenario has.
- **CCRs and CCRm are not independent.** With the same closing speed, both give the same result, because only relative motion matters here.
- **False alarm rates are not rates on the road.** The lane-change cases are an assumed grid, not data about real drivers.
- **No driver, no steering, and lane changes are known at once.** A real system would also look at steering and pedals, and would brake less often by mistake.
- **Assumed brake values.** 9 m/s² maximum (5 on a wet road), 0.2 s delay and 30 m/s³ build-up are typical assumptions, not measurements.

## Setup (Python 3.12)

Windows PowerShell:

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python -m pip install -r requirements.txt
.\.venv\Scripts\python cpp/build.py          # optional: C++ state machine, no Visual Studio needed
.\.venv\Scripts\python -m pytest
```

Ubuntu, without sudo ([uv](https://docs.astral.sh/uv/) installs Python 3.12 in the home folder):

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
source ~/.local/bin/env
uv venv --python 3.12 --seed .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python cpp/build.py                # optional: C++ state machine
.venv/bin/python -m pytest
```

## Run

On Ubuntu, use `.venv/bin/python` instead of `.\.venv\Scripts\python`.

```powershell
.\.venv\Scripts\python run_scenarios.py      # both triggers, perfect sensor
.\.venv\Scripts\python sweep.py              # limits and thresholds
.\.venv\Scripts\python run_camera.py         # real camera errors, about 30 s
```

`run_camera.py` needs `outputs/tracks_*.csv` from Project 1 in `data/`. The tests and the other scripts run without it. The tests, including checks that the system has not become worse, are set up to run on every push.

## Related projects

- [lidar-object-detection](https://github.com/smitsidapara/lidar-object-detection): finds objects in LiDAR scans with C++17 and ROS 2
- [monocular-adas-perception](https://github.com/smitsidapara/monocular-adas-perception): distance and time-to-collision from a single camera
- [drive-video-search](https://github.com/smitsidapara/drive-video-search): finds moments in driving video by text, distance and time-to-collision

## Credits

The camera errors are derived from the [KITTI Vision Benchmark Suite](https://www.cvlibs.net/datasets/kitti/) (Geiger et al., 2013), CC BY-NC-SA 3.0.

## License

The code is under the [MIT License](LICENSE). Results derived from KITTI stay under the KITTI license above.
