# Design decisions

Written before any braking function was run on the scenarios. Later changes are listed at the bottom.

## Thresholds

Dead time of the car: 0.2 s brake delay + 0.15 s (half of the 0.3 s build-up to 9 m/s²) + up to 0.1 s until the next measurement = **0.45 s**.
To stop for a standing car we need `v * 0.45 + v² / (2 * 9)` metres, so the TTC needed is `0.45 + v / 18`.

| Parameter | Value | Why |
|---|---|---|
| Brake at TTC | 1.5 s | Enough up to a closing speed of about 68 km/h. Covering 80 km/h would need 1.7 s, but every extra tenth means more braking while the driver could still steer away. |
| Brake at required deceleration | 5 m/s² | Assumed to be above normal driver braking, and below the 9 m/s² the car can do. Both triggers fire at the same moment at 54 km/h closing speed, so the comparison is fair. |
| Warn at | TTC 2.5 s / 3 m/s² | One second before braking, as time for the driver to react. Equal at 54 km/h again. |
| Minimum closing speed | 1 m/s and 2 standard deviations | Taken unchanged from Project 1. |
| Release | gap opens at 1 m/s, or we stand still | Not at 0 m/s, because noise around zero would switch the brake on and off. |
| Filter runs without a measurement | up to 0.5 s | Bridges short detection gaps. After that the track is dropped and starts again. |
| Braking is held without a target | up to 0.5 s | A short gap must not cancel an emergency stop, but we must not brake for long for a car that is gone. |
| No target, not braking | do nothing | Never start emergency braking for something that is not seen. |

**Which trigger is better:** the one with fewer crashes in the 20 collision scenarios. If equal, the one with fewer false alarms in the lane-change cases.

## Predictions

- TTC is too late at **high** closing speed: stopping distance grows with v², the TTC distance only with v. Expected crash: CCRs 80, with CCRs 70 on the edge.
- Required deceleration is too late at **low** speed, because the formula ignores the dead time. Setting `v² / (2d) = 5` against the distance needed gives crashes below about 36 km/h closing speed.
- Required deceleration brakes very early at high speed, so it should give more false alarms there.
- If the camera reads all distances too far by a factor k, distance and closing speed both grow by k. TTC does not change. Required deceleration becomes k²/k = k times larger, so the car brakes **earlier**, although the car ahead seems further away.

## Camera errors

- Vehicles only (car, truck, bus). The error is the ratio camera / LiDAR, replayed frame by frame in its real order.
- Frame missing from the track: the camera did not see the car, so there is no measurement.
- Camera distance present but no LiDAR reference: the error is unknown, not missing. Gaps up to 5 frames are interpolated. At longer gaps the track is split and the longest part is used.
- At least 30 frames (3 s). A scenario starts at TTC 4 s and brakes at 1.5 s, so the decision falls in the first 25 frames and always uses real, unrepeated data. Longer runs play the sequence backwards and forwards.
- Every scenario is run once with every track. One track is one independent sample, so confidence intervals count tracks, not frames or runs.

## Changes made after seeing results

No threshold, scenario or rule was changed. What turned out differently than expected:

- **False alarms of required deceleration:** the prediction could not be tested. The lane-change cases only reach 50 km/h closing speed, and this trigger brakes earlier than TTC only above 54 km/h. In these cases it gives fewer false alarms, not more.
- **Braking earlier can cause a crash:** from a TTC threshold of 2.0 s on, one braking case sometimes crashes at about 2 km/h. The car releases the brake while still rolling slowly. Then the 1 m/s minimum closing speed blocks a second braking, and the simulation has no driver to finish the stop. Not fixed, because the chosen threshold is not affected.
- **The filter costs more than expected.** With perfect distances it still crashes in all six cases where the car ahead brakes. This run was added to separate the filter from the camera, and the key chart got a third line for it.
