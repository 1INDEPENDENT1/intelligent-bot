# Camera observations and test evidence

| Entity | Fields and validation |
| --- | --- |
| Mount and optics | Fixed head-to-lens translation and optical rotation, resolution, clip planes, intrinsic matrix and update setting. The generated URDF gives state publisher its optical frame. The converted SDF must retain one sensor on the moving head with that lens position and a +X viewing direction. |
| Frame pair | Run identity, capture nanoseconds, optical frame, image payload and calibration. Join image and information on equal stamps in the same run in either arrival order. Validate dimensions, stride, byte length, encoding, frame, finite calibration and capture-time TF. Count only distinct advancing captures. |
| Pose sample | Run identity, physics iteration, simulation nanoseconds, world transforms of body and head, and measured joint pitch. Obtain from the simulator after physics. Reject a missing, duplicated ambiguous or cross-epoch step. |
| Fixture | Known four world-space corners of the red face and scene identity. The test owns a surveyed expectation independent of the runtime sensor pose, generated camera TF and rendered mask. |
| Evidence record | Scenario, target and measured pitch, hold-end and capture times, frame IDs, calibration, scene geometry and poses, visible bounds, predicted and detected center in pixels, result and reason. Retain the evaluated RGB frames and failing evidence. |

## Frame selection

Start each acceptance sequence in a fresh simulation run. If a stamp rewinds, invalidate the queued evidence and fail the run so it can be repeated from a clean launch. After readiness, command 0, +π/12, 0 radians in sequence. For each phase establish actual pitch within ±2° continuously for three simulation seconds, using consecutive native iterations, the fixture's 1 ms timestamp cadence and the current head feedback conventions. Select the first eligible matched capture strictly later than hold completion while still in band. Buffer deliveries arriving in either order across the image and calibration streams. A rewind within either stream invalidates the run. For the negative scene acquire a new neutral capture. Use the existing head-test wall observation and cleanup budgets for bounded waits. Missing evidence at the deadline fails its scenario.

## Position and error bounds

1. Compose measured world-to-head geometry with the specified head-to-optical mount. Transform all surveyed corners into optical coordinates using the inverse world pose of the optical frame. For a corner (X,Y,Z) in front, project u = fx X/Z + cx and v = fy Y/Z + cy. Validate the delivered K against the design optics before using it. Use the actual calibrated K for each capture.
2. Use continuous viewport coordinates with pixel (i,j) occupying [i,i+1] × [j,j+1], samples reported at (i+0.5,j+0.5). Specify cx = 320, cy = 240 in the renderer's viewport convention. Explicitly convert both predictions and detections if using zero-based pixel-center coordinates. Unit-test the half-pixel conversion and verify it on a separate known-pose render before qualification.
3. For the projected quadrilateral Q, let I be centers of cells wholly inside Q and O centers of cells intersecting Q. An ideal opaque red interior covers every cell in I. A cell outside O receives no red from the marker. Boundary sampling alone can change membership in O minus I. Use a single connected detected mask M, require nonempty I and I ⊆ M ⊆ O for the positive scene. Reject clipped faces, missing masks and ambiguity. Do not select pixels by searching only near the prediction.
4. For either axis let lo(S), hi(S) denote the extrema of center coordinates in S. The permitted bounding-box midpoint interval is **[(lo(O)+hi(I))/2, (lo(I)+hi(O))/2]** by set inclusion. Test the observed midpoint against this interval, derived per pose by the frozen formula. Exact capture-step matching contributes zero interpolation allowance. No additive fitted tolerance is used.
5. For neutral return, subtract the initial interval from the final interval (final lower minus initial upper through final upper minus initial lower) and check the measured displacement on both axes against it. Require disjoint neutral/up row intervals and downward observed movement. In the negative scene confirm the projected polygon misses the image and the complete fresh image has no red marker.

Freeze optics, detector, raster convention, fixture and the bound calculation before acceptance runs. Missing time association or an unverified renderer sampling premise prevents qualification.
