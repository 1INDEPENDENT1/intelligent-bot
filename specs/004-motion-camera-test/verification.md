# Combined motion and camera verification

Evidence paths below are relative to `log/motion_camera_validation/`. The suites run in Ubuntu 24.04 WSL, ROS 2 Jazzy and Gazebo Harmonic in headless mode.

## Focused cases

- The initial registered test failed on the missing fixture. `initial-red.log` records 13 failures before the shared code. After implementation, 16 fast cases and all four existing camera suites passed. The converted model contained one head camera, one head actuator and the drive system.
- `circuit-red.log` records both new suites failing before the turn logic. `registration.json` confirms the rendered label and TIMEOUT 0. The subsequent 26 fast cases and `turn1.log` passed. Run `test_circuit-20b181d968134a05aaea4a8df5935126` identified A at columns 320, 203 and 355 during the short turns. The native trace crossed the four targets between images at 6.1/6.2, 7.3/7.4, 8.6/8.7 and 9.8/9.9 simulated seconds. Both images at each crossing identified B, C, D and A respectively.
- `pitch-red.log` records the initial missing checks. The first rendered pitch attempt (`pitch1.log`, `test_pitch-5037b05b77cc434db6e8cdacce4cd331`) reached 0.23925 rad but failed the chassis rest check. With zero commanded shaft torque the pose trace advanced roughly one micrometre every 190 steps. The residual proportional effort was about 0.00113 N m. This suggests a friction/solver effect. The exact solver cause is unconfirmed.
- The fixture now approaches the intended pitch using the leading edge of the existing ±2° band, switches to the exact target at the measured crossing and starts a fresh hold. This exercises the public head command without changing gains or rest bounds. `pitch-preload.log` and `test_pitch-6c0b64c18d4f4c9d81597d3012e4f003` passed. At captures 7.2, 12.9, 20.1 and 25.8 s, centers were (320, 240), (320, 396), (320, 84) and (320, 240). All four rest measures stayed at the reference roundoff floor. Neutral displacement was zero pixels. See `run.json` for bounds and poses.
- `approach-red.log` records eight failing synthetic cases and the two failing rendered cases before the approach implementation. `approach1.log` and `test_approach-258d37e8ea4441aaaa49a0a5924d6fa2` subsequently passed. Measured travel was 0.26747 m. Optical range fell from 1.00000 m to 0.73253 m, A grew from 44 to 60 pixels and minimum plane clearance was 0.73053 m at 7.608 s.

## Repeated combined runs

Both focused launches passed all six acceptance scenarios, including the two short-turn signs and A → B → C → D → A. Each recorded 348 consecutive native images from 7.2 through 41.9 s with no missing 100 ms period. All four pitch windows in both runs met the frozen idle bounds for displacement, yaw and both rates. Center rows were 240, 396, 84 and 240.

| Evidence directory | Accepted commands | State step gaps | Forward travel | Range change | Height | Minimum clearance and time |
| --- | ---: | ---: | ---: | --- | --- | --- |
| `test_combined-dc9c0a65401f4f8fb7711e058fc5bbf0` | 159 | 133 | 0.26722 m | 0.99746 → 0.73054 m | 44 → 61 px | 0.72647 m at 39.237 s |
| `test_combined-3f06890ad700489fa6a48e7cc6f520eb` | 159 | 77 | 0.26710 m | 0.99752 → 0.73069 m | 44 → 61 px | 0.72676 m at 39.227 s |

See `combined1.log` and `combined2.log`. The best-effort gaps skipped repeated states. The independent reviewer verified all 159 directions against the command history in each run, and found that the original checker could accept an unexpected STOP or wrong direction on a renewal. The revised checker matches each acceptance to its publication and time. Replay of all 41,103 and 41,314 saved states passed the strengthened checks. Added negative cases for stale acceptance, wrong renewal, unexpected stop and retained failure evidence. Checkpoint reports now retain detected identity before projection checks and the final pass is written after teardown.

## Project gates

Used the existing local Jazzy generator prefix at `build/track_ros_dependencies/prefix/opt/ros/jazzy` via `build/track_impl/env.sh`. Colcon warned that this extracted prefix lacks local setup files. The fast gate returned zero with 199 reported results, zero errors, failures or skips. Its archived xUnit files and log are under `qualification/fast-xunit/` and `qualification/fast.log`.

The full gate returned zero with 256 reported results, zero errors, failures or skips. The archived xUnit files contain 188 individual fast cases and 239 individual full cases. Reported gate totals include test wrappers. All 43 new fast cases and four rendered cases passed. See `qualification/full.log` and `qualification/full-xunit/`. A separate injected process teardown failure propagated without writing a passing verdict (`qualification/cleanup-probe.log`).

| Final case | Run directory | Native images in evaluated span |
| --- | --- | ---: |
| Circuit | `test_circuit-2c4d0a8b327946029e62dfc240bae2c1` | 58 |
| Pitch | `test_pitch-6229b89d1fcc45c98fc03f8c1822ac31` | 187 |
| Approach | `test_approach-63392e39f5154f18a09827d33aec6c44` | 62 |
| Combined | `test_combined-c0880105903d4397a0c56214b9f556d3` | 349 |

In the final combined run, each 100 ms period from 7.2 through 42.0 simulated seconds was covered. All 158 accepted drive requests passed the publication and deadline checks despite 46 gaps in best-effort state delivery. All four pitch rest windows and both stop windows met their limits. The pitch rows were 240, 396, 84 and 240. The short turns moved A from column 320 to 202 and back through 352.5. Both images at each crossing identified B, C, D and A in order. Travel was 0.26684 m, optical range decreased from 0.99746 m to 0.73084 m, height grew from 44 to 60 px and minimum clearance was 0.72709 m at 39.264 s.

The checks qualify sequential maneuvers with a continuously active simulated camera. Hardware and simultaneous head-and-track actuation were outside scope.

## Independent review

The reviewer cleared the command-history and diagnostic findings after reviewing the fixes and regression cases. Final evidence review covered all 28 archived XML reports, 17 RGB checkpoint measurements, native yaw crossings, pitch windows and 41,430 drive states in the final combined run. The separate teardown probe covered the reviewer's suggested failure case. No blocking findings remained.
