# Spike evidence, pilsbot/pilsbot_simulation#19 (M3 localisation), throwaway

The report is the comment on pilsbot/pilsbot_simulation#19. This directory holds what produced its numbers.

- `scripts/`: drive and record (`drive.py`, `record_drive.sh`, `sim.sh`), analyses per criterion (`an_c1.py` sensors/relay, `an_c2.py` + `an_c2b.py` odometry, `an_c4.py` + `an_c4b.py` rtabmap frame and backend comparison, `an_matrix.py` + `an_after.py` EKF matrices, `relay_stats.py`, `track_heading.py`, `ll_check.py`, `rtf.py` + `rtf_run.sh`).
- `replay/`: EKF replay harness (`replay.launch.py`, `replay2.launch.py` with live mode, recorded /fix and the GNSS-track heading initialiser `heading_init.py`), `matrix.sh`, `matrix2.sh`, `score.py`.
- `results/`: the text outputs. Bags (12-25 MB each) and rtabmap databases were not kept.

Variants: A EKF only, IMU, q_yaw 1e-2; B as A without IMU; C start_heading given (q_yaw 1e-2); D spec config (no vy, q_yaw 1e-4); E GNSS-track init at 20 m, IMU, q_yaw 1e-3; F as E without IMU; G start_heading given, q_yaw 1e-3. "h" = start heading error of the filter in degrees, "s" = relay seed.
