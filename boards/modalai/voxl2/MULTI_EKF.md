The VOXL2 muORB bridge preserves individual topic instances between the CPU and DSP, providing the transport needed for multi-EKF support.

The communicator keeps bare topic names for instance zero. Nonzero instances use `topic_name:instance`, for example `estimator_odometry:1`. This differs from the old multi-EKF patch's concatenated digits. Deploy matching CPU and DSP components for multi-instance operation. Digit-ending topic names remain intact, and remote advertisements reserve the exact instance regardless of arrival order.

VOXL2 validation confirmed CPU-to-DSP telemetry updates on instances 0 and 1, distinct DSP-to-CPU instance payloads with advancing timestamps, and delivery after unsubscribing and resubscribing to instance 1. The user also completed a CPU/DSP firmware build.

Target verification should additionally cover both CPU-to-DSP and DSP-to-CPU traffic, startup/restart, and ordinary instance-zero topics such as commands and parameters. The transport still has no remote unadvertisement protocol or automatic arbitration between independent publishers claiming the same instance on both processors.

The second porting stage adds two fusion configurations for each IMU/magnetometer combination. `EKF2_MULTI_CONF` defaults to 1. With `SENS_IMU_MODE=0` and `EKF2_MULTI_CONF=2`, each sensor combination starts two EKFs with independent values for these controls:

| Control | Configuration 0 | Configuration 1 | Configuration 1 default |
| --- | --- | --- | --- |
| GNSS fusion mask | `EKF2_GPS_CTRL` | `EKF2_1_GPS_CTRL` | 7 (position, height, velocity) |
| External vision fusion mask | `EKF2_EV_CTRL` | `EKF2_1_EV_CTRL` | 0 (disabled) |
| Height reference | `EKF2_HGT_REF` | `EKF2_1_HGT_REF` | 1 (GPS) |
| Magnetometer mode | `EKF2_MAG_TYPE` | `EKF2_1_MAG_TYPE` | 0 (automatic) |

These are independent parameter values, not overrides that inherit configuration 0. In particular, VOXL startup sets a default of 15 for `EKF2_EV_CTRL`; it does not set `EKF2_1_EV_CTRL`. The alternate vision default is 0, matching this branch's generic EKF default rather than the attachment's value of 15. Set the alternate parameters explicitly for the intended experiment.

The configurations consume the same sensor topics for a given sensor combination. They do not select separate GNSS or vision input instances. Noise, delays, other aiding controls, and the `EKF2_SENS_EN` enable mask remain shared parameter settings. Existing runtime sensor-enable commands still apply to both configurations. Single-EKF mode and replay use configuration 0.

Startup requests `IMUs × magnetometers × configurations`, capped at `EKF2_MAX_INSTANCES` (9 on the VOXL2 configuration). Configurations are allocated together for each available sensor combination. The startup log reports the IMU, magnetometer, and configuration associated with each EKF instance. With several sensor combinations, the configuration number is not the estimator instance number. `ekf2 status` reports both the actual instance and configuration, followed by the effective four controls. Failed initialization and partial startup are reported. Calling `ekf2 start` again while an estimator or its selector is running is rejected.

The existing EKF selector chooses the output and retains its existing failover behavior. RC selection is a later stage. GNSS, vision, and magnetometer diagnostic topics reserve their instance slots in multi-EKF mode even when a configuration disables that source; verbose topics still depend on `EKF2_LOG_VERBOSE`. A reserved topic does not imply active fusion. `estimator_fusion_control` reports intended and active sources separately for each estimator.

Validate this stage using the Docker build and the target:

1. Build and deploy matching CPU/DSP components and updated parameter metadata. Keep the current sensor configuration and `EKF2_MULTI_CONF=1` for the first startup. Confirm normal `qshell ekf2 status` and fresh selected `vehicle_attitude` data.
2. Record the current sensor-mode parameters and the four effective fusion controls from `qshell ekf2 status`. For an initial two-EKF test, copy each control into its corresponding `EKF2_1_*` parameter. This gives both EKFs the same aiding setup before testing differences.
3. For two configurations on one IMU with the selected magnetometer input, set `SENS_IMU_MODE=0`, `EKF2_MULTI_IMU=1`, `SENS_MAG_MODE=1`, and `EKF2_MULTI_CONF=2`. Fully restart CPU and DSP. Perform these checks disarmed on the bench.
4. Confirm exactly two instances, configurations 0 and 1, and the expected effective values with `qshell ekf2 status`. Check for advancing data on both estimator instances and the selected output using the commands below. Allow time for estimator initialization; valid position also requires suitable aiding data.

   ```text
   qshell ekf2 status
   listener estimator_selector_status -n 3 -r 1
   listener estimator_attitude -i 0 -n 5 -r 2
   listener estimator_attitude -i 1 -n 5 -r 2
   listener estimator_fusion_control -i 0 -n 3 -r 1
   listener estimator_fusion_control -i 1 -n 3 -r 1
   listener vehicle_attitude -n 5 -r 2
   ```

5. On the bench, change an alternate GNSS or vision mask and confirm that only configuration 1's effective value and intended fusion state change. Change the corresponding base mask separately and confirm that only configuration 0 changes. Restore the recorded values after each check. Inspect active fusion only when the source supplies valid data; an enabled mask alone does not prove fusion. Changing height reference or magnetometer mode requires a restart according to their parameter metadata.
6. Restart again to confirm the chosen values persist. Check EKF update timing, IMU missed-message counters, DSP load, and selected output continuity with both instances running. To return to the original setup, restore the recorded sensor-mode parameters, set `EKF2_MULTI_CONF=1`, and restart CPU/DSP.

Transport validation alone does not establish correct EKF configuration selection or estimator behavior; the build and target checks above exercise this stage.

Stage 2 validation from the user-run Docker build and VOXL2 bench tests:

- CPU/DSP build and link succeeded after correcting the Hexagon `int`/`int32_t` mismatch in the startup instance limit.
- The single-EKF baseline reported configuration 0, valid attitude, no missed IMU messages, and fresh selected attitude on the CPU.
- Two configurations on the same IMU started with matching settings. Both reported valid attitude and selector health. CPU listeners received fresh attitude on estimator instances 0 and 1 and on the selected vehicle output. The sampled selector status remained on instance 0 without further instance changes.
- Enabling GNSS on configuration 1, then separately on configuration 0, changed only the intended configuration's effective mask. CPU fusion-status topics showed GNSS intended and active only on the enabled instance. Disabling configuration 1 again cleared its intended and active flags.
- Enabling horizontal vision aiding on each configuration separately changed only that configuration's effective mask and vision-intended flag. Active vision fusion was not observed.
- Across roughly ten minutes of these checks, IMU missed-message counters remained at 0 for instance 0 and 1 for instance 1. The single miss was already present in the first two-EKF status sample. EKF update intervals remained approximately 9.8 ms.
- After saving different settings and restarting CPU/DSP, configuration 0 reported HGT_REF/GPS_CTRL/EV_CTRL/MAG_TYPE values of 0/0/0/5, and configuration 1 reported 1/7/1/0. CPU fusion-status topics showed GNSS, vision, and magnetometer intended only on instance 1. These sources were not actively fusing in that post-restart sample; both instances were fusing barometer data.
- Restoring matching settings and restarting again produced 0/0/0/5 for both configurations, with valid attitude and selector health and instance 0 selected. That boot's status sample showed missed-message counts of 1 for instance 0 and 0 for instance 1; a single sample does not establish when the miss occurred or whether the counters remain stable on this boot.

This establishes parameter selection, live GNSS/vision isolation, startup persistence, and per-instance diagnostic delivery for the tested two-EKF layout. Actual vision and magnetometer fusion, physical height-reference behavior, allocation-failure/capacity-limit cases, DSP load/memory profiling, and flight behavior remain unvalidated by these tests.
