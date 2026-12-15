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

With RC selection disabled, the existing EKF selector chooses the output and retains its existing failover behavior. The third stage's manual override is described below. GNSS, vision, and magnetometer diagnostic topics reserve their instance slots in multi-EKF mode even when a configuration disables that source; verbose topics still depend on `EKF2_LOG_VERBOSE`. A reserved topic does not imply active fusion. `estimator_fusion_control` reports intended and active sources separately for each estimator.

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

The third porting stage implements the attachment's manual RC selection policy, as requested for testing and further development. `EKF2_SEL_RC_MAP` defaults to 0 (disabled); values 1 through 6 choose the AUX field mapped by `RC_MAP_AUX1` through `RC_MAP_AUX6`. It selects an AUX mapping, not a physical receiver channel. `EKF2_SEL_RC_INST` defaults to 0 and specifies the estimator instance to request when the selected AUX value is greater than 0.5. Values at or below 0.5 request instance 0. This is continuously evaluated during selection updates, not a one-time request on a switch edge. Estimator instance numbers are independent of fusion configuration numbers when several sensor combinations are running.

While `EKF2_SEL_RC_MAP > 0`, this branch bypasses automatic selection, including unhealthy-estimator failover, timeout failover, selection based on lower error, and processing of CLI instance requests. A faulted or silent estimator may remain selected, and an unavailable requested instance leaves the current selection unchanged. Health reporting and the existing checks that prevent republishing stale estimator outputs remain active. Setting `EKF2_SEL_RC_MAP=0` restores the existing automatic selector logic. CLI requests queued during the override can then be processed by that logic.

The AUX value is read from the latest `manual_control_setpoint` without checking `valid`, data source, or timestamps, matching the attachment. A stale or invalid high value can therefore continue requesting the alternate instance. If copying the topic fails, the zero-initialized input requests instance 0. An unmapped AUX represented by NaN also requests instance 0, because the comparison is false. Actual behavior on receiver loss depends on the latest value published by the manual-control module; receiver loss does not itself disable the override. An invalid positive AUX mapping also takes the instance-0 branch while automatic switching stays bypassed.

The target's instance parameter metadata allows 0 through 8, matching the nine-instance VOXL2 capacity instead of the attachment's upper bound of 10. The requested index is checked against the compiled capacity before conversion to `uint8_t`, so invalid values cannot wrap to another estimator. These bounds checks do not introduce automatic fallback or an estimator-health check. The patch's `SEL_FILT` debug publication is retained, as is its MAVLink switch notification within the existing reason-based logging block. Ordinary healthy RC switches need not emit that notification; use `estimator_selector_status.primary_instance` and `instance_changed_count` to verify them.

The user completed a stage 3 CPU/DSP firmware build and the VOXL2 bench checks recorded below. These checks cover selection, output after switching, serial-input loss/recovery, and an unavailable requested instance.

With `EKF2_SEL_RC_MAP=0`, target CLI selection was verified in both directions using `qshell ekf2 select_instance`: 0 -> 1 -> 0. CPU-side selector status reported both instances healthy, with `instance_changed_count` settling at 2 and then 3. Fresh `vehicle_attitude` samples were received after each switch, and `quat_reset_counter` advanced to 1 and then 2 as expected. These samples verify output after switching, not uninterrupted output at the exact handover. The CLI check does not exercise the AUX override branch.

The AUX override was subsequently exercised using a Python CRSF sender through `/dev/ttyUSB0` to DSP UART 2, with the ESC and VOXL2 IO drivers stopped. Raw input showed 16 channels, channel 8 changing between 1000 and 2000, and no RC loss or failsafe indication. The existing `RC_MAP_AUX2=8`, `COM_RC_IN_MODE=2`, `RC_CHAN_CNT=12`, and stick mappings were retained. The user confirmed valid RC-source `manual_control_setpoint` input with AUX2 approximately -1/+1. With `EKF2_SEL_RC_MAP=2` and `EKF2_SEL_RC_INST=1`, low/high/low selected instances 0/1/0. `instance_changed_count` settled at 1/2/3 across three status samples in each position, both estimators stayed healthy, and no gyro/accel fault was reported.

Further high/low RC switches produced fresh selected `vehicle_attitude` samples with advancing timestamps and approximately 2.7-7.1 ms message age at the CPU listener. `quat_reset_counter` stayed at 3 for the five high-position samples and at 4 for the five low-position samples. This confirms output after each RC switch; it does not measure continuity at the exact handover.

With the high position selecting instance 1, pausing the serial sender resulted in `input_rc.rc_lost=true` and `rc_failsafe=true`. The latest `manual_control_setpoint` was invalid and approximately 11.6 seconds old but retained `aux2=1`. The selector continued reporting primary instance 1, both instances healthy, and unchanged `instance_changed_count=6` across three samples. This validates retention of the selected instance on serial-input loss with a cached high AUX value, as specified by the manual override policy. Resuming the sender cleared both raw loss/failsafe flags and restored fresh, valid manual input with `aux2=1`; primary instance 1 and counter 6 were unchanged. Moving low then selected instance 0, with counter 7 stable across three samples and both estimators healthy.

The user also confirmed the unavailable-target check: while high with instance 1 selected, changing `EKF2_SEL_RC_INST` to 2 retained primary instance 1 without another counter increment. Restoring the target to 1 and moving low selected instance 0 with one additional increment. The planned stage 3 bench checks are complete. Faulted/silent-estimator behavior has not been exercised on target; these bench checks do not establish physical receiver failsafe behavior or flight performance.

For the first target test, keep the two matching EKF configurations used in stage 2 and test disarmed on the bench:

1. Build and deploy matching CPU/DSP components and new parameter metadata. Leave `EKF2_SEL_RC_MAP=0` initially and confirm both EKFs still run with `qshell ekf2 status`.
2. Choose a free AUX mapping and connect it to the desired receiver switch with the corresponding `RC_MAP_AUXn` parameter. Inspect `listener manual_control_setpoint -n 3 -r 1` with the switch in both positions and verify that the intended AUX field crosses 0.5. DSP `listener` is not included in the current VOXL2 build; `qshell uorb top -1 manual_control_setpoint` can check topic delivery on the DSP.
3. Set `EKF2_SEL_RC_INST=1`, then set `EKF2_SEL_RC_MAP` to the chosen AUX number. Allow two seconds for parameter propagation. Verify `primary_instance=0` with the switch low and `primary_instance=1` with it high using `listener estimator_selector_status -n 3 -r 1`. Hold each position and confirm the instance-change counter settles instead of repeatedly increasing.
4. In both switch positions, check `listener vehicle_attitude -n 5 -r 2` for fresh timestamps and inspect `qshell ekf2 status`. Repeat low/high selection. The existing `estimator_attitude` streams should remain available independently of the selected vehicle output.
5. On the bench, observe receiver loss and reconnection alongside the latest manual-control AUX value and selector status. The expected result follows the cached/published AUX value, with no automatic return to the selector's failover policy. For an unavailable-target check with only instances 0 and 1 running, a high-switch request for instance 2 should retain the current selection. Restore the requested instance to 1 afterward. Faulted and silent-estimator behavior can be checked on target separately.
6. Finish with `param set EKF2_SEL_RC_MAP 0` and `param save`. This restores automatic selection without changing the two EKF configurations. No rebuild is required to toggle this parameter.
