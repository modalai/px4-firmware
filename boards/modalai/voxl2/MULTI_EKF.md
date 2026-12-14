The VOXL2 muORB bridge preserves individual topic instances between the CPU and DSP, providing the transport needed for multi-EKF support.

The communicator keeps bare topic names for instance zero. Nonzero instances use `topic_name:instance`, for example `estimator_odometry:1`. This differs from the old multi-EKF patch's concatenated digits. Deploy matching CPU and DSP components for multi-instance operation. Digit-ending topic names remain intact, and remote advertisements reserve the exact instance regardless of arrival order.

VOXL2 validation confirmed CPU-to-DSP telemetry updates on instances 0 and 1, distinct DSP-to-CPU instance payloads with advancing timestamps, and delivery after unsubscribing and resubscribing to instance 1. The user also completed a CPU/DSP firmware build.

Target verification should additionally cover both CPU-to-DSP and DSP-to-CPU traffic, startup/restart, and ordinary instance-zero topics such as commands and parameters. The transport still has no remote unadvertisement protocol or automatic arbitration between independent publishers claiming the same instance on both processors.
