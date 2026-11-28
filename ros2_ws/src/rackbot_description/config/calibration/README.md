# Calibration files are local and safety-critical

Do not place a working calibration JSON in this package or commit it. Calibrate
each physical SO-101 using the LeRobot guide, store the output in a protected
local directory, and pass its explicit path as `calibration_file:=...` to the
RackBot launch command. The vendor launch refuses to start when the path is
absent, which is intentional.

Expected default name for follower `rackbot_arm_1`:

```text
$HF_LEROBOT_HOME/calibration/robots/so_follower/rackbot_arm_1.json
```
