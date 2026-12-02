# us-robot-scan

Robotic ultrasound scanning know-how for Claude Code: a main skill (`us-robot-scan`) with safety rules, setup and connection checks, probe/camera pivot calibration, force-controlled contact and sweeps, skin-normal alignment, perception notes (spine, gel, ultrasound frame review) and anatomy-guided targets (xiphoid, kidney short/long axis), plus reference Python scripts. Two user-invoked skills: `/us-robot-scan:precheck` (read-only pre-flight check) and `/us-robot-scan:retro` (turn a finished experiment into updates of this plugin). See the repository README for installation and the config file setup.

## Install

```
/plugin marketplace add JSeo-KIMM/roboticUS
/plugin install us-robot-scan@roboticUS
```
