# Twin Star 3 · Hardware adaptation

Read [recent records](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/README.md) and the [workspace handover](../../../../docs/STATE.md) first. Distinguish script scopes here.

| Scope | Entry point | Checks |
|---|---|---|
| Offline | `python -B test_static.py` | No robot connection. Check sources, missing robots and stale data |
| Historical replay | replay.sh, fit.sh, plan.sh | Read selected records only. Save derivatives separately without overwriting originals |
| Hardware sensors | static.sh, survey.sh, joint.sh | Access the site bridge. joint.sh starts AMCL and Nav2 in an isolated container with a one-way sensor pipe |
| Hardware commands | stop_test.sh | Publishes zero Twist to real cmd_vel. This is an active command and cannot verify braking in motion |

Check [source validation](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/identity.py) and actual domains, entry points, topics and TF first. Single and paired robots may use different domains. Never bind by IP suffix alone. Check [M3](../../../../Lab9/README.md) and current permission. Leave robots unchanged. Never run stop_test.sh for read-only work.

Verify current evidence by run directory and file. [plan.py](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/plan.py) checks physical paths and [aligned.py](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/aligned.py) reviews contemporaneous observations. Retain original guard thresholds and report localisation disagreements and first-segment margins. Do not label a historical plan drive-ready without complete hardware validation.
