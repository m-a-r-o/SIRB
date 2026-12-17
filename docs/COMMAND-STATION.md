# Fleet command station

## Start with the link

Open Connections and confirm each autopilot has a unique system ID. Fleet lists a drone after its autopilot heartbeat, even with no location. Click its row to select it. Locate frames the selected markers. A new position also brings newly located drones into view when you finish using the map tool.

| Fleet indication | Meaning |
| --- | --- |
| No map position | No usable latitude and longitude yet. Check GPS fix and the telemetry stream. |
| Raw GPS only | A recent GPS_RAW_INT fix has coordinates but the autopilot has no fresh GLOBAL_POSITION_INT estimate. |
| Estimate only | An estimated position is available but another check such as GPS freshness failed. |
| Last known | The displayed position may be stale. Do not use it for guidance. |
| On map | The heartbeat, 3D GPS and global estimate passed the position checks. Other pre-arm checks still apply. |

The orange line follows the autopilot heading. The black line shows GPS course over ground. Both start at the nose and have constant screen length. An orange line with black edges means the directions coincide. GPS course disappears below 0.5 m/s, after two seconds without a GPS sample or when unavailable. Hover for degrees.

## Choose the workflow

1. **Manual or Swarm practice**. In Simulate, start three Fast drones. Select the intended recipients under Fleet. Review the altitude and confirmation. Check each climb and altitude before continuing. In Swarm, compare formation members with recipients before starting. A single click on a drone changes the command target.
2. **Survey mission**. In New plan draw and finish a polygon. Save draft stores a browser-local copy under Plans, scoped to this browser profile, host and port. Reopen it there. Assign drones and inspect the preview. Save plan builds the assigned mission. Write mission sends mission items and sets RTL_ALT. No geofence is written and fence parameters are left as set on the drone. SIRB reads the mission items back. Launch is separate and uses the plan launch order. Skip manual takeoff for this workflow.
3. **Choose a simulator**. Fast runs SIRB's simplified model and supports the custom formation route exercise. ArduPilot SITL runs ArduCopter software per vehicle for firmware behavior and integration checks. It needs a compatible binary. Neither is required to connect the GCS to an actual supported autopilot.

## What the checks cover

SIRB checks recent link traffic, heartbeat within 4 seconds, GPS within 5 seconds, at least a 3D fix and an autopilot position within 3 seconds. Zero pairs and out-of-range coordinates are rejected. Missing GPS or global position streams trigger a rate request every 15 seconds. The autopilot may decline a request. Use the Fleet row to distinguish a missing stream from a missing fix. Preserve timestamps, system IDs, mode, warnings and telemetry rates for an unresolved case.

Takeoff also checks for other tasks, pause, airborne state and reported pre-arm failures. The station refuses a mixed real and simulated takeoff. A pending manual takeoff is interrupted for recipients of Pause, RTL, Land, Disarm or confirmed Kill Motors. Commands already transmitted cannot be recalled. Verify mode, armed state and altitude after an interruption. Individual results can differ. The red Kill Motors control can stop motors in flight.

## Simulation evidence

* [Incomplete telemetry](swarm/evidence/station-gps.jpg) and [the same draft after recovery](swarm/evidence/station-recovery.jpg)
* [Three at 10 m](swarm/evidence/station-fleet.jpg) and [moving together](swarm/evidence/station-track.jpg)
* [Mission verification](swarm/evidence/station-write.jpg)

The browser exercise used loopback Fast simulation. No physical aircraft, radio range, obstacle clearance, hardware failsafes or SITL flights were validated. The original field failure cannot be established without the original telemetry.

SIRB limits each managed SITL console file to 2 MiB and reads the final 32 KiB for diagnostic errors. The cap does not apply to firmware DataFlash logs, telemetry recorded by other programs or externally redirected console output.
