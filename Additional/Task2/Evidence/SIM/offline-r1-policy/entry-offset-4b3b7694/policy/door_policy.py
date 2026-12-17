"""R1 execution geometry and stopping decisions; no ROS or hardware interfaces."""
import math

EXIT_Y = 1.68
TURN_ENABLE_Y = 1.72
BRAKE_RADIUS = .025
ARRIVAL_RADIUS = .035
LOOK_THROUGH = .18


def adjust_releases(plan, replay_type):
    """Retain the CBS ordering and endpoints; validate every modified metric leg."""
    rows = plan["releases"]
    outgoing = [r for r in rows if r["move"] == "B"]
    corner = next(i for i,r in enumerate(outgoing)
                  if .7 < r["start"][0] < 1.1 and 1.73 < r["start"][1] < 1.81
                  and r["end"][0] > r["start"][0]+.10)
    if corner < 1 or corner+1 >= len(outgoing):
        raise ValueError("Missing R1 straight exit and merge segments")
    changed = {outgoing[corner-1]["index"]: EXIT_Y}
    ramp_start = outgoing[corner]["end"][0]
    for leg in outgoing[corner:]:
        end_x, end_y = leg["end"]
        if abs(end_y-outgoing[corner]["end"][1])>1e-6:
            break
        # Rejoin the upper passage gradually while retaining the parked peer's
        # planning clearance. The first eastward leg is horizontal.
        changed[leg["index"]] = min(1.754, EXIT_Y+.16*(end_x-ramp_start))
    replay = replay_type({k:tuple(p) for k,p in plan["starts"].items()}, plan["walls"],
                         plan["radius_m"], plan["planning_gap_m"])
    for r in rows:
        k = r["move"]
        x,y = r["end"]
        replay.phase = r["phase"]
        replay.move(k, replay.positions[k], (x,changed.get(r["index"],y)), replay.positions.copy())
    if any(math.dist(replay.positions[k],g)>1e-9 for k,g in plan["goals"].items()):
        raise ValueError("Metric release validation did not reach the original goals")
    return dict(plan, releases=replay.rows, min_wall_m=min(r["wall_m"] for r in replay.rows),
                min_peer_m=replay.minimum, exit_turn_release=outgoing[corner]["index"], executed=False)


def doorway_leg(row):
    (x,y),(u,v) = row["start"],row["end"]
    return .66 < min(x,u) <= max(x,u) < 1.17 and max(y,v) >= 1.77 and abs(v-y) > 4*abs(u-x)


def straight_continuation(row, releases):
    """Look ahead only along the same robot's next validated collinear segment."""
    following = next((r for r in releases if r["index"]>row["index"] and r["move"]==row["move"]),None)
    if not following or math.dist(row["end"],following["start"])>1e-6:
        return None
    a,b = row["start"],row["end"]
    c = following["end"]
    heading = math.atan2(b[1]-a[1],b[0]-a[0])
    next_heading = math.atan2(c[1]-b[1],c[0]-b[0])
    if abs(math.remainder(heading-next_heading,2*math.pi))>math.radians(1):
        return None
    length = min(math.dist(b,c), .12)
    return b[0]+length*math.cos(next_heading), b[1]+length*math.sin(next_heading)


def tracking_segment(row, lane, measured_x):
    """Track an axial line through a valid entry offset within 2 cm of the lane."""
    x,y = row["end"]
    if not doorway_leg(row):
        return row["start"], (x,y)
    # Within the door, correcting a small lateral offset over a very short leg
    # creates curvature. Preserve it only if the true endpoint remains reachable.
    track_x = lane
    if (row["end"][1] > row["start"][1] and abs(measured_x-lane)<=.020
            and abs(measured_x-x)<BRAKE_RADIUS):
        track_x = measured_x
    return (track_x,row["start"][1]), (track_x,y+math.copysign(LOOK_THROUGH,y-row["start"][1]))


def check_door_pose(x,y,yaw,lane,limits,padded_laser_gap):
    if .66 < x < 1.17 and 1.807 < y < 2.42:
        tilt = abs(math.remainder(yaw-math.pi/2,math.pi))
        extent = .15*(math.cos(math.radians(14))+math.sin(math.radians(14)))
        if (tilt > math.radians(14) or abs(x-lane)>.03 or padded_laser_gap<.008
                or min(x-max(.70,limits[0]),min(1.15,limits[1])-x)<extent+.008):
            raise ValueError("R1 pose or clearance guard")


def should_brake(row,xy):
    # Stop translation first. A separate stopped-odometry check decides arrival.
    return doorway_leg(row) and math.dist(xy,row["end"])<=BRAKE_RADIUS
