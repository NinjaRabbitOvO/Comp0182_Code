"""Round the metric approach to R1 while preserving each CBS serial grant."""


def widen_approach(plan,replay_type):
    # At the old corner the centreline x=0.915 is 0.215 m from the R4
    # wall. A rotating padded square sweeps a radius of 0.212 m.
    rows=plan["releases"]
    west_turn=next(r for r in rows if r["move"]=="A" and r["start"][0]>1.0
                   and .90<r["end"][0]<.93 and 1.21<r["end"][1]<1.25)
    north=[r for r in rows if r["index"]>west_turn["index"] and r["move"]=="A"][:3]
    assert all(r["end"][1]>r["start"][1] for r in north)
    xs={west_turn["index"]:.975, north[0]["index"]:.975,
        north[1]["index"]:.952,north[2]["index"]:.925}
    turn=next(r for r in rows if r["index"]==plan["exit_turn_release"])
    ramp_start=turn["end"][0]
    # Leave room for measured stop error and map->odom drift during the pivot.
    upper_lane={max(r["index"] for r in rows if r["move"]=="B" and r["index"]<turn["index"]):1.650}
    for r in rows:
        if r["index"]<turn["index"] or r["move"]!="B": continue
        if r["end"][0]<=r["start"][0]: break
        upper_lane[r["index"]]=min(1.754,1.650+.22*(r["end"][0]-ramp_start))
    replay=replay_type({k:tuple(v) for k,v in plan["starts"].items()},plan["walls"],
                       plan["radius_m"],plan["planning_gap_m"])
    for r in rows:
        k=r["move"]
        x,y=r["end"]
        replay.phase=r["phase"]
        replay.move(k,replay.positions[k],(xs.get(r["index"],x),upper_lane.get(r["index"],y)),replay.positions.copy())
    assert all(list(replay.positions[k])==goal for k,goal in plan["goals"].items())
    return dict(plan,releases=replay.rows,r4_turn_x_m=.975,upper_lane_m=1.754,min_peer_m=replay.minimum,
                min_wall_m=min(r["wall_m"] for r in replay.rows))
