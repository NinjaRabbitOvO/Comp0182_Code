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
        north[1]["index"]:.965,north[2]["index"]:.940}
    replay=replay_type({k:tuple(v) for k,v in plan["starts"].items()},plan["walls"],
                       plan["radius_m"],plan["planning_gap_m"])
    for r in rows:
        k=r["move"]
        x,y=r["end"]
        replay.phase=r["phase"]
        replay.move(k,replay.positions[k],(xs.get(r["index"],x),y),replay.positions.copy())
    assert all(list(replay.positions[k])==goal for k,goal in plan["goals"].items())
    return dict(plan,releases=replay.rows,r4_turn_x_m=.975,min_peer_m=replay.minimum,
                min_wall_m=min(r["wall_m"] for r in replay.rows))
