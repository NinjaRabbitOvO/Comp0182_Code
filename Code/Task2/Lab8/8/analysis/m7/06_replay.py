"""Render the archived M7.2 plans as Chinese and English GIFs. Requires Pillow."""

from collections import defaultdict
from itertools import combinations, pairwise
import json
import math
import os
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from exercises.supplied.paths import minimum_distance, position_at

DATA = ROOT / "results/m7"
OUT = DATA / "replays"
COLOURS = ("#176C96", "#B64D29", "#39804A", "#7B4DA4",
           "#1E7E78", "#9B5C0D", "#BA436F", "#485DA7")
INK, MUTED = "#182933", "#526572"
SUBFRAMES = 5


def load_groups():
    records = json.loads((DATA / "02_scalability_results.json").read_bytes())
    config = json.loads((DATA / "02_scalability_summary.json").read_bytes())["configuration"]
    groups = defaultdict(list)
    for row in records:
        groups[row["robots"]].append(row)
    assert sorted(groups) == config["agent_counts"]
    for n, trials in groups.items():
        trials.sort(key=lambda r: r["repeat"])
        assert [r["repeat"] for r in trials] == list(range(1, config["repeats"] + 1))
        first = trials[0]
        paths = first["paths"]
        assert len(paths) == n
        for r in trials:
            assert r["status"] == "SOLVED" and r["safe"] and not r["unsafe_intervals"]
            for key in ("paths", "total_moves", "total_waits", "makespan", "minimum_separation_m", "soc"):
                assert r[key] == first[key], f"{r['test_id']} has a different {key}"
        end = max(len(p) - 1 for p in paths.values())
        moves = sum(a != b for p in paths.values() for a, b in pairwise(p))
        waits = sum(a == b for p in paths.values() for a, b in pairwise(p))
        assert (end, moves, waits, moves + waits) == (
            first["makespan"], first["total_moves"], first["total_waits"], first["soc"])
        gap = config["resolution_m"] * min(
            minimum_distance(position_at(p, t-1), position_at(p, t),
                             position_at(q, t-1), position_at(q, t))
            for p, q in combinations(paths.values(), 2) for t in range(1, end+1))
        assert math.isclose(gap, first["minimum_separation_m"]) and gap >= first["required_separation_m"]
    return config, groups


def fonts():
    candidates = [os.getenv("LAB8_REPLAY_FONT"), "C:/Windows/Fonts/msyh.ttc",
                  "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                  "/System/Library/Fonts/PingFang.ttc"]
    for candidate in candidates:
        if candidate and Path(candidate).is_file():
            return {s: ImageFont.truetype(candidate, s) for s in (14, 16, 18, 22, 29)}
    raise RuntimeError("Set LAB8_REPLAY_FONT to a Chinese-capable TrueType or OpenType font.")


def wait_note(paths, zh):
    by_cell = defaultdict(list)
    for name, route in paths.items():
        for step, (start, end) in enumerate(pairwise(route), 1):
            if start == end:
                by_cell[name, tuple(end)].append(step)
    if not by_cell:
        return "两台机器人均无需等待。" if zh else "Neither robot waits."
    notes = []
    for (name, cell), steps in by_cell.items():
        items = ("、" if zh else ", ").join(map(str, steps))
        notes.append(f"{name} 在 {cell} 等待第 {items} 步。" if zh else
                     f"{name} waits at {cell} on steps {items}.")
    return " ".join(notes)


def caption(row, zh):
    n, case = row["robots"], row["test_id"]
    steps, moves, waits = row["makespan"], row["total_moves"], row["total_waits"]
    gap = row["minimum_separation_m"]
    if zh:
        text = (f"图 M7.2（{n} 台）　{n} 台机器人在 9×9 开放网格上的 CBS 规划轨迹（{case}）。"
                f"到第 {steps} 步时全部机器人均已到达目标，合计 {moves} 次移动、{waits} 次等待。"
                f"规划最小中心距为 {gap:.3f} m。")
    else:
        text = (f"Figure M7.2 ({n} robots). CBS paths for {n} robots on an open 9 × 9 grid "
                f"({case}). All robots reach their goals by step {steps}, with {moves} moves "
                f"and {waits} waits in total. Minimum planned centre separation is {gap:.3f} m. ")
    return text + wait_note(row["paths"], zh)


def render(config, row, zh, font, filename):
    paths = row["paths"]
    names = sorted(paths)
    n, end = len(names), row["makespan"]
    size, x0, y0 = 47, 58, 514

    def pixel(point):
        return (round(x0 + size * point[0]), round(y0 - size * point[1]))

    base = Image.new("RGB", (880, 654), "#FAFBF8")
    g = ImageDraw.Draw(base)
    g.text((30, 19), f"{n} 台机器人 · CBS 路径回放" if zh else f"CBS path replay · {n} robots",
           font=font[29], fill=INK)
    desc = "开放网格 · 每格" if zh else "open grid · cell size"
    g.text((32, 65), f"M7.2   /   {row['test_id']}      9 × 9 {desc} {config['resolution_m']:g} m",
           font=font[16], fill=MUTED)
    for i in range(10):
        x, y = pixel((i-.5, i-.5))
        g.line((x, pixel((0, 8.5))[1], x, pixel((0, -.5))[1]), fill="#D6DEDC")
        g.line((pixel((-.5, 0))[0], y, pixel((8.5, 0))[0], y), fill="#D6DEDC")
    for i in range(9):
        g.text((pixel((i, 0))[0], 554), str(i), fill=MUTED, font=font[14], anchor="mm")
        g.text((19, pixel((0, i))[1]), str(i), fill=MUTED, font=font[14], anchor="mm")

    cols = (500, 600, 783)
    for x, text in zip(cols, ("机器人", "当前动作", "目标格") if zh else ("Robot", "Action", "Goal cell")):
        g.text((x, 163), text, font=font[16], fill=MUTED)
    for j, name in enumerate(names):
        y = 210 + j * 33
        g.ellipse((502, y-6, 514, y+6), fill=COLOURS[j])
        g.text((530, y), name, font=font[18], fill=INK, anchor="lm")
        g.text((783, y), str(tuple(paths[name][-1])), font=font[16], fill=INK, anchor="lm")
    gap, limit = row["minimum_separation_m"], row["required_separation_m"]
    gap_text = f"最小中心距   {gap:.3f} m" if zh else f"Minimum centre separation   {gap:.3f} m"
    limit_text = f"规划要求   {limit:.3f} m" if zh else f"Required separation   {limit:.3f} m"
    g.text((500, 483), gap_text, font=font[18], fill=INK)
    g.text((500, 515), limit_text, font=font[16], fill=MUTED)
    g.line((32, 574, 848, 574), fill="#CFD9D5")
    moves, waits = row["total_moves"], row["total_waits"]
    totals = (f"共 {moves} 次移动、{waits} 次等待，最后一台在第 {end} 步到达。" if zh else
              f"{moves} moves and {waits} waits in total. The last robot arrives at step {end}.")
    g.text((32, 583), totals, font=font[16], fill=INK)
    g.text((32, 615), wait_note(paths, zh), font=font[16], fill=MUTED)

    frames, durations = [], []
    for frame_number in range(end * SUBFRAMES + 1):
        step, sub = divmod(frame_number, SUBFRAMES)
        target = step + bool(sub)
        frame = base.copy()
        draw = ImageDraw.Draw(frame)
        counter = f"{step} → {target}" if sub else str(step)
        draw.text((500, 110), ("逻辑步  " if zh else "Logical step  ") + f"{counter} / {end}",
                  font=font[22], fill=INK)
        markers = []
        for j, name in enumerate(names):
            route = paths[name]
            start, goal = position_at(route, step), position_at(route, target)
            xy = pixel([p+(q-p)*sub/SUBFRAMES for p, q in zip(start, goal)])
            trail = [pixel(p) for p in route[:step+1]] + [xy]
            draw.line(trail, fill=COLOURS[j], width=2)
            markers.append((xy, name, COLOURS[j]))
            if target == 0:
                action = "起点" if zh else "At start"
            elif step >= len(route)-1:
                action = "已到达" if zh else "At goal"
            elif position_at(route, target-1) == goal:
                action = "等待" if zh else "Wait"
            else:
                action = "移动" if zh else "Move"
            draw.text((cols[1], 210+j*33), action, font=font[16], fill=INK, anchor="lm")
        for (x, y), name, colour in markers:
            draw.ellipse((x-13, y-13, x+13, y+13), fill=colour, outline="white", width=2)
            draw.text((x, y), name, font=font[14], fill="white", anchor="mm")
        frames.append(frame)
        durations.append(110 if sub else 350)
    durations[0], durations[-1] = 1000, 1600
    frames[0].save(filename, save_all=True, append_images=frames[1:], duration=durations,
                   loop=0, optimize=False)


def main():
    config, groups = load_groups()
    font = fonts()
    OUT.mkdir(exist_ok=True)
    notes = [
        "# M7.2 多机器人规划回放 · Multi-robot planning replays",
        "原始数据见 [02_scalability_results.json](../02_scalability_results.json)。"
        "每组 10 次求解的逐机路径完全一致，每个回放使用该组第 1 次求解。"
        "动画按逻辑步在格心之间线性插值，播放时长仅供展示。到达目标后的停驻不计入等待次数。",
        "Each replay uses the first of ten runs with identical per-robot paths. "
        "The animation interpolates linearly between cell centres at successive logical steps. "
        "Playback speed is illustrative. Wait counts exclude time parked after arrival.",
    ]
    for n, trials in sorted(groups.items()):
        row = trials[0]
        notes.append(f"## {n} 台机器人 · {n} robots")
        for zh, lang in ((True, "zh"), (False, "en")):
            filename = f"m7-{n:02d}-robots-{lang}.gif"
            render(config, row, zh, font, OUT / filename)
            label = "中文回放" if zh else "English replay"
            notes.append(f"[{label}]({filename})　{caption(row, zh)}")
        notes.append("实验编号 / Run IDs　" + ", ".join(r["test_id"] for r in trials))
        print(f"{n} robots: {row['test_id']}, Chinese and English replays", flush=True)
    (OUT / "captions.md").write_text("\n\n".join(notes) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
