from pathlib import Path
import ast
import hashlib

path = Path("execution/ros_interface.py")
original = path.read_text()
source = original
changes = []

def patch(old, new, label):
    global source
    count = source.count(old)
    if count != 1:
        raise RuntimeError(
            "%s: expected 1 match, found %d" % (label, count)
        )
    source = source.replace(old, new, 1)
    changes.append(label)
    print("PASS:", label)

print("===== ROS INTERFACE V1.1.0 UPGRADE =====")

assert 'VERSION = "1.0.0"' in source

patch(
    "Version: 1.0.0",
    "Version: 1.1.0",
    "Documentation version"
)

patch(
    'VERSION = "1.0.0"',
    'VERSION = "1.1.0"',
    "Program version"
)

patch(
    "import time\n",
    "import time\nfrom collections import deque\n",
    "History buffer import"
)

patch(
    "MAX_FUTURE_STAMP_S = 0.05",
    """MAX_FUTURE_STAMP_S = 0.05
ALIGNMENT_DELAY_S = 0.15
ODOM_HISTORY_SIZE = 256
CLOCK_STALL_TIMEOUT_S = 1.0""",
    "Timing configuration"
)

patch(
    "        self.odometry = {}",
    """        self.odometry = {}

        self.odom_history = dict(
            (agent, deque(maxlen=ODOM_HISTORY_SIZE))
            for agent in ROBOT_NAMES
        )

        self.reference_time_s = None
        self.reference_clock_s = None""",
    "Odometry history initialization"
)

patch(
    """        self.odom_received_wall[agent] = (
            time.monotonic()
        )""",
    """        received_wall = time.monotonic()

        self.odom_received_wall[agent] = received_wall

        self.odom_history[agent].append(
            (message, received_wall)
        )""",
    "Historical odometry storage"
)

patch(
    """        robot_a = self.robot_feedback("A")
        robot_b = self.robot_feedback("B")""",
    """        self.reference_clock_s = self.simulation_time()

        if self.reference_clock_s <= ALIGNMENT_DELAY_S:
            return None

        self.reference_time_s = (
            self.reference_clock_s - ALIGNMENT_DELAY_S
        )

        robot_a = self.robot_feedback("A")
        robot_b = self.robot_feedback("B")""",
    "Common reference timestamp"
)

patch(
    "                Time(),\n",
    """                Time(
                    nanoseconds=int(
                        self.reference_time_s * 1e9
                    ),
                    clock_type=self.get_clock().clock_type,
                ),
""",
    "Historical TF lookup"
)

patch(
    "        now = self.simulation_time()",
    "        now = self.reference_clock_s",
    "Common freshness clock"
)

patch(
    "        odom = self.odometry[agent]",
    """        candidates = [
            (message, received_wall)
            for message, received_wall
            in self.odom_history[agent]
            if stamp_to_seconds(message.header.stamp)
            <= self.reference_time_s
        ]

        if not candidates:
            return None

        odom, odom_received_wall = max(
            candidates,
            key=lambda item: (
                stamp_to_seconds(item[0].header.stamp),
                item[1],
            ),
        )""",
    "Historical odometry selection"
)

patch(
    "- self.odom_received_wall[agent]",
    "- odom_received_wall",
    "Selected odometry wall age"
)

patch(
    "            sim_time_s=self.simulation_time(),",
    "            sim_time_s=self.reference_clock_s,",
    "Consistent snapshot timestamp"
)

patch(
    "        next_sample = wall_start",
    """        next_sample = node.simulation_time()

        last_clock = next_sample
        last_clock_progress_wall = time.monotonic()""",
    "Simulation sampling initialization"
)

patch(
    """            now = time.monotonic()

            if now < next_sample:
                continue

            next_sample = now + period""",
    """            wall_now = time.monotonic()
            now = node.simulation_time()

            if now < last_clock - 1e-9:
                raise RuntimeError(
                    "Simulation clock moved backwards"
                )

            if now > last_clock + 1e-9:
                last_clock = now
                last_clock_progress_wall = wall_now

            if (
                wall_now - last_clock_progress_wall
                > CLOCK_STALL_TIMEOUT_S
            ):
                raise RuntimeError(
                    "Simulation clock stalled"
                )

            if now + 1e-8 < next_sample:
                continue

            if (
                samples
                and now <= samples[-1].sim_time_s + 1e-9
            ):
                continue

            next_sample = now + period""",
    "Clock-driven sampling and watchdog"
)

patch(
    '        "sim_time_s": sample.sim_time_s,',
    """        "sim_time_s": sample.sim_time_s,
        "reference_time_s": (
            sample.sim_time_s - ALIGNMENT_DELAY_S
        ),
        "alignment_delay_s": ALIGNMENT_DELAY_S,""",
    "CSV timing diagnostics"
)

patch(
    '        "target_rate_hz": SAMPLE_RATE_HZ,',
    """        "target_rate_hz": SAMPLE_RATE_HZ,
        "alignment_delay_s": ALIGNMENT_DELAY_S,
        "odom_history_size": ODOM_HISTORY_SIZE,
        "clock_stall_timeout_s": CLOCK_STALL_TIMEOUT_S,
        "simulation_duration_s": (
            samples[-1].sim_time_s
            - samples[0].sim_time_s
        ),
        "repeated_clock_samples": sum(
            b.sim_time_s == a.sim_time_s
            for a, b in zip(samples, samples[1:])
        ),
        "backward_clock_samples": sum(
            b.sim_time_s < a.sim_time_s
            for a, b in zip(samples, samples[1:])
        ),""",
    "JSON timing diagnostics"
)

assert len(changes) == 16

ast.parse(source, filename=str(path))
compile(source, str(path), "exec")

print("PASS: Updated source syntax")

backup = path.with_suffix(".py.v100.bak")

if backup.exists():
    assert backup.read_text() == original
else:
    backup.write_text(original)

temporary = path.with_suffix(".py.tmp")
temporary.write_text(source)
temporary.replace(path)

assert path.read_text() == source

print()
print("===== UPGRADE SUMMARY =====")
print("Previous version: 1.0.0")
print("Current version: 1.1.0")
print("Changes applied:", len(changes))
print("Original SHA-256:", hashlib.sha256(original.encode()).hexdigest())
print("Updated SHA-256:", hashlib.sha256(source.encode()).hexdigest())
print("Backup:", backup)
print("Updated source:", path)
print("Robot movement commands sent: 0")
print("M8.2.2a-R2.2 SOURCE UPGRADE: PASS")
