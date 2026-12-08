"""How well this PC runs the simulator: the decisions of `pool.bat --bench` (pool_up.py does the running).

Three measurements, each on the real thing (ArduSub, BlueOS and the DVL extension in WSL, the physics on Windows):
 1. real time: the vehicle at rest, paced to the clock as in a normal session. The speed (1.00 = real time), the worst
    two seconds and the stalls (the physics more than 0.1 s late: a visible jerk);
 2. the reserve: the same with neither the physics nor ArduSub held to the clock, as fast as the PC goes. 3x means that real time takes a third of it: what
    is left is for Cockpit, the video, a browser;
 3. Isaac, only where it is installed: the camera's frames per second.

The level is the worst of them. MINIMUM is what a session needs to feel like real time; below it the benchmark fails.
Standard library only.
"""
from __future__ import annotations

import json
import re

LEVELS = ("TOO SLOW", "AT THE LIMIT", "GOOD", "EXCELLENT")
MEANING = {
    "TOO SLOW": "the simulator lags on this PC: below the minimum",
    "AT THE LIMIT": "it flies, with little or nothing to spare: close the other programs",
    "GOOD": "real time without lag",
    "EXCELLENT": "real time with a lot to spare",
}
# (real-time speed, its worst 2 s, stalls per minute at most, reserve) for AT THE LIMIT, GOOD, EXCELLENT
STEPS = ((0.97, 0.80, 6.0, 1.15), (0.99, 0.95, 1.0, 1.5), (0.995, 0.98, 0.0, 3.0))
FPS = (0.80, 0.95, 0.98)                         # the same three, as a share of the camera's nominal rate
ISAAC_VRAM_GB = 7.5                              # what an "8 GB" card reports; the pool itself takes 3 (docs/pool.md)
FACTS = r"""
$cpu = @(Get-CimInstance Win32_Processor)
$os = Get-CimInstance Win32_OperatingSystem
$battery = Get-CimInstance Win32_Battery | Select-Object -First 1
@{ cpu = $cpu[0].Name.Trim(); cores = [int]($cpu | Measure-Object NumberOfCores -Sum).Sum
   threads = [int]($cpu | Measure-Object NumberOfLogicalProcessors -Sum).Sum
   ram_gb = [math]::Round($os.TotalVisibleMemorySize / 1MB, 1); windows = $os.Caption + ' ' + $os.Version
   on_battery = [bool]($battery -and $battery.BatteryStatus -eq 1)
   gpus = @(Get-CimInstance Win32_VideoController | ForEach-Object { $_.Name }) } | ConvertTo-Json -Compress
"""
ISAAC_LINE = re.compile(r"([\d.]+) fps \(render ([\d.]+), water ([\d.]+), loop ([\d.]+) ms\); physics (\d+) packets/s")


def parse_smi(text: str) -> tuple[str, float] | None:
    """`nvidia-smi --query-gpu=name,memory.total --format=csv,noheader,nounits`: the first card and its GB."""
    name, sep, mib = text.strip().partition("\n")[0].rpartition(",")
    return (name.strip(), float(mib) / 1024) if sep and mib.strip().replace(".", "", 1).isdigit() else None


def gpu_line(nvidia: tuple[str, float] | None, others: list[str]) -> str:
    """What this card means for Isaac, which the benchmark can measure only once it is installed."""
    if nvidia is None:
        return f"{', '.join(others) or 'none'}: no Isaac here (it needs an NVIDIA RTX); all the rest works"
    name, gb = nvidia
    if "RTX" not in name:
        return f"{name}, {gb:.0f} GB: no Isaac here (it needs an RTX card); all the rest works"
    if gb < ISAAC_VRAM_GB:
        return f"{name}, {gb:.0f} GB: little memory for Isaac (tried from 8 GB up)"
    return f"{name}, {gb:.0f} GB: enough for Isaac on paper"


def speed(samples: list[dict]) -> dict | None:
    """From the physics' statistics, one every 2 s: the simulated seconds in a wall second over the whole time, the worst
    interval, the stalls per minute. None if ArduSub was not there or restarted meanwhile."""
    s = samples
    if len(s) < 3 or s[0]["resets"] != s[-1]["resets"] or s[-1]["t"] <= s[0]["t"]:
        return None
    wall = s[-1]["wall"] - s[0]["wall"]
    step = s[-1]["step_ms"] or {"p50": float("nan"), "p95": float("nan")}
    return {"speed": (s[-1]["t"] - s[0]["t"]) / wall, "seconds": wall,
            "worst": min((b["t"] - a["t"]) / (b["wall"] - a["wall"]) for a, b in zip(s, s[1:])),
            "stalls_min": 60.0 * (s[-1]["stalls"] - s[0]["stalls"]) / wall, "step_p50_ms": step["p50"],
            "step_p95_ms": step["p95"]}


def isaac_fps(log: str, nominal: float = 30.0) -> dict | None:
    """Isaac's own lines, the second half of them: the first ones have the shaders still compiling."""
    lines = [[float(v) for v in m] for m in ISAAC_LINE.findall(log)]
    lines = lines[len(lines) // 2:]
    if not lines:
        return None
    return {"fps": sum(x[0] for x in lines) / len(lines), "fps_min": min(x[0] for x in lines), "nominal": nominal,
            "loop_ms": sum(x[3] for x in lines) / len(lines), "physics_hz_min": min(x[4] for x in lines)}


def level(live: dict, free: dict, isaac: dict | None = None) -> tuple[str, list[str]]:
    """The level, and what keeps the PC from the next one."""
    def reached(step: int) -> list[str]:
        sp, worst, stalls, reserve = STEPS[step]
        out = []
        if live["speed"] < sp:
            out.append(f"real time {live['speed']:.3f}x, {sp:g}x wanted")
        if live["worst"] < worst:
            out.append(f"the worst 2 s at {live['worst']:.2f}x, {worst:g}x wanted")
        if live["stalls_min"] > stalls:
            out.append(f"{live['stalls_min']:.0f} stalls a minute, {stalls:g} at most")
        if free["speed"] < reserve:
            out.append(f"reserve {free['speed']:.1f}x, {reserve:g}x wanted")
        if isaac is not None and isaac["fps"] < FPS[step] * isaac["nominal"]:
            out.append(f"Isaac at {isaac['fps']:.1f} fps, {FPS[step] * isaac['nominal']:.1f} wanted")
        return out
    for step in range(len(STEPS)):
        why = reached(step)
        if why:
            return LEVELS[step], why
    return LEVELS[-1], []


def report(facts: dict, nvidia, live: dict, free: dict, isaac: dict | None) -> tuple[bool, list[str], dict]:
    """(the minimum is reached, the lines to print, the same as data)."""
    name, why = level(live, free, isaac)
    rows = [("CPU", f"{facts['cpu']} ({facts['cores']} cores, {facts['threads']} threads)"),
            ("RAM", f"{facts['ram_gb']:.0f} GB"), ("GPU", gpu_line(nvidia, facts["gpus"])),
            ("real time", f"{live['speed']:.3f}x over {live['seconds']:.0f} s, worst 2 s {live['worst']:.2f}x, "
                          f"{live['stalls_min']:.0f} stalls a minute"),
            ("reserve", f"{free['speed']:.1f}x: the fastest this PC can simulate"),
            ("Isaac", "not installed, not measured" if isaac is None else
             f"{isaac['fps']:.1f} fps of {isaac['nominal']:.0f} (worst {isaac['fps_min']:.1f})")]
    lines = [f"  {k:<10} {v}" for k, v in rows]
    if facts["on_battery"]:
        lines.append("  note       on battery Windows slows the CPU down: plug it in and run this again")
    lines += [f"  RESULT     {name}: {MEANING[name]}"] + [f"  {'limited by' if i == 0 else '':<10} {w}" for i, w in enumerate(why)]
    data = {"level": name, "why": why, "pc": facts, "nvidia": nvidia, "live": live, "free": free, "isaac": isaac}
    return name != LEVELS[0], lines, data


def last_warning(path) -> str | None:
    """pool.bat's reminder when the last benchmark was below the minimum."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return f"the last benchmark said {data['level']} ({'; '.join(data['why'])})" if data["level"] == LEVELS[0] else None
    except (OSError, ValueError, KeyError):
        return None
