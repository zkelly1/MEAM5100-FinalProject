"""Build a trial-only DLL using copies of the navigation and scoring sources."""
from pathlib import Path
import shutil

def instrument_legs(code, legs):
    mark = "            driveRevs = driveMm"
    if code.count(mark) != 1:
        raise ValueError("Naive drive calculation changed")
    code = code.replace(mark,'''            if (auto stream = std::fopen(std::getenv("TEAM12_LEGS"), "a")) {
                std::fprintf(stream, "%u,%d,%d,%.9f,%.9f\\n", millis(), origin.first, origin.second, steeringTargetHeading, driveMm);
                std::fclose(stream);
            }
'''+mark)
    import json
    code = code.replace('std::getenv("TEAM12_LEGS")', json.dumps(legs.as_posix()))
    return "#include <cstdio>\n#include <cstdlib>\n"+code


def prepare(firmware, output, trial):
    output.mkdir(parents=True, exist_ok=True)
    states = firmware.parents[2]/"src/robot/src/states"
    nav = states/"autonomous_navigate.cpp"
    goal = states/"autonomous_goal.cpp"
    build = (firmware/"build.py").read_text().replace("ROOT = Path(__file__).resolve().parent",f"ROOT = Path({str(firmware)!r})")
    build = build.replace("    configured = os.environ",f"    sources[sources.index(Path({str(nav)!r}))] = Path({str(output/nav.name)!r})\n    configured = os.environ")
    # Use absolute include paths so relative includes still resolve at the original source.
    def absolute_includes(source):
        import re
        return re.sub(r'#include "([^"]+)"', lambda m: '#include "'+(states/m[1]).resolve().as_posix()+'"',source)
    code = absolute_includes(nav.read_text())
    (output/nav.name).write_text(instrument_legs(code, output.parent/"legs.csv"))
    if trial:
        header = states/"autonomous_goal.h"
        marker = "{50, 50, 12.666667, 12.666667}"
        if header.read_text().count(marker) != 1:
            raise ValueError("Red high route changed")
        (output/header.name).write_text(absolute_includes(header.read_text()).replace(marker,"{50, 50, 14.583333, 14.583333}"))
        (output/goal.name).write_text(absolute_includes(goal.read_text()).replace(header.as_posix(),(output/header.name).as_posix()))
        build = build.replace("    configured = os.environ",f"    sources[sources.index(Path({str(goal)!r}))] = Path({str(output/goal.name)!r})\n    configured = os.environ")
        build = build.replace("    fingerprint = ", f"    dependencies.append(Path({str(output/header.name)!r}))\n    fingerprint = ")
    (output/"build.py").write_text(build)
    shutil.copyfile(firmware/"native.py", output/"native.py")

def prepare_demo(firmware, output, profile, case, demo=None):
    """Apply a recorded demonstration profile inside the simulator build directory."""
    import re

    if profile == "scoring-demo":
        simulator = prepare_demo(firmware, output, "platform-shot", demo["base_case"])
        states = output / "code/src/robot/src/states"
        for filename, edits in demo["overrides"].items():
            if filename not in ("autonomous_goal.h", "autonomous_find_cube.h", "autonomous_navigate.h"):
                raise ValueError(f"Unknown simulator calibration header {filename}")
            header = states / filename
            code = header.read_text()
            for old, new in edits:
                if code.count(old) != 1:
                    raise ValueError(f"Could not match {old} in {filename}")
                code = code.replace(old, new)
            header.write_text(code)
        if demo.get("disable_capture_timeout"):
            source = states / "autonomous_find_cube.cpp"
            code = source.read_text()
            timeout = """            // If we haven't captured the cube in time, stop and search again.
            if (millis() - captureStartMs >= FIND_CUBE_APPROACH_TIMEOUT_MS) {
                resetCubeSearch();
                break;
            }

"""
            if code.count(timeout) != 1:
                raise ValueError("Could not locate the simulator cube-approach timeout")
            source.write_text(code.replace(timeout, ""))
        return simulator

    robot = output / "code/src/robot"
    simulator = output / "code/sim/robot/firmware"
    shutil.copytree(firmware.parents[2] / "src/robot", robot, dirs_exist_ok=True)
    simulator.mkdir(parents=True, exist_ok=True)
    for name in ("native.py", "build.py", "runtime.cpp"):
        shutil.copy2(firmware / name, simulator / name)
    shutil.copytree(firmware / "include", simulator / "include", dirs_exist_ok=True)

    if profile == "low-delivery":
        # Lift earlier and approach the blue sill more slowly after the cross-field route.
        header = robot / "src/states/autonomous_goal.h"
        code = header.read_text()
        for original, tuned in (("{7409, 4573},  -4.65, 196", "{7409, 4573}, -52, 145"),
                                ("GOAL_DRIVE_RPM = 50.0f", "GOAL_DRIVE_RPM = 35.0f")):
            if code.count(original) != 1:
                raise ValueError(f"Could not locate the blue low setting {original}")
            code = code.replace(original, tuned)
        header.write_text(code)
        return simulator
    if profile == "platform-shot":
        header = robot / "src/states/autonomous_goal.h"
        goal_code = header.read_text()
        if case.startswith("naive"):
            color = case.split("-")[1]
            commands = ("        {42, 42, 2.65, 2.65},\n" if color == "red" else
                        "        {42, 42, 1.85, 1.85},\n        {42, 22, 1.0, .54},\n")
            pattern = r'(    \{"'+color+r' high", \{\n).*?(    \}\},)'
            goal_code, count = re.subn(pattern, lambda m: m[1]+commands+m[2], goal_code, flags=re.S)
            if count != 1:
                raise ValueError(f"Could not locate the {color} high route")
            header.write_text(goal_code)
            return simulator
        marker = "{3759, 6613}, -90, 110" if case == "astar-red-high" else "{5241, 6613}, -90, 110"
        target = "{3940, 6613}, -90, 110" if case == "astar-red-high" else "{5060, 6613}, -90, 110"
        if goal_code.count(marker) != 1:
            raise ValueError("Could not locate the red high approach")
        header.write_text(goal_code.replace(marker, target))
    if profile == "one-cube":
        header = robot / "src/states/autonomous_goal.h"
        code = header.read_text()
        # The first straight segment of the red route lifts earlier after the search.
        marker = '{"red low", {\n        {50, 50, 15.15, 15.15}'
        if code.count(marker) != 1:
            raise ValueError("Could not locate the red low approach")
        header.write_text(code.replace(marker, marker.replace("15.15", "14.85")))
        return simulator

    if profile in ("ramp-climb", "platform-shot"):
        header = robot / "src/states/autonomous_navigate.h"
        code = header.read_text()
        parameters = (("15", "50.0f", "16.0f", "1200.0f", "7.0f") if profile == "ramp-climb" else
                      ("12", "35.0f", "12.0f", "800.0f", "6.0f"))
        names = ("AUTO_NAV_A_STAR_SMOOTHING_FACTOR", "NAV_NAIVE_FORWARD_SPEED_RPM", "NAV_NAIVE_TURN_SPEED_RPM",
                 "NAV_NAIVE_MAX_DRIVE_MM", "NAV_NAIVE_HEADING_TOLERANCE_DEGREES")
        for name, value in zip(names, parameters, strict=True):
            code, count = re.subn(rf"({name} = )[^;]+;", lambda match: match[1] + value + ";", code)
            if count != 1:
                raise ValueError(f"Could not set simulation parameter {name}")
        header.write_text(code)
        if case.endswith("naive"):
            nav = header.with_suffix(".cpp")
            legs = output.parent / "legs.csv"
            legs.unlink(missing_ok=True)
            nav.write_text(instrument_legs(nav.read_text(), legs))
        return simulator

    distances = (210, 315, 50, 115, 95)
    speeds = ((38, 38), (18, 40), (40, 14), (-18, 18))
    if profile == "wall-circuit-fast":
        distances = (100, 200, 80, 150, 120)
        speeds = ((65, 65), (52, 65), (65, 23), (-40, 40))
    header = robot / "src/states/autonomous_wall_follow.h"
    hill, defaults = header.read_text().split("#else")
    names = ("FRONT_DISTANCE_MM", "FRONT_CLEAR_DISTANCE_MM", "SIDE_MIN_DISTANCE_MM",
             "SIDE_MAX_DISTANCE_MM", "SIDE_ACQUIRE_DISTANCE_MM")
    for name, value in zip(names, distances, strict=True):
        pattern = rf"(WALL_FOLLOWING_{name} = )\d+"
        defaults, count = re.subn(pattern, lambda match: match[1] + str(value), defaults)
        if count != 1:
            raise ValueError(f"Could not set simulation threshold {name}")
    for name, pair in zip(("FOLLOWING", "TOO_CLOSE", "FINDING_WALL", "PATH_BLOCKED"), speeds, strict=True):
        pattern = rf"(WALL_FOLLOWING_{name}_SPEED)\{{[^}}]+\}}"
        left, right = pair
        defaults, count = re.subn(pattern, lambda match: match[1] + f"{{{left:.2f}f, {right:.2f}f}}", defaults)
        if count != 1:
            raise ValueError(f"Could not set simulation speed {name}")
    header.write_text(hill + "#else" + defaults)
    return simulator
