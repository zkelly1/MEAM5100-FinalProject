"""Build a trial-only DLL using copies of the navigation and scoring sources."""
from pathlib import Path
import shutil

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
    mark = "            const double driveRevs = driveMm"
    if code.count(mark) != 1:
        raise ValueError("Naive drive calculation changed")
    code = code.replace(mark,'''            if (auto stream = std::fopen(std::getenv("TEAM12_LEGS"), "a")) {
                std::fprintf(stream, "%u,%d,%d,%.9f,%.9f\\n", nowMs, origin.first, origin.second, steeringTargetHeading, driveMm);
                std::fclose(stream);
            }
'''+mark)
    import json
    code = code.replace('std::getenv("TEAM12_LEGS")', json.dumps((output.parent/"legs.csv").as_posix()))
    (output/nav.name).write_text("#include <cstdio>\n#include <cstdlib>\n"+code)
    if trial:
        header = states/"autonomous_goal.h"
        marker = "{50, 50, 15200}"
        if header.read_text().count(marker) != 1:
            raise ValueError("Red high route changed")
        (output/header.name).write_text(absolute_includes(header.read_text()).replace(marker,"{50, 50, 17500}"))
        (output/goal.name).write_text(absolute_includes(goal.read_text()).replace(header.as_posix(),(output/header.name).as_posix()))
        build = build.replace("    configured = os.environ",f"    sources[sources.index(Path({str(goal)!r}))] = Path({str(output/goal.name)!r})\n    configured = os.environ")
        build = build.replace("    fingerprint = ", f"    dependencies.append(Path({str(output/header.name)!r}))\n    fingerprint = ")
    (output/"build.py").write_text(build)
    shutil.copyfile(firmware/"native.py", output/"native.py")
