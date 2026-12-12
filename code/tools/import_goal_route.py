"""Turn a dashboard input recording into a naive goal route. Run with Python 3."""
import json
import math
from pathlib import Path
import re
from tempfile import NamedTemporaryFile
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

GOALS = ("red low", "blue low", "red high", "blue high")


def route_rows(recording, scale):
    if recording.get("version") != 1 or not recording.get("commands"):
        raise ValueError("Choose a version 1 dashboard recording containing manual commands.")
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("Enter positive simulated seconds per recorded second (1 for hardware).")
    segments = []
    raised = False
    for entry in recording["commands"]:
        cmd = entry["command"]
        if entry["outcome"] != "acknowledged" or cmd["state"]["requested_state_idx"] != 0:
            raise ValueError("Every input must be an acknowledged manual command.")
        arms = cmd["arms"]
        if arms.get("swing", {}).get("angleDegrees") not in (None, 0):
            raise ValueError("Naive routes support the scoop only. Keep the swing arm tucked while recording.")
        angle = arms.get("scoop", {}).get("angleDegrees")
        if angle is not None:
            if angle not in (0, 165):
                raise ValueError("Use the fully tucked or fully raised scoop position.")
            raised = angle == 165
        left, right = (cmd["motor"][side] for side in ("leftRPM", "rightRPM"))
        duration = entry["duration_ms"]
        if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (left,right,duration)) or duration < 0:
            raise ValueError("Invalid RPM or command duration.")
        if max(abs(left),abs(right)) > 75:
            raise ValueError("A recorded wheel speed exceeds the 75 RPM limit.")
        if not duration or not (left or right):
            continue
        key = left,right,raised
        if segments and segments[-1][0] == key:
            segments[-1][1] += duration
        else:
            segments.append([key,duration])
    if not segments:
        raise ValueError("The recording contains no wheel movement.")
    rows = []
    for (left,right,raised), ms in segments:
        turns = ms * scale / 60000
        lift = ", true" if raised else ""
        rows.append(f"        {{{left:g}, {right:g}, {abs(left)*turns:.6f}, {abs(right)*turns:.6f}{lift}}},")
    return rows


def replace_route(source, goal, rows):
    capacity = re.search(r"AUTONOMOUS_GOAL_NAIVE_MAX_GOAL_COMMANDS\s*=\s*(\d+)", source)
    if not capacity or len(rows) > int(capacity[1]):
        raise ValueError(f"The recording needs {len(rows)} segments. Check the route capacity in the header.")
    table = source.index("constexpr GoalRoute GOAL_ROUTES[]")
    pattern = rf'(\{{"{re.escape(goal)}",\s*\{{\n).*?(^    \}}\}},)'
    updated, count = re.subn(pattern,lambda m:m[1]+"\n".join(rows)+"\n"+m[2],source[table:],flags=re.S|re.M)
    if count != 1:
        raise ValueError(f"Expected one {goal} entry in GOAL_ROUTES.")
    return source[:table]+updated


def main():
    root = tk.Tk()
    root.title("Import a naive goal route")
    form = ttk.Frame(root,padding=16)
    form.grid(sticky="nsew")
    values = [tk.StringVar() for _ in range(2)]
    goal = tk.StringVar(value="blue low")
    scale = tk.StringVar(value="1")
    status = tk.StringVar(value="Select a recording and the route header to update.")
    preview = tk.Text(form,width=69,height=7,wrap="none")
    def choose(i):
        path = filedialog.askopenfilename(filetypes=[("Dashboard JSON","*.json")] if i==0 else [("Goal route header","*.h")])
        if path: values[i].set(path)
    for i,label in enumerate(("Dashboard recording","C++ route header")):
        ttk.Label(form,text=label).grid(row=i,column=0,sticky="w",pady=5)
        ttk.Entry(form,textvariable=values[i],width=43).grid(row=i,column=1)
        ttk.Button(form,text="Browse…",command=lambda i=i:choose(i)).grid(row=i,column=2,padx=5)
    ttk.Label(form,text="Goal to replace").grid(row=2,column=0,sticky="w")
    ttk.Combobox(form,textvariable=goal,values=GOALS,state="readonly",width=15).grid(row=2,column=1,sticky="w")
    ttk.Label(form,text="Sim seconds / recorded second").grid(row=3,column=0,sticky="w",pady=5)
    ttk.Entry(form,textvariable=scale,width=10).grid(row=3,column=1,sticky="w")
    ttk.Label(form,text="Wheel turns are estimated from RPM and duration. Pauses are omitted. Use 1 for real time.").grid(row=4,columnspan=3,sticky="w")
    preview.grid(row=5,columnspan=3,pady=8)
    def update(write=False):
        try:
            recording = json.loads(Path(values[0].get()).read_text(encoding="utf-8-sig"))
            path = Path(values[1].get())
            original = path.read_bytes()
            source = original.decode("utf-8").replace("\r\n","\n")
            rows = route_rows(recording,float(scale.get()))
            result = replace_route(source,goal.get(),rows)
            preview.delete("1.0","end")
            preview.insert("end","\n".join(rows))
            if write:
                if not messagebox.askyesno("Update route",f"Replace {goal.get()} in {path}?"): return
                if path.read_bytes() != original: raise ValueError("Header changed. Preview it again.")
                with NamedTemporaryFile(dir=path.parent,delete=False) as f:
                    temp = Path(f.name)
                    if b"\r\n" in original: result = result.replace("\n","\r\n")
                    f.write(result.encode("utf-8"))
                try: temp.replace(path)
                finally: temp.unlink(missing_ok=True)
            status.set(f"{'Wrote' if write else 'Previewing'} {len(rows)} segments for {goal.get()}.")
        except (OSError,ValueError,KeyError,TypeError) as error:
            status.set(str(error))
    ttk.Button(form,text="Preview route",command=update).grid(row=6,column=0,sticky="w")
    ttk.Button(form,text="Write route…",command=lambda:update(True)).grid(row=6,column=1,sticky="w")
    ttk.Label(form,textvariable=status,wraplength=580).grid(row=7,columnspan=3,pady=5,sticky="w")
    root.mainloop()


if __name__ == "__main__":
    main()
