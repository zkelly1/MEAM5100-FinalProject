"""Render measured Webots trajectories and firmware plans from record_performance.py."""
import csv
import json
import math
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
from record_performance import OUT, nav_goals

MEDIA = Path(__file__).resolve().parents[4]/"media/performance"
MEDIA.mkdir(parents=True, exist_ok=True)
INK, BLUE, GREEN, GOLD = "#182831", "#1778be", "#09876e", "#e99720"

def font(size):
    for family in ("segoeui.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(family,size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)

H, B, S = font(23),font(16),font(14)
def field_xy(raw):
    return ((raw[0]-4500)*3.6576/7000, (raw[1]-4500)*1.524/7000)

def route(row):
    ids = row["data"]["navigator"]["path"]
    width, units = row["grid"]
    center = 1000 + units // 2
    return [field_xy([min(8000,center+units*(i%width)), min(8000,center+units*(i//width))])
            for i in ids if 0 <= i < width*width]

def draw_view(size,center,scale,rows,i,case,leg):
    im = Image.new("RGB",size,"#d6dfe0")
    d = ImageDraw.Draw(im)
    def point(x,y):
        return (round(size[0]/2+(x-center[0])*scale),round(size[1]/2-(y-center[1])*scale))
    def box(x,y,w,h,color,outline=None):
        d.rectangle([point(x-w/2,y+h/2),point(x+w/2,y-h/2)],fill=color,outline=outline)
    def line(points,color,width=2):
        if len(points)>1:
            d.line([point(x,y) for x,y in points],fill=color,width=width)
    def dot(x,y,r,color):
        a,b=point(x,y)
        d.ellipse((a-r,b-r,a+r,b+r),fill=color)
    box(0,0,3.6576,1.524,"#faf7ed","#9eaaab")
    if case!="wall":
        box(0,.514,2.82,.495,"#e3dfd1")
        box(0,.514,.9144,.495,"#d3d0c1")
        for side,color in ((-1,"#bc5659"),(1,"#4b86af")):
            box(side*.38735,.200025,.1397,.13335,color)
            box(side*.38735,.200025,.119,.113,"#f5f1dd")
            box(side*1.822,0,.014,.127,color)
        line([(-1.41,.273),(1.41,.273)],"#a49985",2)
        if case not in ("wall-medium","wall-hard"):
            dot(0,-.3302,max(2,round(.0762*scale)),"#b25947")
        if case=="wall-hard":
            box(-1.721,-.330,.178,.178,"#608476")
            box(-.864,-.591,.203,.305,"#647f91")
            box(-.152,-.654,.178,.178,"#647f91")
    r=rows[i]
    trail=[s["pos"][:2] for s in rows[:i+1]]
    line(trail,GREEN,3)
    if case == "wall-hard":
        u,v=point(*rows[0]["pos"][:2])
        d.ellipse((u-5,v-5,u+5,v+5),outline=INK,width=2)
        d.text((u+7,v-16),"Start",font=S,fill=INK)
    line(route(r),BLUE,3)
    if leg:
        t,x,y,bearing,length=leg
        x,y=field_xy((x,y))
        a=math.radians(bearing)
        line([(x,y),(x+length/1000*math.cos(a),y+length/1000*math.sin(a))],BLUE,3)
    if case.startswith("nav"):
        for j,g in enumerate(nav_goals(case)):
            x,y=field_xy(g)
            dot(x,y,5,"#874856" if j==min(2,r["leg"]) else "#ab999b")
            u,v=point(x,y)
            d.text((u+5,v-16),str(j+1),font=S,fill=INK)
    if case in ("stationary","moving"):
        x=-1.15 if case=="stationary" else -1.41+.045*r["t"]
        box(x,-.45,.18,.14,"#577490")
        a=r["whisker"]
        line([(x,-.38),(x-.067*math.sin(a),-.38+.067*math.cos(a))],GOLD,3)
    x,y=r["pos"][:2]
    a=r["yaw"]
    def local(f,l):
        return point(x+f*math.cos(a)-l*math.sin(a),y+f*math.sin(a)+l*math.cos(a))
    d.polygon([local(f,l) for f,l in ((.092,.071),(.092,-.071),(-.105,-.071),(-.105,.071))],fill="#253f50")
    d.line([local(0,0),local(.108,0)],fill="white",width=2)
    for j,(cx,cy,cz) in enumerate(r["cubes"]):
        if cz>-.08:
            box(cx,cy,.0508,.0508,GOLD if j==0 else "#a78bb3")
    return im

def save(frames,path,duration):
    frames[0].save(path,save_all=True,append_images=frames[1:],duration=duration,loop=0,disposal=2,optimize=True)

def render(case,rows,output_name=None,trace_dir=None):
    astar_goal = case.startswith("astar-") or (case.startswith(("active-", "one-cube")) and case.endswith("-astar"))
    legs=[]
    path=(trace_dir or OUT/case)/"legs.csv"
    if path.exists():
        with path.open() as f:
            legs=[list(map(float,row)) for row in csv.reader(f)]
    frames=[]
    stride=max(1,math.ceil(len(rows)/115))
    indices=sorted(set([*range(0,len(rows),stride),len(rows)-1]))
    for i in indices:
        r=rows[i]
        t=r["t"]
        data=r["data"]
        state=data["state"]["status"]
        nav=data["navigator"]
        leg=next((v for v in reversed(legs) if v[0]<=t*1000),None) if case.startswith("nav-") and case.endswith("naive") and nav["mode_name"] in ("Planning","FollowingPath") else None
        im=Image.new("RGB",(874,390),"#f6f8f7")
        d=ImageDraw.Draw(im)
        title=case.replace("astar","A*").replace("nav-","Navigation / ").replace("-"," ").capitalize().replace("a*","A*")
        d.text((16,8),title,font=H,fill=INK)
        d.text((677,15),f"{max(0,t-1):5.1f} s   |   Webots",font=B,fill=INK)
        d.text((16,46),"Field plan",font=S,fill=INK)
        d.text((655,46),"Around the robot",font=S,fill=INK)
        im.paste(draw_view((621,252),(0,0),163,rows,i,case,leg),(14,68))
        im.paste(draw_view((204,252),r["pos"][:2],550,rows,i,case,leg),(653,68))
        d.text((16,325),state.replace("_"," ").title()+"   /   "+nav["mode_name"],font=B,fill=INK)
        motor=data["motor"]
        hz=max(data["beacon"]["clamped_25hz"],data["beacon"]["clamped_662hz"])
        if case in ("moving","stationary"):
            val=f"Whisker {math.degrees(r['whisker']):.1f} deg"
        elif case=="stamina":
            val=f"Stamina {data['tophat']['stamina']}"
        elif case=="ramp" or case.startswith(("nav-ramp-","nav-entry-")):
            val=f"Axle height {r['pos'][2]*100:.1f} cm"
        elif astar_goal and r.get("scores"):
            goal = next(iter(r["scores"].values()))[0]
            val = f"Scored {goal}"
        elif astar_goal and state in ("FINDING_CUBE", "NAVIGATING_TO_GOAL", "SCORING"):
            bay = data["distance"]["cube_bay"]
            val = f"Cube bay {bay} mm" if isinstance(bay, (int, float)) else "Cube bay: no range"
        elif case.startswith("one-cube") and r["hits"]:
            captured = r["hits"][0]["cube"]
            scored = r.get("scores", {}).get(str(int(captured.split("_")[-1])))
            val = f"{captured.replace('_', ' ').title()} {'scored' if scored else 'captured'}"
        elif case.startswith(("turn","beacon","find","active")):
            val=f"Beacon {str(hz)+' Hz' if hz>0 else 'unread'}"
        else:
            val=f"Scoop {data['simulation']['servo_angle_degrees']['scoop']:.0f} deg"
        d.text((645,325),val,font=B,fill=INK)
        d.line((16,365,39,365),fill=GREEN,width=3)
        d.text((44,354),"Driven",font=S,fill=INK)
        d.line((115,365,138,365),fill=BLUE,width=3)
        d.text((143,354),"Firmware plan",font=S,fill=INK)
        d.rectangle((267,359,277,369),fill=GOLD)
        d.text((282,354),"Cube 01",font=S,fill=INK)
        d.text((645,354),f"Wheels {motor['leftRequestedRPM']:.0f} / {motor['rightRequestedRPM']:.0f} RPM",font=S,fill=INK)
        frames.append(im)
    save(frames,MEDIA/((output_name or case)+".gif"),100)

def render_bus():
    samples=list(csv.reader((OUT/"bus/trace.csv").open()))
    frames=[]
    for i,(ms,addr,count) in enumerate(samples):
        im=Image.new("RGB",(670,170),"#f6f8f7")
        d=ImageDraw.Draw(im)
        d.text((18,12),"Top Hat packet reports",font=H,fill=INK)
        for j in range(len(samples)):
            x=25+j*39
            d.rectangle((x,65,x+19,90),fill=GREEN if j<=i else "#d7dedd")
        d.text((18,115),f"{int(ms)/1000:.1f} s    |    Write {i+1} of 16    |    Address 0x{int(addr):02x}    |    {count} packets",font=B,fill=INK)
        frames.append(im)
    save(frames,MEDIA/"i2c.gif",260)

if __name__=="__main__":
    import sys
    folders = sys.argv[1:] or sorted(p.parent.name for p in OUT.glob("*/finish.json"))
    for folder in folders:
        if folder == "bus":
            continue
        source = OUT / folder
        metadata = source / "recording.json"
        run = json.loads(metadata.read_text()) if metadata.exists() else {"case": folder, "gif_name": folder}
        rows = [json.loads(line) for line in (source / "trace.jsonl").read_text().splitlines()]
        for row in rows:
            row["grid"] = run.get("grid_width", 36), run.get("grid_units", 200)
        render(run["case"], rows, run["gif_name"], source)
    if (not sys.argv[1:] or "bus" in folders) and (OUT / "bus/trace.csv").exists():
        render_bus()
