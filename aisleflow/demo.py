import csv, json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
from planner import at, route, solve, conflict, cost
from cases import CASES, floor

OUT = Path("results")
PALETTE = ["#55e4ca","#ffb566","#af9aff","#6abfff","#ed99ce","#d7ed75"]
INK = "#edf5ff"

def render(name, rows, plans, tick):
    im = Image.new("RGB", (1120, 540), "#091321")
    d = ImageDraw.Draw(im)
    def text(x,y,s,size,color=INK):
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", size)
        d.text((x,y), s, font=font, fill=color)
    text(32,20,"AisleFlow",32)
    text(230,32,name.upper(),17,"#83a4c5")
    text(955,29,f"TICK   {tick:02}",19)
    scale = min(44, 484 // len(rows[0]), 308 // len(rows))
    for side, paths in enumerate(plans):
        left = 24 + 544 * side
        d.rounded_rectangle((left,86,left+528,506),18,"#102338")
        text(left+22,104,["Independent A*","Coordinated CBS"][side],20)
        hit = conflict(paths)
        stop = hit[0][1][0] if hit else tick
        t = min(stop,tick)
        alert = bool(hit and t == stop)
        def xy(p):
            return left+264+(p[0]-(len(rows[0])-1)/2)*scale, 300+(p[1]-(len(rows)-1)/2)*scale
        for y,row in enumerate(rows):
            for x,c in enumerate(row):
                u,v = xy((x,y))
                r = scale/2-2
                d.rounded_rectangle((u-r,v-r,u+r,v+r),5,"#344e68" if c=="#" else "#162e45")
        for p,color in zip(paths,PALETTE):
            d.line([xy(q) for q in p],color,2)
            x,y = xy(p[-1])
            d.rectangle((x-7,y-7,x+7,y+7),outline=color,width=2)
        for i,p in enumerate(paths):
            x,y = xy(at(p,t))
            d.ellipse((x-14,y-14,x+14,y+14),PALETTE[i],"#091321",2)
            text(x-5,y-10,chr(65+i),14,"#091321")
        if alert:
            for i,ban in hit:
                x,y = xy(ban[2])
                d.ellipse((x-19,y-19,x+19,y+19),outline="#ff6578",width=4)
        status = f"CONFLICT {chr(65+hit[0][0])}+{chr(65+hit[1][0])}   /   TICK {stop}" if alert else ("CLEAR" if side else "IN TRANSIT")
        text(left+22,470,status,14,"#ff8190" if alert else "#64e0c8")
        text(left+350,470,f"COST   {cost(paths)}",14)
    return im

def build():
    OUT.mkdir(exist_ok=True)
    with (OUT/"scores.csv").open("w",newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["map","robots","independent_bound","first_conflict","joint_cost","makespan","expanded"])
        for name,(rows,jobs) in CASES.items():
            cells = floor(rows)
            raw = [route(cells,s,g,set()) for s,g in jobs]
            paths,n = solve(cells,jobs)
            end = max(map(len,paths))-1
            hit = conflict(raw)
            writer.writerow([name,len(jobs),cost(raw),hit[0][1][0] if hit else "",cost(paths),end,n])
            file = OUT / name.lower().replace(" ","-")
            data = dict(rows=rows,jobs=jobs,independent=raw,coordinated=paths)
            file.with_suffix(".json").write_text(json.dumps(data))
            frames = [render(name,rows,[raw,paths],t) for t in range(end+1)]
            frames[0].save(file.with_suffix(".gif"),save_all=True,append_images=frames[1:],
                           duration=[460]*end+[1700],loop=0,disposal=2)

if __name__ == "__main__":
    build()
