"""Export a self-contained, read-only browser viewer for a saved occupancy map."""
import argparse
import base64
import json
import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from pi5_map_plan_check import load_map


PAGE = """<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Kenny · Map Clearance</title>
<style>
* { box-sizing: border-box; }
body { margin: 0 auto; padding: 22px; max-width: 1220px; background: #101923; color: #eef6ff;
       font: 16px system-ui, sans-serif; }
h1 { margin: 0 0 6px; }
p { margin: 8px 0; }
.sub { color: #b5c7d8; }
.bar { display: flex; flex-wrap: wrap; gap: 8px; margin: 14px 0; align-items: center; }
button { padding: 7px 12px; background: #223850; color: white; border: 1px solid #58728e;
         border-radius: 6px; cursor: pointer; font: inherit; }
button:hover { background: #304e6d; }
.legend { display: flex; flex-wrap: wrap; gap: 16px; margin: 12px 0; font-size: 14px; }
i { display: inline-block; width: 14px; height: 14px; margin-right: 5px; vertical-align: -2px;
    border: 1px solid #9cabc1; }
canvas { width: 100%; height: auto; display: block; cursor: crosshair; border: 1px solid #77869c;
         image-rendering: pixelated; }
#reading { background: #1b2b3d; padding: 11px 14px; margin: 10px 0; border-radius: 6px; }
#status { color: #b5c7d8; font-size: 14px; }
</style>
<h1>Kenny · Map Clearance</h1>
<p class="sub">Saved mapping trial · read-only · not live robot position or a driving control</p>
<div class="bar">
  <button id="start">Recorded start</button><button id="test">Tested waypoint</button>
  <button id="zoom">Zoom to mapped area</button><button id="all">Full map</button>
  <button id="frontiers" aria-pressed="false">Show exploration boundaries</button>
</div>
<div class="legend">
  <span><i style="background:#596778"></i>Unknown · not surveyed</span>
  <span><i style="background:#101820"></i>Occupied</span>
  <span><i style="background:#d29b46"></i>Free, below margin</span>
  <span><i style="background:#459e78"></i>Free, meets margin</span>
  <span><i style="background:#8ae4ff"></i>Exploration boundary (when shown)</span>
</div>
<canvas id="map" width="1000" height="600" aria-label="Saved occupancy map"></canvas>
<p id="reading" role="status"></p>
<p id="status"></p>
<script>
const m = __MAP_DATA__;
const canvas = document.getElementById('map');
const ctx = canvas.getContext('2d');
const raster = document.createElement('canvas');
raster.width = m.width; raster.height = m.height;
const rasterCtx = raster.getContext('2d');
const base = rasterCtx.createImageData(m.width, m.height);
const frontiers = [];
const rawClass = atob(m.classes), rawDistance = atob(m.distance_mm);
const clearance = n => (rawDistance.charCodeAt(n*2) + 256*rawDistance.charCodeAt(n*2+1)) / 1000;
const names = ['Unknown', 'Occupied', 'Free'];
const colors = [[89,103,120], [16,24,32], [210,155,70], [69,158,120]];
let bounds = [m.width, m.height, 0, 0];
for (let n=0; n<rawClass.length; n++) {
  const cls = rawClass.charCodeAt(n);
  if (cls === 2) {
    const col = n % m.width, row = Math.floor(n/m.width);
    bounds = [Math.min(bounds[0],col), Math.min(bounds[1],row),
              Math.max(bounds[2],col+1), Math.max(bounds[3],row+1)];
    if ((col>0 && rawClass.charCodeAt(n-1)===0) || (col+1<m.width && rawClass.charCodeAt(n+1)===0) ||
        (row>0 && rawClass.charCodeAt(n-m.width)===0) || (row+1<m.height && rawClass.charCodeAt(n+m.width)===0))
      frontiers.push([col,row]);
  }
  base.data.set([...colors[cls === 2 && clearance(n) >= m.margin ? 3 : cls], 255], n*4);
}
rasterCtx.putImageData(base,0,0);
const start = {xy:m.start, label:'Recorded start', color:'#ff8799'};
const test = m.test && {xy:m.test, label:'Tested waypoint', color:'#8ae4ff'};
let view = [0,0,m.width,m.height], selected = start, display, showFrontiers = false;
const pixel = ([x,y]) => [(x-m.origin[0])/m.res, m.height-(y-m.origin[1])/m.res];
function marker(point, dx, dy, scale) {
  const pix = pixel(point.xy);
  if (pix[0]<view[0] || pix[0]>view[2] || pix[1]<view[1] || pix[1]>view[3]) return;
  const x = dx + (pix[0]-view[0])*scale, y = dy + (pix[1]-view[1])*scale;
  ctx.strokeStyle=point.color; ctx.lineWidth=2; ctx.setLineDash([5,4]);
  if (point===selected) {
    ctx.beginPath(); ctx.arc(x,y, m.margin/m.res*scale, 0, Math.PI*2); ctx.stroke();
  }
  ctx.setLineDash([]); ctx.fillStyle=point.color;
  ctx.beginPath(); ctx.arc(x,y,5,0,Math.PI*2); ctx.fill();
  ctx.font='bold 13px system-ui';
  ctx.lineWidth=3; ctx.strokeStyle='#101923'; ctx.strokeText(point.label,x+9,y-8);
  ctx.fillText(point.label,x+9,y-8);
}
function draw() {
  const w=view[2]-view[0], h=view[3]-view[1];
  const scale=Math.min(canvas.width/w,canvas.height/h);
  const dx=(canvas.width-w*scale)/2, dy=(canvas.height-h*scale)/2;
  display={dx,dy,scale,w,h};
  ctx.fillStyle='#243244'; ctx.fillRect(0,0,canvas.width,canvas.height);
  ctx.imageSmoothingEnabled=false;
  ctx.drawImage(raster,view[0],view[1],w,h,dx,dy,w*scale,h*scale);
  if (showFrontiers) {
    ctx.fillStyle='#8ae4ff';
    for (const [col,row] of frontiers)
      if (col>=view[0] && col<view[2] && row>=view[1] && row<view[3])
        ctx.fillRect(dx+(col-view[0])*scale,dy+(row-view[1])*scale,scale,scale);
  }
  marker(start,dx,dy,scale);
  if (test) marker(test,dx,dy,scale);
  if (selected!==start && selected!==test) marker(selected,dx,dy,scale);
  const [a,b]=pixel(selected.xy);
  const c=Math.floor(a), r=Math.ceil(b)-1;
  const inside=c>=0 && r>=0 && c<m.width && r<m.height;
  const n=r*m.width+c;
  const d=inside ? clearance(n):0;
  const cls=inside ? names[rawClass.charCodeAt(n)]:'Outside map';
  document.getElementById('reading').textContent =
    `${selected.label} · x ${selected.xy[0].toFixed(2)} m, y ${selected.xy[1].toFixed(2)} m · `+
    `${cls} · ${d.toFixed(2)} m conservative clearance · `+
    (d>=m.margin?'Meets map margin':'Below map margin');
}
document.getElementById('status').textContent =
  `Click any point to measure. Dashed circle: ${m.margin.toFixed(2)} m test margin. `+
  `${m.width} × ${m.height} cells, ${m.res.toFixed(2)} m per cell. `+
  'Unknown is a candidate for discovery, not verified free space. Blue boundaries are not driving waypoints.';
document.getElementById('start').onclick=()=>{selected=start;draw()};
document.getElementById('test').disabled=!test;
document.getElementById('test').onclick=()=>{if(test){selected=test;draw()}};
document.getElementById('all').onclick=()=>{view=[0,0,m.width,m.height];draw()};
document.getElementById('frontiers').onclick=event=>{
  showFrontiers=!showFrontiers;
  event.target.setAttribute('aria-pressed',String(showFrontiers));
  event.target.textContent=showFrontiers?'Hide exploration boundaries':'Show exploration boundaries';
  draw();
};
document.getElementById('zoom').onclick=()=>{
  if(bounds[0]>=bounds[2]) return;
  const p=10;
  view=[Math.max(0,bounds[0]-p),Math.max(0,bounds[1]-p),
        Math.min(m.width,bounds[2]+p),Math.min(m.height,bounds[3]+p)];
  draw();
};
canvas.onclick=event=>{
  const rect=canvas.getBoundingClientRect();
  const col=((event.clientX-rect.left)*canvas.width/rect.width-display.dx)/display.scale;
  const row=((event.clientY-rect.top)*canvas.height/rect.height-display.dy)/display.scale;
  if(col<0 || row<0 || col>=display.w || row>=display.h) return;
  selected={xy:[m.origin[0]+(view[0]+col)*m.res,m.origin[1]+(m.height-view[1]-row)*m.res],
            label:'Selected point',color:'#ffffff'};
  draw();
};
document.getElementById('zoom').click();
draw();
</script></html>
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--margin", type=float, default=0.30)
    parser.add_argument("--start", type=float, nargs=2, default=(0, 0))
    parser.add_argument("--test", type=float, nargs=2)
    args = parser.parse_args()
    if not all(map(math.isfinite, (args.margin, *args.start, *(args.test or ())))) or args.margin <= 0:
        parser.error("margin must be positive and all coordinates finite")
    check = load_map(args.map, args.margin)
    meta = yaml.safe_load(args.map.read_text())
    pixels = cv2.imread(str(args.map.parent / meta["image"]), cv2.IMREAD_UNCHANGED)
    p_occ = pixels / 255.0 if meta["negate"] else 1 - pixels / 255.0
    classes = np.select([p_occ > meta["occupied_thresh"], p_occ < meta["free_thresh"]], [1, 2], 0).astype(np.uint8)
    distances = np.clip((check.distance - math.sqrt(2)*check.res)*1000, 0, 65535).astype("<u2")
    data = {
        "origin": [check.ox, check.oy], "res": check.res, "margin": args.margin,
        "width": check.width, "height": check.height, "start": args.start, "test": args.test,
        "classes": base64.b64encode(classes.tobytes()).decode(),
        "distance_mm": base64.b64encode(distances.tobytes()).decode(),
    }
    args.output.write_text(PAGE.replace("__MAP_DATA__", json.dumps(data)), encoding="utf-8")


if __name__ == "__main__":
    main()
