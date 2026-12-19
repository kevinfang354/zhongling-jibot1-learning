from templates import frames
from pathlib import Path
import numpy as np, cv2, json
# Pixel offsets for the wrist and finger brackets in the three user-supplied frames.
# Crop away HUD, tips, lines and everything below the line through the tips.
models=[]
for i,(im,pair) in enumerate(frames()):
    cx,cy=pair.mean(axis=0).round().astype(int)
    a,b=pair-[cx,cy]
    gray=cv2.GaussianBlur(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY),(5,5),1)
    pts=[]
    for y in range([-66,-75,-84][i],11,4):
        for x in range(-60,61,4):
            if y>=x*(a[1]-b[1])/(a[0]-b[0])-12: continue
            if min(np.linalg.norm(t-[x,y]) for t in (a,b))<14:continue
            # Body, two opposing links and narrow context, no distant chess squares.
            if abs(x-y*.23) > [53,47,42][i]:continue
            if i==0 and abs(x-y*.23)<32 and y>-41:continue
            if i==2 and y<-55 and abs(x-y*.23)>24:continue
            v=int(gray[cy+y,cx+x])
            pts.append([x,y,min(145,round(v/5)*5)])
    np.random.default_rng(9).shuffle(pts)
    models.append([a.tolist(),b.tolist(),pts])
base=Path('shape_base.js').read_text(encoding='utf-8')
Path('twin_ui/jaw_shape.js').write_text(base.replace('/*MODEL*/',json.dumps(models,separators=(',',':'))),encoding='utf-8')
