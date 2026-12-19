from pathlib import Path
import cv2, numpy as np, json
S=[
("64fcfe65-6890-4667-bd51-d3abda3bd331",272,58,(685,240),(827,194)),
("7ba8607d-5561-4fd2-bbf8-caf337390654",272,58,(711,273),(811,251)),
("0b7f4a68-70cb-49e8-b558-6538d413cc99",275,67,(750,382),(826,365))]
def frames():
 for name,x,y,a,b in S:
    file=Path('C:/Users/26766/AppData/Local/Temp')/('codex-clipboard-'+name+'.png')
    img=cv2.resize(cv2.imread(str(file))[y:y+841,x:x+1121],(640,480),interpolation=cv2.INTER_AREA)
    pair=np.rint((np.array([a,b])-[x,y])/1.752).astype(int)
    yield img,pair
if __name__=='__main__':
 for img,pair in frames():
    cx,cy=pair.mean(axis=0).round().astype(int)
    print(pair,cx,cy)
    g=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
    for j in range(-90,7,3):
        print('%3d'%j,''.join('##++=-:.    '[min(11,round(np.mean(g[cy+j:cy+j+3,cx+i:cx+i+3])/18))] for i in range(-72,72,3)))
