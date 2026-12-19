import base64,cv2,numpy as np,subprocess,json
from templates import frames
def test(image, pair=None,name=""):
    rgb=cv2.cvtColor(image,cv2.COLOR_BGR2RGBA)
    return [base64.b64encode(rgb).decode('ascii'),None if pair is None else pair.tolist(),name]
cases=[]
for img,pts in frames():
    # Suppress colored UI and white line, replace by local estimates for stress testing only.
    mask=np.zeros(img.shape[:2],np.uint8)
    for pt in pts:
        cv2.circle(mask,tuple(pt),9,255,4)
        cv2.circle(mask,tuple(pt),2,255,-1)
    cv2.line(mask,*pts,255,3)
    mid=tuple(pts.mean(axis=0).round().astype(int))
    cv2.line(mask,mid,(300,221),255,4)
    cv2.circle(mask,mid,9,255,-1)
    clean=cv2.inpaint(img,mask,3,cv2.INPAINT_TELEA)
    cases.append(test(clean,pts,'screen_masked'))
    mat=np.float32([[1,0,22],[0,1,51]])
    cases.append(test(cv2.warpAffine(clean,mat,(640,480)),pts+[22,51],'shift'))
    cases.append(test(cv2.convertScaleAbs(clean,alpha=.93,beta=6),pts,'light'))
    occluded=clean.copy()
    cv2.circle(occluded,tuple(pts[0]),19,(177,175,145),-1)
    cases.append(test(occluded,None,'lost'))
yy,xx=np.indices((480,640))
cases.append(test(cv2.cvtColor(np.uint8(35+((xx//23+yy//23)%2)*185),cv2.COLOR_GRAY2BGR),None,'chess'))
subprocess.run(['node','tests/ui/test_shape.cjs'],input=json.dumps(cases),text=True,check=True)
