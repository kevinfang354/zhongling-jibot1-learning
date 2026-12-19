const assert=require("node:assert/strict"),L=require("../../twin_ui/live_pair.js");
const base={verified:true,frame_age:12,camera:0,size:[200,150],board:{vertices:[[0,0],[199,0],[199,149],[0,149]]},color:"黄色",
 stable:true,boxes:{"黄色":[[90,65,20,20]]},target:{center:[100,75],cell:"F4"}};
function fixture(dx=0,dots=false,block=true,hide=false){
 const data=new Uint8ClampedArray(200*150*4).fill(225);
 function paint(x,y,w,h,color){for(let j=y;j<y+h;j++)for(let i=x;i<x+w;i++)data.set(color,(j*200+i)*4);}
 if(block)paint(90,65,20,20,[226,198,0]);
 for(const x of [65+dx,135+dx]){
   if(hide&&x<100)continue;
   if(dots)paint(x-3,72,7,7,[255,0,255]);
   else {paint(x-7,64,14,17,[29,29,29]);paint(x-3,71,4,5,[164,164,164]);}
 }
 return {width:200,height:150,data};
}
const t=new L.Tracker();
const snap=(n,im,changes={})=>t.analyze({...base,frame:n,...changes},im,n*100);
let r=snap(1,fixture(0,true));
assert.deepEqual(r.delta,[0,0]);assert.equal(r.stable,false);
assert(!snap(1,fixture(0,true)).stable);
assert(!snap(2,fixture(0,true)).stable);
assert(snap(3,fixture(0,true)).stable);
assert.deepEqual(snap(4,fixture(5,true)).delta,[-5,0]);
assert(!snap(5,fixture(0,true,true,true)).delta);
assert(!snap(6,fixture(0,true,false)).delta);
assert(!snap(7,fixture(0,true),{verified:false}).delta);
assert(!snap(8,fixture(0,true),{frame_age:380}).delta);
assert(!snap(9,fixture(0,true),{boxes:{"黄色":[[],[]]}}).delta);
assert(!snap(10,fixture(0,true),{target:{center:[80,75]}}).delta);
assert.throws(()=>L.manual.start({...base,frame:10},fixture(),[[33,30],[133,35]],1000));
L.manual.start({...base,frame:10},fixture(),[[65,75],[135,75]],1000);
assert.deepEqual(snap(11,fixture(5)).delta,[-5,0]);
assert.deepEqual(snap(12,fixture(9)).delta,[-9,0]);
assert(!snap(13,fixture(9,false,true,true)).delta);
assert.equal(L.manual.mode,"lost");
assert(!snap(14,fixture(0,true)).delta);
L.manual.start({...base,frame:14},fixture(),[[65,75],[135,75]],1400);
assert(!snap(15,fixture(),{camera:2}).delta);
assert.equal(L.manual.mode,"lost");
L.manual.clear();
console.log('Live tests OK');
