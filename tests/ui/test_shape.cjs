const J=require("../../twin_ui/jaw_shape.js");
global.JawShape=J;
const Live=require("../../twin_ui/live_pair.js"),assert=require("node:assert/strict");
const cases=JSON.parse(require("fs").readFileSync(0,"utf8"));
const poly=[[158,79],[361,40],[410,328],[206,365]];
for(const [encoded,pair,name] of cases){
  const raw={data:Buffer.from(encoded,"base64"),width:640,height:480};
  const start=performance.now(),out=J.lookup(raw,poly);
  const err=pair&&out?Math.max(...pair.map(([x,y],i)=>Math.hypot(x-out.tips[i][0],y-out.tips[i][1]))):null;
  console.log(name,Math.round(performance.now()-start)+"ms",JSON.stringify(out),err);
  assert(pair ? (err!==null && err<=3) : !out);
  const tracker=new Live.Tracker();
  const see=(frame,raw)=>tracker.analyze({verified:true,frame_age:8,camera:0,size:[640,480],board:{vertices:poly},frame,color:'黄色'},raw,frame*130);
  assert(!see(1,raw).tips);
  const r=see(2,raw);
  if(pair){
    assert(r.tips&&r.source==="外形估计");
    assert(!see(3,{...raw,data:Buffer.alloc(raw.data.length,230)}).tips);
  }else assert(!r.tips);
}
