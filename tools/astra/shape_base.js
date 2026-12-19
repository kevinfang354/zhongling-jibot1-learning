/* Local read-only gripper shape lookup. The three quantized sets encode the
   black link geometry above the tips. They do not sample the annotated line.
   Coordinates are estimates, not feedback for a motor controller. */
const JawShape=(()=>{
  const templates=/*MODEL*/;
  const variants=[];
  const turn=(x,y,c,s)=>[Math.round(x*c-y*s),Math.round(x*s+y*c)];
  for(const [a,b,samples] of templates){
    for(const angle of [0,-10,10,20,-20])for(const scale of [1,.88,1.12]){
      const c=scale*Math.cos(angle*Math.PI/180),s=scale*Math.sin(angle*Math.PI/180);
      const pts=samples.map(([x,y,v])=>[...turn(x,y,c,s),v]);
      const offsets=Int32Array.from(pts,([x,y])=>y*640+x);
      const values=Uint8Array.from(pts,p=>p[2]);
      const bounds=[Math.min(...pts.map(p=>p[0])),Math.max(...pts.map(p=>p[0])),
                    Math.min(...pts.map(p=>p[1])),Math.max(...pts.map(p=>p[1]))];
      variants.push({offsets,values,bounds,tips:[turn(...a,c,s),turn(...b,c,s)]});
    }
  }
  function lookup(raw,poly){
    if(raw.width!==640||raw.height!==480||poly.length!==4)return null;
    const gray=new Uint8Array(640*480),p=raw.data;
    for(let i=0,j=0;i<gray.length;i++,j+=4)
      gray[i]=Math.min(145,(p[j]+2*p[j+1]+p[j+2])>>2);
    const xx=poly.map(t=>t[0]),yy=poly.map(t=>t[1]);
    const x0=Math.max(55,Math.floor(Math.min(...xx))-24),x1=Math.min(584,Math.ceil(Math.max(...xx))+24);
    const y0=Math.max(54,Math.floor(Math.min(...yy))-45),y1=Math.min(448,Math.ceil(Math.max(...yy))+12);
    const best=[];
    for(const model of variants){
      const {bounds:[l,r,t,b],offsets,values}=model;
      const candidates=[];
      const xend=Math.min(x1,638-r),yend=Math.min(y1,478-b);
      for(let y=Math.max(y0,1-t);y<=yend;y+=3){
        for(let x=Math.max(x0,1-l);x<=xend;x+=3){
          let e=0,k=0;
          const pos=y*640+x;
          for(;k<64;k++){
            e+=Math.abs(gray[pos+offsets[k]]-values[k]);
            if(e>64*29)break;
          }
          if(k!==64)continue;
          if(candidates.length<5 || e<candidates[4].e){
            candidates.push({x,y,e});candidates.sort((a,b)=>a.e-b.e);candidates.length=Math.min(5,candidates.length);
          }
        }
      }
      for(const q of candidates){
        let winner=null;
        for(let y=Math.max(-t,q.y-3);y<=Math.min(479-b,q.y+3);y++)
          for(let x=Math.max(-l,q.x-3);x<=Math.min(639-r,q.x+3);x++){
            let e=0;
            const pos=y*640+x;
            for(let k=0;k<offsets.length;k++){
              e+=Math.abs(gray[pos+offsets[k]]-values[k]);
              if(e>offsets.length*26)break;
            }
            e/=offsets.length;
            if(e<=26&&(!winner||e<winner.e))winner={x,y,e};
          }
        if(!winner)continue;
        const {x,y}=winner;
        const tips=model.tips.map(([u,v])=>[u+x,v+y]);
        // Both rubber pads must actually be dark, including inside the predicted tip.
        if(!tips.every(([u,v])=>{
          if(u<5||u>=635||v<5||v>=475)return false;
          let dark=0;
          for(let dy=-4;dy<=4;dy++)for(let dx=-4;dx<=4;dx++)
            if(gray[(v+dy)*640+u+dx]<92)dark++;
          return dark>=32;
        }))continue;
        best.push({...winner,tips});
      }
    }
    best.sort((a,b)=>a.e-b.e);
    const hit=best[0];
    if(!hit || hit.e>14 || best.some(a=>a.e<hit.e+3&&a.tips.some(([x,y],i)=>
      Math.hypot(x-hit.tips[i][0],y-hit.tips[i][1])>11)))return null;
    return hit;
  }
  return {lookup};
})();
if(typeof module!=="undefined")module.exports=JawShape;




