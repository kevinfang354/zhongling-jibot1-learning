const {chromium}=require("playwright");
const assert=require('node:assert/strict'),fs=require('node:fs');
(async()=>{
 const browser=await chromium.launch({channel:'msedge',headless:true});
 try{
 const page=await browser.newPage({viewport:{width:1366,height:768}});
 let errors=[],fixture=false,freeze=false,loss=false,count=0,requests=[],frames=0;
 page.setDefaultTimeout(6500);
 page.on("pageerror",e=>errors.push(e.message));
 await page.route("**/*",async route=>{
  const r=route.request(),u=new URL(r.url());
  if(u.origin!=="http://127.0.0.1:8766"||r.method()!=="GET"){requests.push(u.pathname);return route.abort();}
  const path=u.pathname==='/'?'index.html':u.pathname.slice(1);
  if(path==='vision/frame'&&!fixture)frames++;
  if(fixture&&path==='api/vision'){
    return route.fulfill({json:{...saved,camera:44,verified:true,frame_age:0,frame:++count+5000000,stable:true,
        target:{center:[300,220],cell:"F7",grid:[5.5,6.5]},boxes:{"黄色":[[287,207,26,26]]},color:"黄色"}});
  }
  if(fixture&&path==='vision/frame'){
    if(freeze)return route.abort();
    return route.fulfill({body:Buffer.from(loss?images[1]:images[0],'base64'),contentType:'image/png'});
  }
  if(process.argv.includes("stage")&&/^[-\w]+\.(js|css|html)$/.test(path)&&fs.existsSync("twin_ui/"+path)){
    return route.fulfill({path:"twin_ui/"+path});
  }
  return route.continue();
 });
 await page.goto("http://127.0.0.1:8766/#verify",{waitUntil:"domcontentloaded"});
 await page.waitForSelector("#lpSelect:enabled");
 await page.waitForSelector("#holdVerify:visible");
 console.log("check:", await page.locator("#holdVerify").textContent());
 assert(await page.locator("#replayBtn").isDisabled());
 console.log("guard:",await page.locator("#teachHint").textContent());
 frames=0;await page.waitForTimeout(3000);console.log("camera requests over 3 s",frames);
 const stat=()=>page.evaluate(()=>['ecStatus','lpNote','lpTarget','lpTips','lpDelta','lpHelp','ecMode'].map(k=>document.getElementById(k).textContent));
 console.log("real:",await stat());
 const saved=await page.evaluate(()=>fetch('/api/vision').then(r=>r.json()));
 const images=await page.evaluate(()=>[false,true].map(hide=>{
    const c=document.createElement("canvas");c.width=640;c.height=480;const ctx=c.getContext("2d");
    ctx.fillStyle="#ddd";ctx.fillRect(0,0,640,480);ctx.fillStyle="#f5cb00";ctx.fillRect(287,207,26,26);
    for(const x of [266,334])if(!hide||x!==266){
      ctx.fillStyle="#222";ctx.fillRect(x-7,207,14,18);ctx.fillStyle="#bbb";ctx.fillRect(x-3,217,5,5);
    }
    return c.toDataURL().split(",")[1];
 }));
 fixture=true;
 await page.waitForTimeout(600);console.log("fixture start",await stat());
 await page.waitForFunction(()=>document.querySelector("#lpTarget").textContent.includes('F7'));
 await page.locator("#lpSelect").click();
 const box=await page.locator("#ecView").boundingBox();
 for(const x of [266,334])await page.mouse.click(box.x+box.width*x/640,box.y+box.height*220/480);
 await page.waitForTimeout(850);
 console.log("synthetic:",await stat());
 const diff=(await stat())[4].replace(" px","").split(" / ").map(Number);
 assert(diff.length===2&&Math.hypot(...diff)<=1.5);
 loss=true;
 await page.waitForTimeout(400);
 assert.equal((await stat())[4],"—");
 assert((await stat())[1].includes('丢失'));
 freeze=true;
 await page.waitForTimeout(700);
 assert.equal((await stat())[2],"—");
 fixture=false;
 await page.locator('#twinTab').click();
 await page.waitForSelector('#lpMini:visible');
 console.log("mini",await page.locator('#lpMiniStatus').textContent());
 await page.locator("#lpMini").click();
 await page.waitForSelector("#checkWorkspace:visible");
 await page.locator("#visionTab").click();
 await page.waitForSelector("#visionCanvas:visible");
 await page.waitForTimeout(500);
 console.log("vision",await page.locator('#visionTarget').textContent());
 console.log("errors",errors,"nonGET",requests);
 assert.equal(errors.length,0);assert.equal(requests.length,0);
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1});
