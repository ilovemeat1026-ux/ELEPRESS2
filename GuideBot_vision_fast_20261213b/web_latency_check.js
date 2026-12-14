
const $=id=>document.getElementById(id),c=$('canvas'),ctx=c.getContext('2d');let selectedRegion=null,dragStart=null;let capture=null,center=null,manualSelected=false,running=false,generation=0;
async function call(data){const response=await fetch('/api/wall',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});const r=await response.json();if(!response.ok)throw Error(r.error);return r;}
function selectionArgs(){return selectedRegion?{region:selectedRegion}:$('mode').value==='manual'?{}:{detector:'round',button_position:$('mode').value};}
function accept(r){manualSelected=r.detected&&r.depth_m!=null&&($('mode').value!=='manual'||selectedRegion!==null);$('save').disabled=!manualSelected;}
$('mode').onchange=()=>{stop();capture=null;manualSelected=false;selectedRegion=null;$('msg').textContent='模式已切换，请重新点击“选取按键”采集并核对。';};

let frameController=null;
async function latestVideo(epoch){
 let lastSequence=-1,painted=0,since=performance.now();
 const stats=$('videoStats');
 while(running&&epoch===generation){
  const started=performance.now(),controller=new AbortController();frameController=controller;
  const timer=setTimeout(()=>controller.abort(),1200);
  try{
   const response=await fetch('/wall/frame.jpg',{cache:'no-store',signal:controller.signal});
   if(!response.ok)throw Error('取帧失败 '+response.status);
   const blob=await response.blob(),elapsed=performance.now()-started;
   const sequence=Number(response.headers.get('X-Frame-Sequence'));
   const age=Number(response.headers.get('X-Result-Age-Ms'))+elapsed;
   if(!running||epoch!==generation)break;
   if(age>500){$('tracked').hidden=true;stats.textContent='画面已过期 · 请求 '+elapsed.toFixed(0)+' ms · 等待新帧';}
   else if(sequence!==lastSequence){
    const url=URL.createObjectURL(blob);
    try{
     await new Promise((resolve,reject)=>{const im=$('tracked');im.onload=resolve;im.onerror=reject;im.src=url;});
     if(!running||epoch!==generation)break;
     $('tracked').hidden=false;lastSequence=sequence;painted++;
     const now=performance.now();
     stats.textContent='浏览器实际显示 '+(painted*1000/(now-since)).toFixed(1)+' FPS · 请求 '+elapsed.toFixed(0)+' ms · 结果年龄估计 '+age.toFixed(0)+' ms';
     if(now-since>2000){since=now;painted=0;}
    }finally{URL.revokeObjectURL(url);}
   }
  }catch(e){if(running&&epoch===generation){$('tracked').hidden=true;stats.textContent='视频连接中断，正在重连';await new Promise(resolve=>setTimeout(resolve,200));}}
  finally{clearTimeout(timer);if(frameController===controller)frameController=null;}
  if(running&&epoch===generation)await new Promise(resolve=>setTimeout(resolve,16));
 }
}

let previousPaint=0;
async function show(r){const im=new Image();await new Promise((resolve,reject)=>{im.onload=resolve;im.onerror=reject;im.src='data:image/jpeg;base64,'+r.image_b64;});c.width=im.width;c.height=im.height;ctx.drawImage(im,0,0);const now=performance.now(),fps=previousPaint?1000/(now-previousPaint):0;previousPaint=now;$('msg').textContent=(r.saved?'已保存你选择的按键；点击“查看已选目标跟踪”核对。':manualSelected&&r.detected?'已选定按键，请核对红色十字位于按键中心，再确认保存。':'请在这张冻结图上拖框选中你要按的区域；自动检测框仅作候选，尚未确认保存。')+'\n相机深度：'+(r.depth_m==null?'无效':r.depth_m.toFixed(3)+' 米')+'\n'+(r.saved?'已单独保存：'+r.saved:'')+(r.sequence?'\n采集帧：'+r.sequence+' · 页面刷新约 '+fps.toFixed(1)+' 帧/秒':'');}
function stop(){running=false;frameController?.abort();$('tracked').onload=null;$('tracked').onerror=null;$('save').disabled=true;generation++;$('tracked').hidden=true;$('tracked').removeAttribute('src');c.hidden=false;}
async function load(){stop();manualSelected=false;center=null;selectedRegion=null;capture=null;try{const r=await call({action:'latest',...selectionArgs()});capture=r.capture_id;center=null;accept(r);await show(r);}catch(e){$('msg').textContent=e.message;}}
$('latest').onclick=load;$('stop').onclick=stop;
$('capture').onclick=async()=>{stop();manualSelected=false;center=null;selectedRegion=null;capture=null;$('save').disabled=true;$('capture').disabled=true;try{
 const response=await fetch('/api/freeze',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({scene:'lab'})});
 const shot=await response.json();if(!response.ok)throw Error(shot.error);
 const r=await call({action:'latest',capture_id:shot.id,...selectionArgs()});capture=shot.id;center=null;accept(r);await show(r);if(!r.detected&&$('mode').value!=='manual')$('msg').textContent='未找到唯一的上下成对圆形按钮，请调整视野或选择手动框选。';
}catch(e){$('msg').textContent=e.message;}finally{$('capture').disabled=false;}};
function point(e){const b=c.getBoundingClientRect();return [Math.max(0,Math.min(c.width,(e.clientX-b.left)*c.width/b.width)),Math.max(0,Math.min(c.height,(e.clientY-b.top)*c.height/b.height))];}
c.onpointerdown=e=>{if(running||!capture)return;dragStart=point(e);c.setPointerCapture(e.pointerId);manualSelected=false;$('save').disabled=true;};
c.onpointermove=e=>{if(!dragStart)return;const p=point(e);$('msg').textContent='正在框选：'+Math.round(Math.abs(p[0]-dragStart[0]))+' × '+Math.round(Math.abs(p[1]-dragStart[1]))+' 像素；松开确认。';};
c.onpointerup=async e=>{if(!dragStart)return;const p=point(e),a=dragStart;dragStart=null;let x=Math.min(a[0],p[0]),y=Math.min(a[1],p[1]),w=Math.abs(a[0]-p[0]),h=Math.abs(a[1]-p[1]);
if(w<12&&h<12){w=h=64;x=Math.max(0,Math.min(c.width-w,p[0]-w/2));y=Math.max(0,Math.min(c.height-h,p[1]-h/2));}
selectedRegion=[x,y,w,h];center=null;
try{const r=await call({action:'latest',capture_id:capture,region:selectedRegion});manualSelected=r.detected&&r.depth_m!=null;await show(r);$('save').disabled=!manualSelected;if(r.depth_m==null)$('msg').textContent='已选区域，但深度暂时无效；请重新采集或调整框选区域。';}catch(e){$('msg').textContent=e.message;}};
c.onpointercancel=()=>{dragStart=null;};
$('save').onclick=async()=>{if(!manualSelected){$('msg').textContent='请先在冻结图中拖框选中按键（框中心对准按键，包含边缘纹理）。';return;}try{await show(await call({action:'save',capture_id:capture,...selectionArgs(),confirmed:true}));}catch(e){$('msg').textContent=e.message;}};
$('check').onclick=()=>{stop();running=true;$('save').disabled=true;c.hidden=true;$('tracked').hidden=false;const epoch=generation;latestVideo(epoch);let previousSeq=null,previousTime=performance.now();
async function tick(){try{const response=await fetch('/api/wall/status',{cache:'no-store'}),r=await response.json();if(!response.ok)throw Error(r.error);if(!running||epoch!==generation)return;
const now=performance.now(),fps=previousSeq===null?0:(r.sequence-previousSeq)*1000/(now-previousTime);previousSeq=r.sequence;previousTime=now;
$('msg').textContent=(r.stable?'视觉已锁定：中心和深度持续稳定；不代表手臂停稳或已经接触。':r.detected?'已跟踪，正在等待画面停稳。':r.round_tracking?.prediction_used?'局部搜索中：预测仅用于找回按钮；画面继续更新。':'目标暂未找到，画面继续更新。')+'\n相机深度：'+(r.depth_m==null?'无效':r.depth_m.toFixed(3)+' 米')+'\n采集帧：'+r.sequence+' · 采集更新约 '+fps.toFixed(1)+' 帧/秒\n'+(r.reference_saved?'正在跟踪已保存的目标；若标错，请点“选取按键”重新选择。':'尚未保存目标，请点“选取按键”，拖框选中按键并确认保存。')+'\n搜索：'+(r.search_mode==='round_button_local'?'所选按钮附近跟踪':r.search_mode==='round_button_pair'?'圆形按钮对重搜':r.search_mode==='manual_template'?'手动模板':r.search_mode==='local'?'局部ROI':r.search_mode==='full_fallback'?'同帧全图补检':'全图重搜')+(r.round_tracking?' · 光流特征 '+r.round_tracking.flow_points+' · '+(r.round_tracking.measurement_valid?'当前帧有圆形边缘':'等待圆形边缘'):'')+' · 中心波动 '+(r.jitter_px??'—')+' px · 漂移 '+(r.speed_px_s??'—')+' px/s · 深度波动 '+(r.depth_span_mm??'—')+' mm\n圆形按键 / 手动区域 + 中心平滑 + 原始测量停稳检查；不控制手臂。';
}catch(e){if(running&&epoch===generation)$('msg').textContent=e.message;}if(running&&epoch===generation)setTimeout(tick,400);}tick();};
$('tracked').onclick=()=>$('capture').onclick();
$('tracked').style.cursor='crosshair';c.style.cursor='crosshair';
$('check').onclick();
