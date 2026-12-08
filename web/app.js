'use strict';
const $=id=>document.getElementById(id);let state=null,online=false,pending=false,tab='mapping',mapImage=null,imageKey='',mapKey='',routeIds=[],editingRoute='',routeDirty=false,picking=false,pickingMode='goal',goalDrag=null,lastToast='',toastTimer=null;
let center={x:0,y:0},scale=40,manualView=false,lastCloudBounds=null,lastSceneMode=null;
const canvas=$('mapCanvas'),ctx=canvas.getContext('2d'),wrap=$('canvasWrap');
let routeSelectionLoaded=false;
let mappingDisplay='floor';
const phrases={
 'stale_joints':'关节反馈过期',
 'Waiting for valid localization':'等待有效定位','Joint feedback missing or stale':'关节反馈缺失或过期',
 'No joint sample near pose receipt time':'等待可配对的关节数据','Wait for stationary head/waist feedback':'请保持头部和腰部固定',
 'Head/waist moved; stop and hold before draft capture':'头部或腰部正在移动，请固定后再记录',
 'Hold position and heading for 3 seconds':'请停稳并保持朝向约 3 秒','Body pose is moving or localization is unstable':'机体仍在移动，或定位尚不稳定',
 'Stationary draft ready; physical/time calibration still unverified':'已停稳，可记录当前草稿点位',
 'Insufficient scene geometry for global search':'有效场景不足，请让雷达朝前、移除遮挡',
 'No verified global candidate':'尚未找到可靠匹配，请保持雷达朝向室内场景',
 'Ambiguous global matches; observe more distinct geometry':'场景存在相似位置，请观察更有辨识度的区域',
 'Global candidate found; confirming on new scans':'已找到候选位置，正在连续确认',
 'Map-to-odometry transform stale':'定位变换已过期','Waiting for time-matched live cloud':'等待时间匹配的实时点云',
 'No connected route through observed free ground':'没有可通行的连通路径',
 'Start lacks clearance (sensor position is not body center)':'起点附近间隙不足，需检查近身回波和未知区域',
 'Goal is unknown, occupied or lacks clearance':'目标处于未知区域、障碍内或间隙不足',
 'Point is used by a route; update route first':'该点位被路线引用，请先修改路线顺序',
 'Capture map mismatch':'采点数据与当前地图不一致','Body calibration/time validation incomplete; only explicit --draft capture is available':'机体定位尚未验收，目前只能记录草稿',
 'Route references an unknown point':'路线包含不存在的点位','Route needs a name and ordered points':'请填写路线名称并添加停靠点位',
 'Invalid arrival tolerances':'位置或朝向容差超出范围','Cloud and odometry have inconsistent clocks':'点云和位姿时间不一致，等待传感器恢复',
 'Local tracking failed; restarting global search':'定位跟踪丢失，正在重新搜索',
 'Sensor data stale':'传感器数据已过期','Registration result expired':'定位结果已过期',
 'Curved trial corridor blocked':'行进通道检测到障碍，已安全停车',
 'Goal stopping corridor blocked during coast':'终点滑行净空受阻，已安全停车',
 'writer_or_controller_deadline':'控制周期超时，已触发安全停车',
 'Curved trial heading limit exceeded':'航向偏差超限，已安全停车',
 'Curved trial cross-track limit exceeded':'横向偏离路线超限，已安全停车',
 'Continuous initial turn deadline reached':'原地转向超时，请检查周围空地后重试',
 'Stopped too close for a verified gait restart and outside arrival tolerance':'停点距目标在 0.4–1.0 米短距死区内，需人工微调或重新选点'};
function translate(text){if(!text)return '';return phrases[text]||text;}
function el(tag,cls,text){const node=document.createElement(tag);if(cls)node.className=cls;if(text!==undefined)node.textContent=text;return node;}
function toast(text,error=false){const node=$('toast');node.textContent=translate(text);node.classList.toggle('error',error);node.hidden=false;clearTimeout(toastTimer);toastTimer=setTimeout(()=>node.hidden=true,error?6500:3500);}
function uid(){return typeof globalThis.crypto?.randomUUID==='function'?globalThis.crypto.randomUUID():Date.now().toString(36)+Math.random().toString(36).slice(2);}
async function parseJsonSafe(response){
 const text=await response.text();
 try{return text?JSON.parse(text):{};}catch{return {error:`服务返回异常（HTTP ${response.status}）`};}
}
async function send(action,payload={}){if((pending&&!['navigation/stop','navigation/finish','navigation/end_qa','navigation/continue','gesture/stop','voice/stop','route/recommendation_dismiss','tour/stop_confirm_dismiss'].includes(action))||!online)return;if(action.startsWith('route/')&&!['route/recommend','route/recommendation_dismiss'].includes(action)||(action.startsWith('point/')&&!['point/update_script','point/perform'].includes(action))||['navigation/start','navigation/check'].includes(action)||action==='goal/preview'||action.startsWith('simulation/')&&!['simulation/pause','simulation/stop'].includes(action)){const map=state.route_map;payload={...payload,map_context:map?{key:map.key,map_id:map.map_id,map_version:map.map_version}:null};}pending=true;updateButtons();try{const response=await fetch('/api/action',{method:'POST',headers:{'Content-Type':'application/json','X-CSRF-Token':state.csrf,'Idempotency-Key':uid()},body:JSON.stringify({action,payload})});const data=await parseJsonSafe(response);if(!response.ok)throw Error(data.error||'操作未提交');await poll();}catch(error){toast(error.message,true);}finally{pending=false;updateButtons();}}
let lastReceived=0,wasOffline=false;
function disconnected(){if(online)wasOffline=true;online=false;state=null;$('connection').textContent='连接已断开';$('liveBadge').className='live-badge offline';$('onlineDot').className='';$('updatedAt').textContent='请检查与机器人之间的网络';$('poseText').textContent='连接断开，位置已隐藏';$('topLocPill').hidden=true;$('topVoicePill').hidden=true;for(const id of ['tabDotMapping','tabDotLocalization','tabDotRoutes','tabDotInteraction'])dot(id,'tab-indicator');renderRouteGate();updateButtons();draw();}
async function poll(){const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),4000);try{const response=await fetch('/api/state',{cache:'no-store',signal:controller.signal});if(!response.ok)throw Error('状态连接失败');state=await response.json();const recovered=wasOffline&&!online;online=true;wasOffline=false;lastReceived=Date.now();render();if(recovered)toast('已重新连接到机器人');}catch(error){disconnected();}finally{clearTimeout(timer);}}
setInterval(()=>{if(online&&Date.now()-lastReceived>3500)disconnected();},500);
const subtabs={routes:'nav',interaction:'voice'};
function switchSubtab(group,name){
 subtabs[group]=name;
 for(const btn of document.querySelectorAll(`[data-subtab-group="${group}"]`))btn.classList.toggle('active',btn.dataset.subtab===name);
 for(const panel of document.querySelectorAll(`[id^="subpanel-${group}-"]`))panel.hidden=panel.id!==`subpanel-${group}-${name}`;
 if(group==='interaction'&&name==='voice')refreshVoiceLog();
}
for(const btn of document.querySelectorAll('[data-subtab-group]')){
 btn.addEventListener('click',()=>switchSubtab(btn.dataset.subtabGroup,btn.dataset.subtab));
}
function switchTab(name){tab=name;for(const button of document.querySelectorAll('[data-tab]'))button.classList.toggle('active',button.dataset.tab===name);for(const section of document.querySelectorAll('.panel-page'))section.hidden=section.id!=='page-'+name;if(name!=='localization')setPicking(false);if(name==='interaction'&&subtabs.interaction==='voice')refreshVoiceLog();}
for(const button of document.querySelectorAll('[data-tab]'))button.addEventListener('click',()=>switchTab(button.dataset.tab));
function runtimeActive(){return Boolean(state?.runtime?.active);}
function busy(){return pending||Boolean(state?.jobs.some(job=>job.state==='queued'||job.state==='running'));}
function routeSimulation(){return tab==='routes'&&state?.routes_ready&&state?.simulation?.map===state?.selected?state.simulation:null;}
function firstStationStatus(){
 const route=activeRoute(),pts=state?.points||[];
 if(!route||!route.point_ids?.length)return {known:false,ready:false,dist:Infinity,name:'1 号点'};
 const p1=pts.find(p=>p.id===route.point_ids[0]);
 const pose=(state?.body&&Number.isFinite(state.body.x))?state.body:(state?.scene?.pose&&Number.isFinite(state.scene.pose.x)?state.scene.pose:null);
 if(!p1||!pose)return {known:false,ready:false,dist:Infinity,name:p1?.name||'1 号点'};
 const dist=Math.hypot(pose.x-p1.x,pose.y-p1.y);
 return {known:true,ready:dist<=1.0,dist,name:p1.name||'1 号点'};
}
function updateButtons(){const disabled=!online||busy(),active=runtimeActive(),kind=state?.runtime?.kind;
 $('startMapping').disabled=disabled||active;$('stopMapping').disabled=disabled||!active||kind!=='mapping';
 $('startLocalization').disabled=disabled||active||!state?.selected;$('stopLocalization').disabled=disabled||!active||kind!=='localization';
 $('pickInitialPose').disabled=disabled||!state?.selected||!(active&&kind==='localization'||Boolean(state?.localization));
 $('recordPoint').disabled=disabled||!state?.capture_ready||activeRoute()?.status!=='recording'||routeDirty;$('pickGoal').disabled=disabled||!state?.localized;
 $('mapSelect').disabled=disabled||active;$('exportMap').disabled=disabled||!state?.selected;
 $('importMap').disabled=disabled||active;$('saveRoute').disabled=disabled||!activeRoute()||routeIds.length===0;
 $('routeSelect').disabled=disabled;$('createRoute').disabled=disabled||!state?.selected||!$('routeName').value.trim();
 $('resumeRoute').disabled=disabled||!activeRoute();$('resumeRoute').hidden=!activeRoute()||activeRoute().status==='recording';
 $('addStop').disabled=disabled||!activeRoute()||!state?.points?.length;$('pointPicker').disabled=disabled||!state?.points?.length;
 const finish=state?.tour_finish,finishActive=finish&&['STOPPING','VERIFYING_STOP','FAREWELL'].includes(finish.state);
 const navActive=Boolean(state?.navigation?.active),navReady=!finishActive&&!disabled&&state?.navigation_ready&&activeRoute()?.status!=='recording'&&Boolean(activeRoute())&&!routeDirty;
 const attended=$('navigationAttended').checked,fs=firstStationStatus(),isFullRoute=$('navigationTarget').value==='route';
 const needStageFirst=isFullRoute&&fs.known&&!fs.ready;
 $('goFirstStation').disabled=!navReady||!attended;
 $('goFirstStation').className=(needStageFirst?'primary':'secondary')+' wide';
 $('startNavigation').disabled=!navReady||!attended||needStageFirst;
 $('startNavigation').className=(needStageFirst?'secondary':'primary')+' wide';
 $('checkNavigation').disabled=!navReady;
 if(state?.navigation_ready&&activeRoute()?.status!=='recording'&&!navActive&&!finishActive&&!['STOPPED','ERROR','ABORTED'].includes(state?.navigation?.state)){
  if(needStageFirst)$('navigationReason').textContent=`请先点击「① 先前往 1 号点就位」（当前距「${fs.name}」${fs.dist.toFixed(1)} m），到位后再开始正式导览`;
  else if(isFullRoute&&fs.known&&fs.ready)$('navigationReason').textContent=`已就位于「${fs.name}」（距起点 ${fs.dist.toFixed(2)} m），确认通道安全后点击「② 开始正式导览」`;
 }
 $('navigationTarget').disabled=disabled||navActive;$('navigationAttended').disabled=disabled||navActive;$('arrivalMode').disabled=disabled||navActive;$('navigationController').disabled=disabled||navActive;
 const controls=navigationControls(state?.navigation,state?.station_wait,finishActive,online);
 $('finishTour').hidden=!controls.finishVisible;$('finishTour').disabled=controls.finishDisabled;$('finishTour').textContent=finishActive?finish.reason:'提前结束并欢送';
 $('stopNavigation').hidden=!controls.stopVisible;$('stopNavigation').disabled=!online;
 const qaActive=Boolean(state?.tour_qa_active||state?.navigation?.state==='QA_ACTIVE'),stationWaiting=Boolean(state?.station_wait);
 $('endTourQa').hidden=!controls.continueVisible;$('endTourQa').disabled=controls.continueDisabled;$('endTourQa').textContent=controls.failed?'任务已中止，请重新开始':'继续导览';
 for(const node of document.querySelectorAll('[data-operation-button]'))node.disabled=disabled||node.dataset.extraDisabled==='true';
 const sim=state?.simulation;
 $('simulateRoute').disabled=disabled||!activeRoute()||activeRoute().status==='recording'||routeDirty||kind==='mapping';
 $('pauseSimulation').hidden=!sim||!sim.running;$('pauseSimulation').disabled=disabled;
 $('resumeSimulation').hidden=!sim||sim.running||['COMPLETED','ERROR'].includes(sim.state);$('resumeSimulation').disabled=disabled;
 $('stopSimulation').hidden=!sim;$('stopSimulation').disabled=disabled;
 const obstacleDisabled=disabled||!sim||!state?.routes_ready||['COMPLETED','ERROR'].includes(sim.state);
 $('addSimObstacle').disabled=obstacleDisabled;$('addSimPerson').disabled=obstacleDisabled;$('clearSimObstacles').disabled=obstacleDisabled||!sim?.obstacles?.length;
 if(sim){for(const id of ['recordPoint','saveRoute','resumeRoute','createRoute','addStop','pointPicker','routeSelect'])$(id).disabled=true;for(const node of document.querySelectorAll('#routeStops button,#pointsList button'))node.disabled=true;}
 if(!state?.routes_ready){for(const node of document.querySelectorAll('#routeEditor button,#routeEditor input,#routeEditor select'))node.disabled=true;}
 else{for(const node of document.querySelectorAll('#routeEditor input'))node.disabled=disabled;}
 if(navActive||finishActive){for(const node of document.querySelectorAll('#routeEditor button,#routeEditor input,#routeEditor select'))node.disabled=true;for(const id of ['mapSelect','importMap','startMapping','stopMapping','startLocalization','stopLocalization','resetOdin'])$(id).disabled=true;}
 $('exitGateSimulation').hidden=!sim;$('exitGateSimulation').disabled=disabled;
 $('openMapRoutes').disabled=disabled||!state?.routes_ready;
 const resetBlocked=disabled||!state?.odin?.reset_allowed;
 $('odinStationary').disabled=resetBlocked;$('resetOdin').disabled=resetBlocked||!$('odinStationary').checked;
 const inter=state?.interaction||{},vActive=Boolean(inter.voice_active),gActive=Boolean(inter.gesture_active);
 $('startVoice').disabled=disabled||vActive;$('stopVoice').disabled=!online||!vActive;
 $('captureVoiceNoise').disabled=disabled||vActive||gActive||navActive||qaActive;
 $('saveVoiceConfig').disabled=disabled;$('resetVoiceConfig').disabled=disabled;
 $('quickZenativeEnabled').disabled=disabled;
 $('speakNow').disabled=disabled||gActive;$('runGesture').disabled=disabled||gActive||navActive;
 $('runUltraman').disabled=disabled||gActive||navActive;
 $('runGestureLoop').disabled=disabled||gActive||navActive;$('stopGesture').disabled=!online||!gActive;
 $('gestureSelect').disabled=disabled||gActive;
 $('qaModalStartDirect').disabled=disabled||vActive||qaActive;
 $('qaModalStartWake').disabled=disabled||vActive||qaActive;
 $('qaModalEndAll').disabled=!online||(!vActive&&!stationWaiting);
}
function dot(id,kind){$(id).className=kind||'';}
function selected(){return state?.maps.find(map=>map.id===state.selected);}
function activeRoute(){return state?.routes.find(route=>route.name===editingRoute);}
function rememberRoute(){try{localStorage.setItem('embuddy.route.'+state.selected,editingRoute);}catch{}}
function renderRouteGate(){const ready=Boolean(online&&state?.routes_ready),map=state?.route_map;
 $('routeEditor').hidden=!ready;$('routePrerequisite').hidden=ready;
 $('routeMapName').textContent=map?'当前地图：'+map.name:'尚未选择地图';
 $('routeMapState').textContent=ready?`已定位 · 此地图有 ${state.routes.length} 条路线`:'先选择地图并完成定位，再管理该地图的路线';
 $('routeGateTitle').textContent=!online?'等待连接机器人':!map?'先选择地图':'当前地图尚未完成定位';
 $('routeGateDetail').textContent=!online?'连接恢复后重新检查地图和定位。':map?'请到定位页完成这张地图的定位。已有路线和未完成的采点进度都会保留。':'在定位页选择一张已保存的地图，并开启自动定位。';
}
$('goToLocalization').addEventListener('click',()=>switchTab('localization'));
$('openMapRoutes').addEventListener('click',()=>switchTab('routes'));
$('exitGateSimulation').addEventListener('click',()=>send('simulation/stop'));
function defaultRouteName(routes,remembered,missionRoute){
 if(routes.some(r=>r.name===remembered))return remembered;
 if(routes.some(r=>r.name===missionRoute&&r.status!=='recording'))return missionRoute;
 return [...routes].reverse().find(r=>r.status==='recording')?.name||routes.find(r=>r.status==='saved'||!r.status)?.name||'';
}
function navigationControls(nav,waiting,finishActive,online){
 const real=Boolean(nav?.execute),active=Boolean(nav?.active),failed=real&&!active&&['STOPPED','ERROR','CANCELLED','ABORTED'].includes(nav?.state);
 return {stopVisible:real||Boolean(finishActive),finishVisible:real||Boolean(finishActive),
         finishDisabled:!online||!active||Boolean(finishActive),continueVisible:Boolean(waiting)||failed,
         continueDisabled:!online||!waiting||!active||Boolean(finishActive),failed};
}
function syncRouteEditor(){
 if(!routeSelectionLoaded){routeSelectionLoaded=true;let remembered='';try{remembered=localStorage.getItem('embuddy.route.'+state.selected)||'';}catch{}editingRoute=defaultRouteName(state.routes,remembered,state.navigation?.route);}
 if(editingRoute&&!activeRoute()){editingRoute='';routeDirty=false;routeIds=[];}
 if(activeRoute()&&!routeDirty)routeIds=[...activeRoute().point_ids];
 if(changed('routeOptions',state.routes.map(r=>[r.name,r.status,r.point_ids.length]))){const select=$('routeSelect');select.replaceChildren();const blank=el('option','','请新建或选择路线');blank.value='';select.append(blank);for(const route of state.routes){const option=el('option','',route.name+(route.status==='recording'?' · 采集中':' · 已保存'));option.value=route.name;select.append(option);}}
 $('routeSelect').value=editingRoute;
 if(changed('routeStops',[routeIds,state.points,state.localized,Boolean(state.simulation),state.routes_ready]))renderRouteStops();
 const route=activeRoute();$('routeContext').textContent=route?(route.status==='recording'?`正在采集「${route.name}」，已记录 ${routeIds.length} 站。每采集一站自动保存草稿。`:`「${route.name}」已保存，共 ${routeIds.length} 站。可调整顺序，或继续采点。`):'先新建或选择一条路线，再开始确定点位。';
 if(changed('navigationTargets',[editingRoute,routeIds,state.points])){const select=$('navigationTarget');select.replaceChildren();const all=el('option','','按路线顺序逐站前往');all.value='route';select.append(all);routeIds.forEach((id,index)=>{const point=state.points.find(p=>p.id===id),option=el('option','',`只前往第 ${index+1} 站 · ${point?.name||id}`);option.value=String(index+1);select.append(option);if(index>0){const onward=el('option','',`从第 ${index+1} 站开始，按顺序到末站`);onward.value=`from:${index+1}`;select.append(onward);}});$('navigationAttended').checked=false;}
 $('nextStopHeading').textContent=route?'确定第 '+(routeIds.length+1)+' 站':'确定下一站';
 if(!route){$('captureStatus').textContent='等待选择路线';$('captureDetail').textContent='先新建一条路线，或选择一条已有路线。';dot('captureDot','');}
 else if(route.status!=='recording'){$('captureStatus').textContent='路线已保存';$('captureDetail').textContent='如需追加站点，点击“继续采集这条路线”。';dot('captureDot','');}
 else if(routeDirty){$('captureStatus').textContent='顺序已调整，尚未保存';$('captureDetail').textContent='请先保存路线顺序，再继续采点。';dot('captureDot','busy');}
}
let listSignatures={};function changed(key,value){const signature=JSON.stringify(value);if(listSignatures[key]===signature)return false;listSignatures[key]=signature;return true;}
function render(){const map=selected(),active=runtimeActive(),kind=state.runtime?.kind;const local=state.localization,mapping=state.mapping,body=state.body;
 $('connection').textContent=active?(kind==='mapping'?'建图任务运行中':'定位任务运行中'):'机器人已连接';$('liveBadge').className='live-badge online';$('onlineDot').className='online';$('address').textContent=location.host;$('updatedAt').textContent='最近更新 '+new Date().toLocaleTimeString('zh-CN');
 $('mapName').textContent=state.scene.mode==='mapping'?'正在采集 · 临时地图坐标':map?.name||'尚未选择地图';
 const states={GLOBAL_SEARCH:'正在全局搜索',VERIFYING:'正在确认位置',LOCALIZED:'已定位',LOST:'定位已丢失',ERROR:'定位异常',WAITING_FOR_INITIAL_POSE:'等待位置初值'};
 const unconfirmed=local?.state==='LOCALIZED'&&!state.localized;
 $('localizationStatus').textContent=state.localized?'已定位':unconfirmed?'定位尚未有效':local?states[local.state]||'等待定位数据':active&&kind==='localization'?'正在启动定位':'未定位';
 $('localizationDetail').textContent=unconfirmed?'定位结果或最新位姿尚未与当前地图同步，请等待新数据或重新定位。':translate(local?.reason)||(state.localized?'当前位置已确认，可查看此地图的路线、遥控采点或预览路径。':'首次搜索可能需要约一分钟，请保持雷达朝前。');dot('localizationDot',state.localized?'ready':active&&kind==='localization'?'busy':'');
 if(state.preview?.obstacle_policy?.ignore_low_obstacles)$('localizationDetail').textContent+=` 当前规划忽略离地 ${Math.round(state.preview.obstacle_policy.ignore_below_m*100)} 厘米以下障碍。`;
 const mappingNames={READY:'传感器已就绪',STARTING:'正在等待录包初始化',RECORDING:'正在建图',STOPPING:'正在保存地图',WAITING_FOR_SENSOR:'等待传感器',STOPPED:'已结束采集',ERROR:'建图异常'};
 $('mappingStatus').textContent=mapping?mappingNames[mapping.state]||mapping.state:active&&kind==='mapping'?'正在准备建图':'尚未开始';
 $('mappingDetail').textContent=translate(mapping?.reason)||(active&&kind==='mapping'?'可以使用遥控器移动；结束时点击下方保存。':'先确认雷达朝前、周围无遮挡。');dot('mappingDot',mapping?.state==='RECORDING'?'ready':active&&kind==='mapping'?'busy':'');
 $('mappingTime').textContent=mapping?Math.floor(mapping.elapsed_sec||0)+' 秒':'—';$('mappingPoints').textContent=mapping?Number(mapping.voxels||0).toLocaleString():'—';$('mappingFrames').textContent=mapping?mapping.frames||0:'—';
 if(mapping?.state==='RECORDING'&&mapping.storage?.point_limit===null){$('mappingDetail').textContent+=' 地图持续累计，预览最多显示 '+Number(mapping.storage.preview_limit).toLocaleString()+' 点。';if(mapping.storage.pending_frames>5)$('mappingDetail').textContent+=' 点云正在处理中。';}
 $('floorPreviewInfo').textContent=state.scene.mode==='mapping'?(mappingDisplay==='floor'?(state.scene.floor?.reason||'正在估计地面，请让雷达看到地面和墙面'):'点云俯视包含不同高度的回波，不等同于可通行地图'):'采集时在线估计地面和障碍；结束后用完整录包生成最终底图。';
 const resetting=state.jobs.some(job=>job.action==='odin/reset'&&['queued','running'].includes(job.state)),odin=state.odin;
 $('odinHealthStatus').textContent=resetting?'重置中':odin?.health?.ready?'正常':'待就绪';
 $('odinHealthStatus').className='drawer-badge '+(resetting?'busy':odin?.health?.ready?'ready':'');
 $('odinResetReason').textContent=resetting?'请保持机器人和头部静止，完成后会显示检查结果。':odin?.reset_reason||odin?.health?.reason||(odin?.health?.ready?'正常建图不必重置，直接开启建图即可。':'等待实时传感器检查；异常时可重置Odin。');
 if($('sessionCountBadge'))$('sessionCountBadge').textContent=`${(state.sessions||[]).length} 条`;
 $('captureStatus').textContent=state.capture_ready?'可以记录草稿':state.localized?'等待停稳':'等待定位';$('captureDetail').textContent=translate(body?.reason)||(state.localized?'请保持头腰固定，等待采点数据。':'请先在定位页开启自动定位。');dot('captureDot',state.capture_ready?'ready':state.localized?'busy':'');
 if(state.runtime&&!active&&state.runtime.returncode!==0){const mappingFailed=state.runtime.kind==='mapping';$(mappingFailed?'mappingStatus':'localizationStatus').textContent='任务启动或运行失败';$(mappingFailed?'mappingDetail':'localizationDetail').textContent='请展开运行日志，检查传感器与地图状态后重试。';dot(mappingFailed?'mappingDot':'localizationDot','error');}
 $('navigationReason').textContent=state.navigation?.execute&&!state.navigation.active&&['STOPPED','ERROR','ABORTED'].includes(state.navigation.state)?'导览已中止：'+translate(state.navigation.reason)+'。机器人不会自动继续，请确认状态后重新选择站点启动。':state.navigation_reason;
 if(state?.tour_finish&&state.tour_finish.started>=(state.navigation?.started||0))$('navigationReason').textContent=state.tour_finish.reason;
 const nav=state.navigation,live=nav?.live,navLabels={CHECKING:'正在检查',READY:'无运动检查通过',RUNNING:'正在实机导航',WAITING_CONTINUE:'等待点击继续导览',QA_ACTIVE:'现场问答中',QA_ENDING:'问答结束',STOPPING:'正在停车',CANCELLED:'已停止',STOPPED:'导航中止',ERROR:'导航错误',SUCCEEDED:'路线已完成'};
 const motionLabels={IDLE:'准备运动',START_REQUESTED:'已请求起步，等待实际位移',WALKING:'已确认行走，持续纠偏',BRAKING:'正在提前停车',STOPPED:'控制已退出'};
 const motionPhase=live?.state==='RECOVERY_SETTLING'?'RECOVERY_SETTLING':live?.state==='STATION_REACHED'?'STATION_REACHED':live?.motion_response?.phase;
 Object.assign(motionLabels,{RECOVERY_SETTLING:'等待停稳后重新规划',STATION_REACHED:'本站已停稳，准备下一站'});
 $('navigationStatus').hidden=!nav;$('navigationStatus').textContent=nav?`${navLabels[nav.state]||nav.state} · ${nav.target_name||''}（${nav.target_index}/${nav.total}）\n${live?.goal_error&&Number.isFinite(live.goal_error.position_m)&&Number.isFinite(live.goal_error.heading_rad)?`距离目标 ${live.goal_error.position_m.toFixed(2)} 米 · 朝向误差 ${(live.goal_error.heading_rad*180/Math.PI).toFixed(1)}° · ${motionLabels[motionPhase]||live.state}`:nav.reason}`:'';
 if(state?.tour_finish&&state.tour_finish.started>=(nav?.started||0)){$('navigationStatus').hidden=false;$('navigationStatus').textContent=state.tour_finish.reason;}
 if(mapKey!==state.selected){mapKey=state.selected;manualView=false;imageKey='';mapImage=null;routeIds=[];editingRoute='';routeDirty=false;routeSelectionLoaded=false;$('routeName').value='';listSignatures.routeOptions=null;}
 if(changed('maps',[state.maps,state.selected])){const select=$('mapSelect');select.replaceChildren();if(!state.maps.length)select.append(el('option','', '暂无可用地图'));for(const item of state.maps){const option=el('option','',item.name+(item.quality_warning?' · '+item.quality_warning:''));option.value=item.id;option.selected=item.id===state.selected;select.append(option);}}
 if(changed('points',state.points)){renderPoints();renderRouteStops();renderPointPicker();}
 if(changed('sessions',[state.sessions,state.maps]))renderSessions();
 if(map&&imageKey!==map.id){imageKey=map.id;const image=new Image();image.onload=()=>{if(imageKey!==map.id)return;mapImage=image;fit();};image.onerror=()=>{imageKey='';};image.src='/api/map.png?id='+encodeURIComponent(map.id);}
 if(!manualView&&state.scene.mode==='mapping'){const bounds=cloudBounds(mappingExtent());if(bounds&&(!lastCloudBounds||JSON.stringify(bounds)!==JSON.stringify(lastCloudBounds))){lastCloudBounds=bounds;fit();}}
 if(lastSceneMode!==state.scene.mode){lastSceneMode=state.scene.mode;manualView=false;lastCloudBounds=null;fit();}
 const pose=state.scene.pose;$('poseText').textContent=pose?`X ${pose.x.toFixed(2)} m　Y ${pose.y.toFixed(2)} m　朝向 ${(pose.yaw*180/Math.PI).toFixed(1)}°`:(state.scene.mode==='mapping'?(mappingDisplay==='floor'?'实时二维预览 · 结束后生成最终底图':'建图预览 · 点云俯视投影'):'尚无有效定位');
 const currentJob=state.jobs.findLast?state.jobs.findLast(job=>['queued','running'].includes(job.state)):[...state.jobs].reverse().find(job=>['queued','running'].includes(job.state));$('jobProgress').hidden=!currentJob;$('jobText').textContent=currentJob?.action==='runtime/stop'?(currentJob.message.includes('二维')?currentJob.message:'正在结束任务并保存，请等待……'):currentJob?.action==='map/prepare'?'正在生成二维底图，可能需要数分钟……':currentJob?.message||'正在处理';
 const last=state.jobs[state.jobs.length-1];if(last&&['succeeded','failed'].includes(last.state)&&last.id!==lastToast){lastToast=last.id;
  if(last.state==='succeeded'){
   if(['route/create','route/resume','route/finish'].includes(last.action)){editingRoute=last.result.name;routeDirty=false;rememberRoute();if(last.action==='route/create')$('routeName').value='';switchSubtab('routes',last.action==='route/finish'?'nav':'edit');}
   if(last.action==='route/simulate'){switchSubtab('routes','sim');}
   if(last.action==='route/capture'){editingRoute=last.result.route.name;routeDirty=false;$('pointName').value='';rememberRoute();}
   if(last.action==='odin/reset')$('odinStationary').checked=false;
   if(['voice/config/save','voice/config/reset'].includes(last.action)){voiceConfigDirty=false;listSignatures.voiceConfig=null;$('voiceConfigDirtyBadge').hidden=true;}
  }
  const message=last.action==='route/create'?'路线已新建，请遥控到第一站后记录':last.action==='route/capture'?`第 ${last.result?.stop_index} 站已记录并加入当前路线`:last.action==='route/finish'?'整条路线已保存':last.action==='route/resume'?'可以继续采集下一站':last.action==='point/record'?'点位草稿已记录：'+last.result?.id:last.action==='runtime/stop'&&last.result?.saved?(last.result.map_warning||'地图与原始录包已保存，二维底图已生成'):last.result?.message||last.message;
  toast(last.state==='failed'?last.message:message,last.state==='failed'||Boolean(last.result?.map_warning));
 }
 syncRouteEditor();
 renderRouteGate();
 renderSimulation();
 renderInteraction();
 renderRouteRecommendation();
 renderStopConfirmation();
 renderStatusChrome();
 if(state.store_error)toast('点位文件与地图不一致，请检查地图版本',true);
 updateButtons();draw();
}
function renderStatusChrome(){
 const active=runtimeActive(),kind=state?.runtime?.kind;
 const navActive=Boolean(state?.navigation?.active);
 const inter=state?.interaction||{};
 const qaActive=Boolean(state?.tour_qa_active||state?.navigation?.state==='QA_ACTIVE');
 const vActive=Boolean(inter.voice_active);
 const locPill=$('topLocPill'),locText=$('topLocText');
 if(locPill&&locText){
  locPill.hidden=false;
  if(state?.localized){locPill.className='status-pill ready';locText.textContent='已定位';}
  else if(active&&kind==='localization'){locPill.className='status-pill busy';locText.textContent='定位搜索中';}
  else if(active&&kind==='mapping'){locPill.className='status-pill busy';locText.textContent='建图采集中';}
  else{locPill.className='status-pill';locText.textContent='未定位';}
 }
 const vPill=$('topVoicePill'),vText=$('topVoiceText'),vm=inter.voice_metrics;
 if(vPill&&vText){
  if(navActive){vPill.hidden=false;vPill.className='status-pill busy';vText.textContent=qaActive?'导览 · 现场问答':'实机导览中';}
  else if(vActive){
   vPill.hidden=false;
   const rttTag=vm?.net_rtt_ms!=null?` · ${vm.net_rtt_ms}ms`:'';
   const cls=vm?.health==='error'?'error':vm?.health==='warn'||!inter.voice_progress?.ready?'busy':'ready';
   vPill.className='status-pill '+cls;
   vText.textContent=(vm?.health==='error'?'语音异常':inter.voice_progress?.ready?'语音正常':'语音启动中')+rttTag;
  }
  else if(vm?.net_ok===false){vPill.hidden=false;vPill.className='status-pill error';vText.textContent='云端网络不可达';}
  else{vPill.hidden=true;}
 }
 dot('tabDotMapping','tab-indicator'+(active&&kind==='mapping'?' busy':''));
 dot('tabDotLocalization','tab-indicator'+(state?.localized?' ready':active&&kind==='localization'?' busy':''));
 dot('tabDotRoutes','tab-indicator'+(navActive||state?.simulation?' busy':''));
 dot('tabDotInteraction','tab-indicator'+(qaActive||inter.gesture_active?' busy':vActive?' ready':''));
 const lightCmd=state?.lighting?.command;
 if($('lightStatus')&&lightCmd?.preset){
  $('lightStatus').textContent=`最近下发：${lightCmd.preset.name}${lightCmd.mode==='blink'?'闪烁':'常亮'}`;
 }
}
function actionButton(text,callback,cls='small-button'){const button=el('button',cls,text);button.dataset.operationButton='true';button.addEventListener('click',callback);return button;}
function renderSimulation(){const sim=state?.simulation;const labels={MOVING:'模拟行走中',READY:'模拟路径已就绪',PAUSED:'模拟已暂停',BLOCKED:'该段暂不可通行',YIELDING:'停车让行',ALIGNING:'模拟到点转向',COMPLETED:'路线模拟完成',ERROR:'模拟已停止'};
 $('simulationStatus').textContent=sim?`${labels[sim.state]||sim.state} · 第 ${sim.target_index}/${sim.total} 站`:'选中已保存路线，查看各段规划路径';
 $('simulationDetail').textContent=sim?`${sim.reason}。${sim.start_reference}。`:'完成当前地图定位后，从第一站出发按保存顺序逐站模拟，并对齐各站朝向；不控制实机运动。';
 $('simulationFailures').textContent=sim?.planning_failures?.join('；')||'';$('simulationFailures').hidden=!sim?.planning_failures?.length;
 $('simulationObstacleInfo').textContent=sim?`模拟障碍 ${sim.obstacles?.length||0} 个。浅线是初始路径，深蓝线是当前避让路径；未接入真人检测或实机运动。`:'先开始路线模拟，再测试途中障碍和行人横穿。';
 if(routeSimulation()){$('poseText').textContent=`路线模拟 · ${sim.route} · X ${sim.robot[0].toFixed(2)} m　Y ${sim.robot[1].toFixed(2)} m`;}
 document.querySelector('.legend-pose').parentElement.lastChild.textContent=routeSimulation()?'模拟机器人':'雷达位置';
 document.querySelector('.legend-obstacle').parentElement.hidden=Boolean(routeSimulation()&&!sim?.obstacles?.length);
 document.querySelector('.legend-obstacle').parentElement.lastChild.textContent=routeSimulation()?'模拟障碍':'实时障碍';
 document.querySelector('.legend-uncertain').parentElement.hidden=Boolean(routeSimulation()||!state?.scene?.uncertain?.xy.length);
 const lowLegend=document.querySelector('.legend-uncertain').parentElement;
 lowLegend.lastChild.textContent=state?.preview?.obstacle_policy?.ignore_low_obstacles?'低矮回波（不参与规划）':'低矮待确认（仍阻挡）';
 lowLegend.title=state?.preview?.obstacle_policy?.ignore_low_obstacles?'当前规划忽略低矮回波，真实低物体也不参与避障':'低矮回波尚未确认为地面，规划仍按不可通行处理';
}
$('simulateRoute').addEventListener('click',()=>send('route/simulate',{name:editingRoute}));
$('navigationAttended').addEventListener('change',updateButtons);
$('navigationTarget').addEventListener('change',updateButtons);
function navigationPayload(){const value=$('navigationTarget').value;return {name:editingRoute,...(value==='route'?{}:value.startsWith('from:')?{from_index:Number(value.slice(5))}:{index:Number(value)}),arrival_mode:$('arrivalMode').value,controller:$('navigationController').value,attended:$('navigationAttended').checked};}
$('checkNavigation').addEventListener('click',()=>send('navigation/check',navigationPayload()));
$('goFirstStation').addEventListener('click',()=>send('navigation/start',{name:editingRoute,index:1,arrival_mode:$('arrivalMode').value,controller:$('navigationController').value,attended:$('navigationAttended').checked,skip_script:true}));
$('startNavigation').addEventListener('click',()=>send('navigation/start',navigationPayload()));
$('finishTour').addEventListener('click',()=>send('navigation/finish'));
$('stopNavigation').addEventListener('click',()=>send('navigation/stop'));
$('endTourQa').addEventListener('click',()=>send('navigation/continue',{token:state?.station_wait?.token}));
$('pauseSimulation').addEventListener('click',()=>send('simulation/pause'));$('resumeSimulation').addEventListener('click',()=>send('simulation/resume'));$('stopSimulation').addEventListener('click',()=>send('simulation/stop'));
$('addSimObstacle').addEventListener('click',()=>send('simulation/ahead_obstacle'));$('addSimPerson').addEventListener('click',()=>send('simulation/crossing_person'));$('clearSimObstacles').addEventListener('click',()=>send('simulation/clear_obstacles'));
$('odinStationary').addEventListener('change',updateButtons);$('resetOdin').addEventListener('click',()=>send('odin/reset',{stationary_confirmed:$('odinStationary').checked}));
function renderPoints(){const container=$('pointsList');container.replaceChildren();$('pointCount').textContent=state.points.length+' 个';if(!state.points.length)container.append(el('p','empty-copy','把机器人遥控到第一个位置，再记录点位。'));
 const gNames=Object.fromEntries((state?.interaction?.gestures||[]).map(g=>[g.id,g.name]));
 for(const point of state.points){const row=el('div','point-row');row.append(el('span','point-number',point.id));const meta=el('div','point-meta');meta.append(el('strong','',point.name),el('span','',`${point.x.toFixed(2)}, ${point.y.toFixed(2)} m　${(point.yaw*180/Math.PI).toFixed(0)}° · 草稿`));if(point.gesture||point.speech_text){const tags=[];if(point.gesture)tags.push('动作：'+(gNames[point.gesture]||point.gesture));if(point.speech_text)tags.push('台词：'+point.speech_text.slice(0,18)+(point.speech_text.length>18?'…':''));meta.append(el('span','script-badge',tags.join(' · ')));}row.append(meta);const actions=el('div','point-actions');actions.append(actionButton('重采',()=>{if(!state.capture_ready)return toast('请先遥控到位并停稳，等待可以记录',true);if(confirm(`用当前停稳位置重新采集「${point.name}」？编号保持不变。`))send('point/record',{replace:point.id,name:point.name});}),actionButton('删除',()=>{if(confirm(`删除点位 ${point.id}「${point.name}」？`))send('point/delete',{id:point.id});},'small-button danger'));row.append(actions);container.append(row);}}
let voiceConfigDirty=false;
function syncVoiceConfigForm(cfg){
 if(!cfg)return;
 const form=$('voiceConfigForm');
 if(voiceConfigDirty||form.contains(document.activeElement))return;
 if(!changed('voiceConfig',cfg))return;
 const pLang=cfg.primary_language==='zh'?'zh':'en';
 $('vcPrimaryLanguage').value=pLang;
 $('langZh').classList.toggle('selected',pLang==='zh');
 $('langEn').classList.toggle('selected',pLang!=='zh');
 $('vcRobotName').value=cfg.robot_name||'';
 $('vcWakeWords').value=Array.isArray(cfg.wake_words)?cfg.wake_words.join('\n'):(cfg.wake_words||'');
 $('vcWakePinyin').value=cfg.wake_keywords_pinyin||'';
 $('vcDashscopeKey').value=cfg.dashscope_api_key||'';
 $('vcDashscopeWsUrl').value=cfg.dashscope_ws_url||'';
 $('vcDashscopeModel').value=cfg.dashscope_model||'';
 $('vcDashscopeVoice').value=cfg.dashscope_voice||'';
 $('vcDashscopeTtsUrl').value=cfg.dashscope_tts_url||'';
 $('vcDashscopeTtsModel').value=cfg.dashscope_tts_model||'';
 $('vcZenativeEnabled').checked=cfg.zenative_enabled!==false;
 $('quickZenativeEnabled').checked=cfg.zenative_enabled!==false;
 $('vcZenativeHost').value=cfg.zenative_api_host||'';
 $('vcZenativeClientId').value=cfg.zenative_client_id||'';
 $('vcZenativeClientSecret').value=cfg.zenative_client_secret||'';
 $('vcZenativeAgentId').value=cfg.zenative_agent_id||'';
 $('vcZenativeChannelId').value=cfg.zenative_channel_id||'';
 $('vcZenativeEndUserId').value=cfg.zenative_end_user_id||'';
 $('vcExhibitionLeaders').value=cfg.exhibition_leaders||'';
 $('vcPromptZenative').value=cfg.system_prompt_zenative||'';
 $('vcPromptBasic').value=cfg.system_prompt_basic||'';
 $('vcToolName').value=cfg.zenative_tool_name||'';
 $('vcToolDesc').value=cfg.zenative_tool_description||'';
 $('vcQuestionDesc').value=cfg.zenative_question_param_description||'';
 $('vcFallbackPrompt').value=cfg.zenative_fallback_prompt||'';
 $('vcInterruptPrompt').value=cfg.interrupt_prompt||'';
 $('voiceConfigDirtyBadge').hidden=true;
}
function collectVoiceConfigPayload(){
 return {
  primary_language:$('vcPrimaryLanguage').value,
  robot_name:$('vcRobotName').value.trim(),
  wake_words:$('vcWakeWords').value,
  wake_keywords_pinyin:$('vcWakePinyin').value,
  dashscope_api_key:$('vcDashscopeKey').value.trim(),
  dashscope_ws_url:$('vcDashscopeWsUrl').value.trim(),
  dashscope_model:$('vcDashscopeModel').value.trim(),
  dashscope_voice:$('vcDashscopeVoice').value.trim(),
  dashscope_tts_url:$('vcDashscopeTtsUrl').value.trim(),
  dashscope_tts_model:$('vcDashscopeTtsModel').value.trim(),
  zenative_enabled:$('vcZenativeEnabled').checked,
  zenative_api_host:$('vcZenativeHost').value.trim(),
  zenative_client_id:$('vcZenativeClientId').value.trim(),
  zenative_client_secret:$('vcZenativeClientSecret').value.trim(),
  zenative_agent_id:$('vcZenativeAgentId').value.trim(),
  zenative_channel_id:$('vcZenativeChannelId').value.trim(),
  zenative_end_user_id:$('vcZenativeEndUserId').value.trim(),
  exhibition_leaders:$('vcExhibitionLeaders').value,
  system_prompt_zenative:$('vcPromptZenative').value,
  system_prompt_basic:$('vcPromptBasic').value,
  zenative_tool_name:$('vcToolName').value.trim(),
  zenative_tool_description:$('vcToolDesc').value,
  zenative_question_param_description:$('vcQuestionDesc').value,
  zenative_fallback_prompt:$('vcFallbackPrompt').value,
  interrupt_prompt:$('vcInterruptPrompt').value.trim(),
 };
}
for(const node of document.querySelectorAll('#voiceConfigForm input,#voiceConfigForm textarea,#voiceConfigForm select')){
 node.addEventListener('input',()=>{voiceConfigDirty=true;$('voiceConfigDirtyBadge').hidden=false;});
 node.addEventListener('change',()=>{voiceConfigDirty=true;$('voiceConfigDirtyBadge').hidden=false;});
}
let scriptShowAllPoints=false;
function renderInteraction(){const inter=state?.interaction||{};const gestures=inter.gestures||[];const vcfg=inter.voice_config||{};const vp=inter.voice_progress||null;
 const noiseJob=[...(state?.jobs||[])].reverse().find(job=>job.action==='voice/capture_noise');
 $('voiceNoiseStatus').textContent=noiseJob?.result?.message||noiseJob?.message||'点击后请保持安静约 3 秒。';
 const wakeWords=Array.isArray(vcfg.wake_words)&&vcfg.wake_words.length?vcfg.wake_words:['小科'];
 const wakeTitle=wakeWords.join(' / ');
 const wakeQuoted=wakeWords.map(w=>`“${w}”`).join('或');
 $('voiceHeading').textContent=`语音对话（${wakeTitle} 唤醒）`;
 if(vp){
  $('voiceStatus').textContent=vp.status||(inter.voice_active?'语音对话运行中':'未开启');
  $('voiceDetail').textContent=vp.detail||(inter.voice_active?`已启动 ${wakeTitle} 唤醒，可直接对着机器人说话交互。`:`点击下方开启后，喊${wakeQuoted}即可语音对话。`);
  const dotKind=vp.stage==='error'?'error':inter.voice_active?(vp.ready?'ready':'busy'):'';
  dot('voiceDot',dotKind);
  const showProgress=Boolean(inter.voice_active&&!vp.ready);
  $('voiceProgressWrap').hidden=!showProgress;
  if(showProgress){
   const pct=Math.max(5,Math.min(100,Number(vp.percent||0)));
   $('voiceProgressBar').style.width=pct+'%';
   $('voiceProgressBar').classList.toggle('ready',Boolean(vp.ready));
   $('voiceProgressText').textContent=pct+'%';
  }
 }else{
  $('voiceStatus').textContent=inter.voice_active?'语音对话运行中':'未开启';
  $('voiceDetail').textContent=inter.voice_active?`已启动 ${wakeTitle} 唤醒，可直接对着机器人说话交互。`:`点击下方开启后，喊${wakeQuoted}即可语音对话。`;
  dot('voiceDot',inter.voice_active?'ready':'');
  $('voiceProgressWrap').hidden=true;
 }
 renderVoiceHealth(inter.voice_metrics);
 syncVoiceConfigForm(vcfg);
 const cur=inter.gesture_current;
 $('gestureStatus').textContent=inter.gesture_active?(cur?.label||'正在执行动作'):'待命';
 $('gestureDetail').textContent=inter.gesture_active?(cur?.speech?`播报台词：${cur.speech.slice(0,36)}`:'动作执行中，可随时点击“停止并复位”。'):'执行动作时会自动切入站立平衡，结束或停止后自动复位并恢复正常行走。';
 dot('gestureDot',inter.gesture_active?'busy':'');
 if(changed('gestureCatalog',gestures)){const sel=$('gestureSelect'),prev=sel.value;sel.replaceChildren();for(const g of gestures){const opt=el('option','',g.name);opt.value=g.id;sel.append(opt);}if(prev&&gestures.some(g=>g.id===prev))sel.value=prev;}
 const routes=state?.routes||[];const points=state?.points||[];
 if(changed('scriptRouteOptions',[routes.map(r=>[r.name,r.status,r.point_ids.length]),points.length])){
  const sel=$('scriptRouteSelect');sel.replaceChildren();
  const blank=el('option','',routes.length?'请选择一条路线':'当前地图暂无路线');blank.value='';sel.append(blank);
  for(const route of routes){const opt=el('option','',`${route.name}（${route.point_ids.length} 站${route.status==='recording'?' · 采集中':''}）`);opt.value=route.name;sel.append(opt);}
  if(points.length){const allOpt=el('option','',`全部点位（共 ${points.length} 个）`);allOpt.value='__all__';sel.append(allOpt);}
 }
 const route=activeRoute();
 if(route)scriptShowAllPoints=false;
 $('scriptRouteSelect').value=scriptShowAllPoints?'__all__':(route?route.name:'');
 const list=$('pointScriptList');
 const pointById=new Map(points.map(p=>[p.id,p]));
 const items=[];
 if(route){
  const stopMap=new Map();
  const orderedIds=routeIds.length?routeIds:(route.point_ids||[]);
  orderedIds.forEach((id,idx)=>{
   if(!pointById.has(id))return;
   if(!stopMap.has(id))stopMap.set(id,[]);
   stopMap.get(id).push(idx+1);
  });
  for(const [id,stops] of stopMap.entries()){
   items.push({point:pointById.get(id),label:`第 ${stops.join('、')} 站`});
  }
  $('scriptPointCount').textContent=`${route.name} · ${orderedIds.length} 站`;
  $('scriptRouteHint').textContent=`当前与路线页同步，仅展示路线「${route.name}」的停靠站点（按顺序排列），可随时修改台词、动作或试演。`;
 }else if(scriptShowAllPoints){
  for(const point of points)items.push({point,label:''});
  $('scriptPointCount').textContent=`全部 ${points.length} 个点位`;
  $('scriptRouteHint').textContent='当前显示该地图的全部已保存点位；选择上方具体路线后将仅显示该路线的站点。';
 }else{
  $('scriptPointCount').textContent=routes.length?'未选路线':'0 站';
  $('scriptRouteHint').textContent=routes.length?'请先在上方或“路线”页选择一条路线，将只显示该路线的停靠站点。':'当前地图暂无路线，请先在路线页新建路线并采点。';
 }
 if(list.contains(document.activeElement))return;
 if(!changed('pointScripts',[state?.selected,route?.name||'',scriptShowAllPoints,items.map(i=>[i.label,i.point.id,i.point.name,i.point.enroute_speech_text||'',i.point.speech_text||'',i.point.gesture||'',Boolean(i.point.qa_enabled),Boolean(i.point.pause_after_speech),i.point.qa_start_prompt||'',i.point.qa_end_prompt||'']),gestures.length]))return;
 const openScriptIds=new Set([...list.querySelectorAll('details.script-card[open]')].map(n=>Number(n.dataset.pointId)));
 list.replaceChildren();
 if(!items.length){
  const emptyMsg=route?'当前路线尚未采集站点，请在路线页采点后再编排。':routes.length?'请先在上方或“路线”页选择一条路线，即可只编辑该路线的点位动作与讲解词。':'当前地图暂无已保存点位，请先在路线页采点。';
  list.append(el('p','empty-copy',emptyMsg));return;
 }
 const gNames=Object.fromEntries(gestures.map(g=>[g.id,g.name]));
 for(const {point,label} of items){
  const card=el('details','script-card');
  card.dataset.pointId=String(point.id);
  if(openScriptIds.has(point.id))card.open=true;
  const summary=el('summary','script-card-summary');
  const meta=el('div','script-card-meta');
  meta.append(el('strong','',(label?`${label} · `:'')+`#${point.id} ${point.name}`));
  const tags=el('div','script-card-tags');
  if(point.speech_text)tags.append(el('span','script-chip accent','有讲解词'));
  if(point.enroute_speech_text)tags.append(el('span','script-chip','途径播报'));
  if(point.gesture)tags.append(el('span','script-chip accent',gNames[point.gesture]||point.gesture));
  tags.append(el('span','script-chip'+(point.qa_enabled?' warn':''),point.qa_enabled?'现场问答':point.pause_after_speech?'暂停等待':'自动继续'));
  meta.append(tags);
  summary.append(meta,el('span','muted',`${point.x.toFixed(1)}, ${point.y.toFixed(1)}`));
  card.append(summary);

  const body=el('div','script-card-body');
  body.append(el('span','muted','前往本站途中播报（边走边说，不影响走路）'));
  const taEnroute=el('textarea','script-textarea');taEnroute.rows=2;taEnroute.maxLength=1000;taEnroute.placeholder='留空则行进中不播报…';taEnroute.value=point.enroute_speech_text||'';body.append(taEnroute);
  body.append(el('span','muted','到站后讲解台词与动作（停稳后执行）'));
  const ta=el('textarea','script-textarea');ta.rows=2;ta.maxLength=1000;ta.placeholder='到站讲解台词（留空则仅做动作）';ta.value=point.speech_text||'';body.append(ta);
  const sel=el('select','');const noneOpt=el('option','','无配套动作（仅播报台词）');noneOpt.value='';sel.append(noneOpt);
  for(const g of gestures){const opt=el('option','',g.name);opt.value=g.id;sel.append(opt);}
  sel.value=point.gesture||'';body.append(sel);
  const modeLabel=el('label','','讲解结束后的行为');const modeSelect=el('select');
  for(const [value,labelText] of [['auto','自动前往下一点'],['pause','暂停等待点击继续（不问答）'],['qa','现场问答，点击继续结束问答']]){const option=el('option','',labelText);option.value=value;modeSelect.append(option);}
  modeSelect.value=point.qa_enabled?'qa':point.pause_after_speech?'pause':'auto';body.append(modeLabel,modeSelect);
  const qaCheck={get checked(){return modeSelect.value==='qa';}};
  const qaBox=el('div','qa-fields');qaBox.hidden=!qaCheck.checked;
  qaBox.append(el('span','muted','进入问答提示语'));
  const qaStartIn=el('input');qaStartIn.type='text';qaStartIn.maxLength=500;qaStartIn.placeholder='大家有什么问题，可以直接向我提问哦。';qaStartIn.value=point.qa_start_prompt||'大家有什么问题，可以直接向我提问哦。';
  qaBox.append(qaStartIn,el('span','muted','结束问答提示语'));
  const qaEndIn=el('input');qaEndIn.type='text';qaEndIn.maxLength=500;qaEndIn.placeholder='好的，本轮问答结束，请大家继续跟我前往下一站。';qaEndIn.value=point.qa_end_prompt||'好的，本轮问答结束，请大家继续跟我前往下一站。';
  qaBox.append(qaEndIn);body.append(qaBox);
  modeSelect.addEventListener('change',()=>{qaBox.hidden=!qaCheck.checked;});
  const btns=el('div','script-card-actions');
  btns.append(
   actionButton('保存配置',()=>send('point/update_script',{id:point.id,enroute_speech_text:taEnroute.value,speech_text:ta.value,gesture:sel.value,qa_enabled:qaCheck.checked,pause_after_speech:modeSelect.value==='pause',qa_start_prompt:qaStartIn.value,qa_end_prompt:qaEndIn.value}),'secondary'),
   actionButton('试演本站',()=>send('point/perform',{id:point.id}),'primary')
  );
  body.append(btns);card.append(body);list.append(card);
 }
 renderQaConsoleModal();
}
function formatDuration(sec){
 if(sec==null||!Number.isFinite(sec))return '—';
 const m=Math.floor(sec/60),s=Math.floor(sec%60);
 return `${String(m).padStart(2,'0')}:${String(s).padStart(2,'0')}`;
}
function renderVoiceHealth(vm){
 if(!vm)return;
 const badge=$('vmHealthBadge');
 const badgeCls=vm.health==='healthy'?'ready':vm.health==='warn'||vm.health==='busy'?'busy':vm.health==='error'?'error':'';
 badge.textContent=vm.health_label||'未运行';
 badge.className='drawer-badge'+(badgeCls?' '+badgeCls:'');

 const backendLabel=vm.backend==='unified_streaming_tts'?'百炼 Unified TTS':'百炼 Direct Omni';
 const langLabel=vm.primary_language==='zh'?'中文':'English';
 const rnLabel=vm.rnnoise_active===true?' · RNNoise 降噪':vm.rnnoise_active===false?' · 基础降噪':'';
 $('vmProfileLine').textContent=`${backendLabel} · ${langLabel} · VAD ${vm.vad_silence_ms||750}ms · ${vm.knowledge_route||'百炼联网'}${rnLabel}`;

 const fa=$('vmFirstAudio');
 if(vm.last_first_audio_sec!=null){
  fa.textContent=`${vm.last_first_audio_sec.toFixed(2)} s`;
  fa.className=vm.last_first_audio_sec<=1.2?'ok':vm.last_first_audio_sec<=2.5?'warn':'bad';
  $('vmAvgAudio').textContent=vm.avg_first_audio_sec!=null?`均值 ${vm.avg_first_audio_sec.toFixed(2)} s`:'首包语音';
 }else{
  fa.textContent='—';fa.className='';
  $('vmAvgAudio').textContent=vm.running?'等待首轮对话':'未运行';
 }

 const rtt=$('vmNetRtt');
 const cloudLabels={connected:'云端已连接',reconnecting:'正在重连',standby:'等待唤醒',offline:'未连接'};
 if(vm.net_ok===false){
  rtt.textContent='不可达';rtt.className='bad';
  $('vmCloudState').textContent=vm.net_error||'云端连接失败';
 }else if(vm.net_rtt_ms!=null){
  rtt.textContent=`${vm.net_rtt_ms} ms`;
  rtt.className=vm.net_rtt_ms<=120?'ok':vm.net_rtt_ms<=250?'warn':'bad';
  $('vmCloudState').textContent=(cloudLabels[vm.cloud_state]||vm.cloud_state)+(vm.cloud_connect_sec!=null?` · 建连 ${vm.cloud_connect_sec}s`:'');
 }else{
  rtt.textContent='检测中';rtt.className='';
  $('vmCloudState').textContent=cloudLabels[vm.cloud_state]||'待检测';
 }

 const wifi=$('vmWifi');
 if(vm.wifi_quality_pct!=null){
  wifi.textContent=`${vm.wifi_quality_pct}%`;
  wifi.className=vm.wifi_quality_pct>=65?'ok':vm.wifi_quality_pct>=40?'warn':'bad';
  $('vmWifiDbm').textContent=vm.wifi_signal_dbm!=null?`${vm.wifi_signal_dbm} dBm`:'Wi-Fi 在线';
 }else{
  wifi.textContent='—';wifi.className='';
  $('vmWifiDbm').textContent='有线 / 未知';
 }

 const search=$('vmSearch');
 if(vm.last_search_sec!=null){
  search.textContent=`${vm.last_search_sec.toFixed(2)} s`;
  search.className=vm.last_search_sec<=2.2?'ok':vm.last_search_sec<=4.0?'warn':'bad';
  $('vmSearchModel').textContent=vm.last_search_model||'联网搜索';
 }else{
  search.textContent='—';search.className='';
  $('vmSearchModel').textContent='本轮未触发';
 }

 const turns=$('vmTurns');
 turns.textContent=`${vm.turns_completed||0} 轮`;
 turns.className=(vm.error_count||0)>0||(vm.reconnect_count||0)>0?'warn':(vm.turns_completed||0)>0?'ok':'';
 $('vmErrors').textContent=`${vm.error_count||0} 异常 · ${vm.reconnect_count||0} 重连`;

 $('vmUptime').textContent=formatDuration(vm.uptime_sec);
 $('vmMode').textContent=vm.mode==='qa'?'免唤醒问答':vm.mode==='wake'?'唤醒监听':'待机';

 const hasEcho=Boolean(vm.last_user_text||vm.last_reply_text);
 $('vmEchoBox').hidden=!hasEcho;
 if(hasEcho){
  $('vmLastUser').textContent=vm.last_user_text||'—';
  $('vmLastReply').textContent=vm.last_reply_text||'—';
 }
 const errBox=$('vmLastError');
 errBox.hidden=!vm.last_error;
 if(vm.last_error)errBox.textContent=`最近异常：${vm.last_error}`;
}
function renderQaConsoleModal(){
 const inter=state?.interaction||{};
 const nav=state?.navigation;
 const qaActive=Boolean(state?.tour_qa_active||nav?.state==='QA_ACTIVE');
 const vActive=Boolean(inter.voice_active);
 $('qaModalStatus').textContent=state?.station_wait?.kind==='pause'?'本站讲解结束 · 等待继续':qaActive?`现场问答进行中 · ${nav?.target_name||'当前站点'}`:vActive?'ROS2 语音节点运行中':'ROS2 语音节点待命';
 $('qaModalDetail').textContent=state?.station_wait?.kind==='pause'?'机器人原地等待，不开启问答；点击「继续导览」前往下一点。':qaActive?'观众可直接免唤醒持续提问；点击「继续导览」结束收音，播报结束语后前往下一站。':vActive?'语音对话已开启（t800_voice_node），可随时点击结束。':'每站可选择自动继续、暂停等待或现场问答。';
 dot('qaModalDot',qaActive||vActive?'ready':'');
 $('qaModalEndAll').textContent=state?.station_wait?'继续导览':'停止语音对话';
 const list=$('qaStationSwitchList');
 if(!list)return;
 const points=state?.points||[];
 const route=activeRoute();
 const ordered=route&&Array.isArray(route.point_ids)&&route.point_ids.length
  ?route.point_ids.map((id,i)=>({stop:i+1,pt:points.find(p=>p.id===id)})).filter(x=>x.pt)
  :points.map((pt,i)=>({stop:i+1,pt}));
 const sig=ordered.map(x=>[x.stop,x.pt.id,x.pt.name,Boolean(x.pt.qa_enabled),Boolean(x.pt.pause_after_speech)]);
 if(!changed('qaModalList',sig))return;
 list.replaceChildren();
 if(!ordered.length){list.append(el('p','empty-copy','当前地图暂无站点，请先在路线页选择或采集站点。'));return;}
 for(const {stop,pt} of ordered){
  const row=el('div','qa-station-row');
  const title=el('div','qa-station-title');
  title.append(el('strong','',`第 ${stop} 站 · ${pt.name}`),el('span','muted',pt.qa_enabled?'讲完后开启问答，点击继续结束':pt.pause_after_speech?'讲完后暂停，点击继续':'讲完后自动前往下一站'));
  const lbl=el('label','qa-switch-inline');const select=el('select');
  for(const [value,label] of [['auto','自动继续'],['pause','暂停等待'],['qa','现场问答']]){const option=el('option','',label);option.value=value;select.append(option);}
  select.value=pt.qa_enabled?'qa':pt.pause_after_speech?'pause':'auto';
  select.addEventListener('change',()=>send('point/update_script',{id:pt.id,enroute_speech_text:pt.enroute_speech_text||'',speech_text:pt.speech_text||'',gesture:pt.gesture||'',qa_enabled:select.value==='qa',pause_after_speech:select.value==='pause',qa_start_prompt:pt.qa_start_prompt||'',qa_end_prompt:pt.qa_end_prompt||''}));
  lbl.append(select);
  row.append(title,lbl);
  list.append(row);
 }
}
async function setAllStationsQa(enabled){
 const points=state?.points||[];
 const route=activeRoute();
 const ids=route&&Array.isArray(route.point_ids)&&route.point_ids.length?route.point_ids:points.map(p=>p.id);
 for(const id of ids){
  const pt=points.find(p=>p.id===id);
  if(!pt||Boolean(pt.qa_enabled)===Boolean(enabled))continue;
  await send('point/update_script',{
   id:pt.id,
   enroute_speech_text:pt.enroute_speech_text||'',
   speech_text:pt.speech_text||'',
   gesture:pt.gesture||'',
   qa_enabled:Boolean(enabled),
   qa_start_prompt:pt.qa_start_prompt||'大家有什么问题，可以直接向我提问哦。',
   qa_end_prompt:pt.qa_end_prompt||'好的，本轮问答结束，请大家继续跟我前往下一站。',
  });
 }
 toast(enabled?'已为全部站点开启到站语音对话':'已关闭全部站点的到站语音对话');
}
$('openQaConsole').addEventListener('click',()=>{renderQaConsoleModal();$('qaConsoleDialog').showModal();});
$('closeQaConsole').addEventListener('click',()=>$('qaConsoleDialog').close());
let shownRouteRecId='';
function renderRouteRecStops(rec,routeName){
 const box=$('rrStopsList');box.replaceChildren();
 const cand=(rec?.candidates||[]).find(c=>c.name===routeName)||rec;
 const stops=cand?.stops||[];
 if(!stops.length){box.append(el('p','empty-copy','该路线暂无站点'));return;}
 for(const st of stops){
  const row=el('div','rr-stop-item');
  row.append(el('span','stop-index',String(st.index)));
  row.append(el('strong','',st.name||`第 ${st.index} 站`));
  if(st.summary)row.append(el('span','rr-stop-summary',st.summary.slice(0,38)+(st.summary.length>38?'…':'')));
  box.append(row);
 }
}
function updateRouteRecButtons(){
 const rec=state?.route_recommendation;
 const selRoute=$('rrRouteSelect').value||rec?.route_name||'';
 const navReady=Boolean(online&&!pending&&state?.navigation_ready&&selRoute);
 const attended=$('rrAttended').checked;
 $('rrConfirmStart').disabled=!navReady||!attended;
 $('rrConfirmFirst').disabled=!navReady||!attended;
 $('rrConfirmSelect').disabled=!online||!selRoute;
 $('rrNavHint').textContent=!state?.navigation_ready?(state?.navigation_reason||'请先在定位页完成定位后再发车（可先点“仅选中该路线”）'):(!attended?'勾选上方现场看护确认后，即可直接开始导览或前往 1 号点。':'已就绪，点击下方按钮立即确认并出发。');
}
function renderRouteRecommendation(){
 const rec=state?.route_recommendation;
 const banner=$('routeRecBanner');
 const dlg=$('routeRecommendDialog');
 if(!rec){
  banner.hidden=true;
  if(dlg.open)dlg.close();
  return;
 }
 banner.hidden=false;
 $('routeRecBannerTitle').textContent=`🧭 语音推荐路线：「${rec.route_name}」（共 ${rec.stop_count} 站）`;
 $('routeRecBannerDetail').textContent=rec.query?`访客提问：${rec.query}`:(rec.reason||'点击右侧按钮确认路线');
 if(changed('routeRecData',[rec.id,rec.route_name,(rec.candidates||[]).map(c=>c.name)])){
  $('rrQuery').textContent=rec.query?`访客提问：「${rec.query}」`:'访客请求推荐当前地图导览路线';
  $('rrReason').textContent=rec.reason||'';
  const sel=$('rrRouteSelect');sel.replaceChildren();
  for(const c of (rec.candidates||[{name:rec.route_name,stop_count:rec.stop_count,stops:rec.stops}])){
   const opt=el('option','',`${c.name}（共 ${c.stop_count} 站）`);opt.value=c.name;sel.append(opt);
  }
  sel.value=rec.route_name;
  $('rrAttended').checked=false;
  renderRouteRecStops(rec,rec.route_name);
 }
 updateRouteRecButtons();
 if(rec.id&&rec.id!==shownRouteRecId){
  shownRouteRecId=rec.id;
  if(!dlg.open&&!$('qaConsoleDialog').open&&!$('helpDialog').open){
   try{dlg.showModal();}catch{}
  }
 }
}
function applyRecommendedRoute(routeName){
 if(!routeName)return;
 editingRoute=routeName;
 routeIds=[...(activeRoute()?.point_ids||[])];
 routeDirty=false;
 rememberRoute();
 syncRouteEditor();
 renderInteraction();
 switchTab('routes');
 switchSubtab('routes','nav');
 updateButtons();draw();
}
$('openRouteRecDialog').addEventListener('click',()=>{
 renderRouteRecommendation();
 if(!$('routeRecommendDialog').open){try{$('routeRecommendDialog').showModal();}catch{}}
});
$('rrRouteSelect').addEventListener('change',()=>{
 const rec=state?.route_recommendation;
 if(rec)renderRouteRecStops(rec,$('rrRouteSelect').value);
 updateRouteRecButtons();
});
$('rrAttended').addEventListener('change',updateRouteRecButtons);
$('dismissRouteRec').addEventListener('click',()=>{
 const recId=state?.route_recommendation?.id;
 if($('routeRecommendDialog').open)$('routeRecommendDialog').close();
 send('route/recommendation_dismiss',{id:recId});
});
$('rrConfirmSelect').addEventListener('click',()=>{
 const rec=state?.route_recommendation;
 const routeName=$('rrRouteSelect').value||rec?.route_name||'';
 if($('routeRecommendDialog').open)$('routeRecommendDialog').close();
 applyRecommendedRoute(routeName);
 send('route/recommendation_dismiss',{id:rec?.id});
 toast(`已确认选中路线「${routeName}」`);
});
$('rrConfirmFirst').addEventListener('click',()=>{
 const rec=state?.route_recommendation;
 const routeName=$('rrRouteSelect').value||rec?.route_name||'';
 if(!routeName||!$('rrAttended').checked)return;
 if($('routeRecommendDialog').open)$('routeRecommendDialog').close();
 applyRecommendedRoute(routeName);
 send('navigation/start',{name:routeName,index:1,arrival_mode:$('arrivalMode').value,controller:$('navigationController').value,attended:true,skip_script:true});
});
$('rrConfirmStart').addEventListener('click',()=>{
 const rec=state?.route_recommendation;
 const routeName=$('rrRouteSelect').value||rec?.route_name||'';
 if(!routeName||!$('rrAttended').checked)return;
 if($('routeRecommendDialog').open)$('routeRecommendDialog').close();
 applyRecommendedRoute(routeName);
 send('navigation/start',{name:routeName,arrival_mode:$('arrivalMode').value,controller:$('navigationController').value,attended:true});
});
let shownStopConfirmId='';
function renderStopConfirmation(){
 const sc=state?.stop_confirmation;
 const banner=$('stopConfirmBanner');
 const dlg=$('stopConfirmDialog');
 if(!sc){
  banner.hidden=true;
  if(dlg.open)dlg.close();
  return;
 }
 const liveTour=Boolean(state?.navigation?.active&&state?.navigation?.execute===true);
 banner.hidden=false;
 $('stopConfirmBannerTitle').textContent=liveTour?'🛑 语音识别到停止请求（导览中）':'🛑 语音识别到停止请求（语音问答中）';
 $('stopConfirmBannerDetail').textContent=sc.query?`访客说：「${sc.query}」`:'点击右侧按钮确认是否停止';
 $('scQuery').textContent=sc.query?`访客语音：「${sc.query}」`:'语音问答识别到停止指令';
 if(liveTour){
  const stopHint=sc.target_name?`（当前站点：${sc.target_name}）`:'';
  $('scDetail').textContent=`确认后将沿用原有「提前结束并欢送」中间停止流程${stopHint}：立即取消后续路线与问答，确认停稳后在当前位置挥手欢送。`;
  $('scConfirmStop').textContent='确认提前结束导览并欢送';
  $('scEmergencyStop').hidden=false;
 }else{
  $('scDetail').textContent='当前未在执行实机导览；确认后将停止当前语音对话。';
  $('scConfirmStop').textContent='确认停止语音对话';
  $('scEmergencyStop').hidden=true;
 }
 $('scConfirmStop').disabled=!online;
 $('scEmergencyStop').disabled=!online;
 if(sc.id&&sc.id!==shownStopConfirmId){
  shownStopConfirmId=sc.id;
  if($('routeRecommendDialog').open)$('routeRecommendDialog').close();
  if(!dlg.open&&!$('helpDialog').open){
   try{dlg.showModal();}catch{}
  }
 }
}
$('openStopConfirmDialog').addEventListener('click',()=>{
 renderStopConfirmation();
 if(!$('stopConfirmDialog').open){try{$('stopConfirmDialog').showModal();}catch{}}
});
$('dismissStopConfirm').addEventListener('click',()=>{
 const reqId=state?.stop_confirmation?.id;
 if($('stopConfirmDialog').open)$('stopConfirmDialog').close();
 send('tour/stop_confirm_dismiss',{id:reqId});
});
$('scConfirmStop').addEventListener('click',()=>{
 if($('stopConfirmDialog').open)$('stopConfirmDialog').close();
 const liveTour=Boolean(state?.navigation?.active&&state?.navigation?.execute===true);
 send(liveTour?'navigation/finish':'voice/stop');
});
$('scEmergencyStop').addEventListener('click',()=>{
 if($('stopConfirmDialog').open)$('stopConfirmDialog').close();
 send('navigation/stop');
});
$('qaModalStartDirect').addEventListener('click',()=>send('voice/start',{mode:'qa'}));
$('qaModalStartWake').addEventListener('click',()=>send('voice/start',{mode:'wake'}));
$('qaModalEndAll').addEventListener('click',()=>{
 const qaActive=Boolean(state?.tour_qa_active||state?.navigation?.state==='QA_ACTIVE'),stationWaiting=Boolean(state?.station_wait);
 if(stationWaiting)send('navigation/continue',{token:state.station_wait.token});else send('voice/stop');
});
$('qaEnableAllStops').addEventListener('click',()=>setAllStationsQa(true));
$('qaDisableAllStops').addEventListener('click',()=>setAllStationsQa(false));
$('scriptRouteSelect').addEventListener('change',event=>{
 const val=event.target.value;
 if(val==='__all__'){scriptShowAllPoints=true;editingRoute='';routeIds=[];routeDirty=false;syncRouteEditor();renderInteraction();updateButtons();draw();return;}
 if(routeDirty&&!confirm('当前路线调整的顺序尚未保存，是否切换路线？')){event.target.value=editingRoute;return;}
 scriptShowAllPoints=false;editingRoute=val;routeIds=[...(activeRoute()?.point_ids||[])];routeDirty=false;rememberRoute();syncRouteEditor();renderInteraction();updateButtons();draw();
});
$('startVoice').addEventListener('click',()=>send('voice/start'));
$('stopVoice').addEventListener('click',()=>send('voice/stop'));
$('captureVoiceNoise').addEventListener('click',()=>{
 $('voiceLogSource').value='calibration';
 send('voice/capture_noise');
});

let voiceLogLoading=false,shownVoiceLogSource='';
async function refreshVoiceLog(){
 if(tab!=='interaction'||subtabs.interaction!=='voice'||!$('voiceTerminal').open||voiceLogLoading)return;
 const status=$('voiceLogStatus');
 if(!online){status.textContent='连接断开，显示最后一次读取的日志';return;}
 const source=$('voiceLogSource').value;
 const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),3000);
 voiceLogLoading=true;
 try{
  const response=await fetch('/api/voice/log?source='+encodeURIComponent(source),{cache:'no-store',signal:controller.signal});
  if(!response.ok)throw Error('语音日志暂不可用');
  const {text}=await response.json();
  if(source!==$('voiceLogSource').value)return;
  const output=$('voiceLog'),next=text||'暂无语音日志';
  if(output.textContent!==next||shownVoiceLogSource!==source){
   const follow=shownVoiceLogSource!==source||output.scrollHeight-output.scrollTop-output.clientHeight<24;
   output.textContent=next;
   if(follow)output.scrollTop=output.scrollHeight;
   shownVoiceLogSource=source;
  }
  status.textContent='';
 }catch{
  status.textContent='语音日志暂不可用，正在重试';
 }finally{
  clearTimeout(timer);voiceLogLoading=false;
 }
}
$('voiceLogSource').addEventListener('change',refreshVoiceLog);
$('voiceTerminal').addEventListener('toggle',refreshVoiceLog);
setInterval(refreshVoiceLog,1000);
for(const btn of [$('langZh'),$('langEn')]){
 btn.addEventListener('click',()=>{
  const lang=btn.dataset.primaryLang==='zh'?'zh':'en';
  if($('vcPrimaryLanguage').value===lang)return;
  $('vcPrimaryLanguage').value=lang;
  $('langZh').classList.toggle('selected',lang==='zh');
  $('langEn').classList.toggle('selected',lang!=='zh');
  send('voice/config/save',{primary_language:lang,auto_restart:true});
 });
}
$('quickZenativeEnabled').addEventListener('change',event=>{
 const enabled=event.target.checked;
 $('vcZenativeEnabled').checked=enabled;
 send('voice/config/save',{zenative_enabled:enabled,auto_restart:true});
});
$('saveVoiceConfig').addEventListener('click',()=>send('voice/config/save',collectVoiceConfigPayload()));
$('resetVoiceConfig').addEventListener('click',()=>{if(confirm('恢复默认的小科 唤醒词、API 地址与语音提示词？（已填写的 API 密钥会保留）'))send('voice/config/reset');});
$('speakNow').addEventListener('click',()=>{const text=$('speakText').value.trim();if(!text)return toast('请先输入要播报的文字',true);send('voice/speak',{text});});
$('runGesture').addEventListener('click',()=>send('gesture/run',{action:$('gestureSelect').value,loops:1,announce:false}));
$('runUltraman').addEventListener('click',()=>send('gesture/run',{action:'ultraman',loops:1,announce:false,label:'奥特曼光线动作'}));
$('runGestureLoop').addEventListener('click',()=>send('gesture/run',{action:'all',loops:0,announce:true}));
$('stopGesture').addEventListener('click',()=>send('gesture/stop'));
function renderPointPicker(){const select=$('pointPicker');select.replaceChildren();if(!state.points.length){const blank=el('option','','先记录点位');blank.value='';select.append(blank);}for(const point of state.points){const option=el('option','',`${point.id} · ${point.name}`);option.value=point.id;select.append(option);}}
function renderRouteStops(){const container=$('routeStops');container.replaceChildren();$('stopCount').textContent=routeIds.length+' 站';if(!routeIds.length)container.append(el('p','empty-copy','记录第一站后，会自动添加到这里。'));routeIds.forEach((id,index)=>{const point=state?.points.find(point=>point.id===id);const row=el('div','stop-row');row.append(el('span','stop-index',index+1),el('span','stop-name',point?point.name:`点位 ${id}（已缺失）`));const controls=el('div','stop-controls');for(const [label,delta] of [['↑',-1],['↓',1]]){const button=el('button','',label);button.setAttribute('aria-label',label==='↑'?'上移一站':'下移一站');button.disabled=index+delta<0||index+delta>=routeIds.length;button.addEventListener('click',()=>{[routeIds[index],routeIds[index+delta]]=[routeIds[index+delta],routeIds[index]];routeDirty=true;renderRouteStops();draw();updateButtons();});controls.append(button);}const preview=actionButton('预览',()=>{if(!point)return;send('goal/preview',{x:point.x,y:point.y,yaw:point.yaw});},'preview-stop');preview.dataset.extraDisabled=String(!state?.localized);controls.append(preview);const remove=el('button','','×');remove.setAttribute('aria-label','移除这次停靠');remove.addEventListener('click',()=>{routeIds.splice(index,1);routeDirty=true;renderRouteStops();draw();updateButtons();});controls.append(remove);row.append(controls);container.append(row);});}
function renderSessions(){const container=$('sessions');container.replaceChildren();if(!state.sessions.length)container.append(el('p','empty-copy','暂无采集记录'));for(const session of state.sessions.slice(0,12)){const row=el('div','session-row');const content=el('div');content.append(el('strong','',session.id),el('span','',(session.bytes/1048576).toFixed(1)+' MiB · '+(session.points==null?'三维点云':Number(session.points).toLocaleString()+' 点')));if(session.warning)content.append(el('span','',session.warning));row.append(content);const exists=state.maps.some(map=>map.source_session===session.id||map.name==='room_'+session.id);const button=actionButton(exists?'已有底图':'生成底图',()=>send('map/prepare',{session:session.id}),'quiet');button.dataset.extraDisabled=String(exists||!session.convertible||runtimeActive());row.append(button);container.append(row);}}
$('startMapping').addEventListener('click',()=>send('mapping/start'));$('stopMapping').addEventListener('click',()=>send('runtime/stop'));$('startLocalization').addEventListener('click',()=>send('localization/start'));$('stopLocalization').addEventListener('click',()=>send('runtime/stop'));$('mapSelect').addEventListener('change',event=>send('map/select',{id:event.target.value}));
$('recordPoint').addEventListener('click',()=>send('route/capture',{name:editingRoute,point_name:$('pointName').value,position_tolerance:Number($('positionTolerance').value),yaw_tolerance_deg:Number($('yawTolerance').value)}));
$('createRoute').addEventListener('click',()=>send('route/create',{name:$('routeName').value.trim()}));$('routeName').addEventListener('input',updateButtons);
$('resumeRoute').addEventListener('click',()=>send('route/resume',{name:editingRoute}));
$('addStop').addEventListener('click',()=>{const id=Number($('pointPicker').value);if(!id||!activeRoute())return;routeIds.push(id);routeDirty=true;renderRouteStops();syncRouteEditor();updateButtons();draw();});$('saveRoute').addEventListener('click',()=>send('route/finish',{name:editingRoute,point_ids:routeIds}));
$('routeSelect').addEventListener('change',event=>{if(routeDirty&&!confirm('当前调整的顺序尚未保存，是否切换路线？')){event.target.value=editingRoute;return;}scriptShowAllPoints=false;editingRoute=event.target.value;routeIds=[...(activeRoute()?.point_ids||[])];routeDirty=false;rememberRoute();syncRouteEditor();renderInteraction();updateButtons();draw();});
$('exportMap').addEventListener('click',async()=>{try{toast('正在打包地图，请稍候');const response=await fetch('/api/map/export');if(!response.ok)throw Error((await response.json()).error);const url=URL.createObjectURL(await response.blob());const a=document.createElement('a');a.href=url;a.download=(selected()?.name||'map')+'.zip';a.click();setTimeout(()=>URL.revokeObjectURL(url),60000);}catch(error){toast(error.message,true);}});
$('importMap').addEventListener('change',async event=>{const file=event.target.files[0];if(!file)return;if(file.size>150*1048576){toast('地图包不能超过150MiB',true);return;}pending=true;updateButtons();try{toast('正在上传并校验地图');const response=await fetch('/api/map/import',{method:'POST',headers:{'X-CSRF-Token':state.csrf,'Idempotency-Key':uid()},body:file});const data=await parseJsonSafe(response);if(!response.ok)throw Error(data.error||'地图导入失败');await poll();}catch(error){toast(error.message,true);}finally{pending=false;event.target.value='';updateButtons();}});
$('refreshLog').addEventListener('click',async()=>{try{const data=await(await fetch('/api/log')).json();$('runLog').textContent=data.text||'暂无运行日志';}catch{toast('日志连接失败',true);}});$('helpButton').addEventListener('click',()=>{$('helpDialog').showModal();loadNetwork();});$('closeHelp').addEventListener('click',()=>$('helpDialog').close());
async function loadNetwork(){const container=$('networkAddresses');try{const response=await fetch('/api/network');const data=await response.json();container.replaceChildren();for(const address of data.addresses){const row=el('p');row.append(el('span','muted',address.label),document.createElement('br'));const link=el('a','',address.url);link.href=address.url;row.append(link);container.append(row);}if(!data.addresses.length)container.append(el('p','muted','暂未读取到可访问地址，请核对机器人网络。'));}catch{container.replaceChildren(el('p','muted','网络状态暂不可用，请检查当前连接。'));}}
setInterval(()=>{if($('helpDialog').open&&online)loadNetwork();},5000);
function setPicking(value,mode='goal'){picking=Boolean(value);pickingMode=mode;wrap.classList.toggle('picking',picking);$('pickGoal').textContent=picking&&pickingMode==='goal'?'取消地图选点':'在地图上选目标并预览';$('pickInitialPose').textContent=picking&&pickingMode==='initial'?'取消指定初始位置':'在地图上点选大概位置（辅助定位）';$('mapHint').textContent=picking?(pickingMode==='initial'?'点击机器人当前大概位置，拖动指向车头朝向后松开':'点击目标位置，拖动设置朝向后松开'):'拖动平移 · 滚轮或双指缩放';if(!picking)goalDrag=null;draw();}$('pickGoal').addEventListener('click',()=>setPicking(!(picking&&pickingMode==='goal'),'goal'));$('pickInitialPose').addEventListener('click',()=>setPicking(!(picking&&pickingMode==='initial'),'initial'));
function canvasSize(){return {w:wrap.clientWidth,h:wrap.clientHeight};}
function screenToWorld(x,y){const {w,h}=canvasSize();return {x:(x-w/2)/scale+center.x,y:-(y-h/2)/scale+center.y};}
function worldToScreen(x,y){const {w,h}=canvasSize();return {x:(x-center.x)*scale+w/2,y:-(y-center.y)*scale+h/2};}
function cloudBounds(points){if(!points?.length)return null;const sortedX=points.map(p=>p[0]).sort((a,b)=>a-b),sortedY=points.map(p=>p[1]).sort((a,b)=>a-b),lo=Math.floor(points.length*.01),hi=Math.min(points.length-1,Math.floor(points.length*.99));return [sortedX[lo],sortedY[lo],sortedX[hi],sortedY[hi]];}
function mappingExtent(){const floor=state?.scene.floor;return mappingDisplay==='floor'?(floor?.cells||[]).map(c=>[c[0]*floor.resolution,c[1]*floor.resolution]):state?.scene.cloud?.xy;}
function fit(){const {w,h}=canvasSize();let bounds;const map=selected();if(state?.scene.mode==='mapping')bounds=cloudBounds(mappingExtent());else if(map&&mapImage)bounds=map.display_bounds||[map.origin[0],map.origin[1],map.origin[0]+mapImage.width*map.resolution,map.origin[1]+mapImage.height*map.resolution];if(!bounds)return;center={x:(bounds[0]+bounds[2])/2,y:(bounds[1]+bounds[3])/2};scale=Math.max(5,Math.min((w-60)/Math.max(2,bounds[2]-bounds[0]),(h-80)/Math.max(2,bounds[3]-bounds[1]),200));draw();}
$('showFloor').addEventListener('click',()=>{mappingDisplay='floor';$('showFloor').classList.add('selected');$('showCloud').classList.remove('selected');manualView=false;fit();if(state)render();});$('showCloud').addEventListener('click',()=>{mappingDisplay='cloud';$('showCloud').classList.add('selected');$('showFloor').classList.remove('selected');manualView=false;fit();if(state)render();});
$('fitMap').addEventListener('click',()=>{manualView=false;fit();});$('zoomIn').addEventListener('click',()=>{scale=Math.min(500,scale*1.3);manualView=true;draw();});$('zoomOut').addEventListener('click',()=>{scale=Math.max(3,scale/1.3);manualView=true;draw();});$('followPose').addEventListener('click',()=>{const sim=routeSimulation(),pose=sim?{x:sim.robot[0],y:sim.robot[1]}:state?.scene.pose||state?.scene.sensor;if(pose){center={x:pose.x,y:pose.y};manualView=true;draw();}else toast('尚无有效位置');});
function arrow(x,y,yaw,color,size=.5){ctx.save();ctx.translate(x,y);ctx.rotate(yaw);ctx.fillStyle=color;ctx.strokeStyle='#fff';ctx.lineWidth=1.5/scale;ctx.beginPath();ctx.moveTo(size,0);ctx.lineTo(-size*.55,size*.5);ctx.lineTo(-size*.2,0);ctx.lineTo(-size*.55,-size*.5);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();}
function draw(){const {w,h}=canvasSize(),ratio=Math.min(devicePixelRatio||1,2);if(canvas.width!==Math.round(w*ratio)||canvas.height!==Math.round(h*ratio)){canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);}ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,w,h);ctx.fillStyle='#e2eaf0';ctx.fillRect(0,0,w,h);ctx.save();ctx.setTransform(ratio*scale,0,0,-ratio*scale,ratio*(w/2-center.x*scale),ratio*(h/2+center.y*scale));
 const simulation=routeSimulation();
 const map=selected(),scene=online?state?.scene:null,mapping=scene?.mode==='mapping';const hasMap=map&&mapImage&&!mapping;const floorVisible=mapping&&mappingDisplay==='floor'&&scene.floor?.cells.length;$('mapEmpty').hidden=Boolean(hasMap||floorVisible||mapping&&mappingDisplay==='cloud'&&scene.cloud?.xy.length);
 if(mapping&&!$('mapEmpty').hidden){$('mapEmpty').querySelector('strong').textContent='正在生成实时二维预览';$('mapEmpty').querySelector('span').textContent=scene.floor?.reason||'地面确认和重复观测需要几秒，可切换到点云俯视检查。';}else{$('mapEmpty').querySelector('strong').textContent='从一份地图开始';$('mapEmpty').querySelector('span').textContent='开启建图，或在定位页选择已有地图。';}
 if(hasMap){ctx.save();ctx.translate(map.origin[0],map.origin[1]+mapImage.height*map.resolution);ctx.scale(map.resolution,-map.resolution);ctx.imageSmoothingEnabled=false;ctx.drawImage(mapImage,0,0);ctx.restore();}
 if(hasMap&&state?.ignore_zones?.length){ctx.save();ctx.fillStyle='rgba(217,119,6,0.12)';ctx.strokeStyle='#d97706';ctx.lineWidth=2/scale;ctx.setLineDash([6/scale,4/scale]);for(const z of state.ignore_zones){const poly=z.polygon_xy;if(!Array.isArray(poly)||poly.length<3)continue;ctx.beginPath();ctx.moveTo(poly[0][0],poly[0][1]);for(let i=1;i<poly.length;i++)ctx.lineTo(poly[i][0],poly[i][1]);ctx.closePath();ctx.fill();ctx.stroke();}ctx.restore();}
 const unit=scale>65?1:scale>25?2:5,left=center.x-w/2/scale,right=center.x+w/2/scale,bottom=center.y-h/2/scale,top=center.y+h/2/scale;ctx.strokeStyle=hasMap?'#667f8f12':'#7894a521';ctx.lineWidth=1/scale;ctx.beginPath();for(let x=Math.ceil(left/unit)*unit;x<right;x+=unit){ctx.moveTo(x,bottom);ctx.lineTo(x,top);}for(let y=Math.ceil(bottom/unit)*unit;y<top;y+=unit){ctx.moveTo(left,y);ctx.lineTo(right,y);}ctx.stroke();
 if(mapping&&mappingDisplay==='cloud'&&scene.cloud){ctx.fillStyle='#486b80';for(const [x,y] of scene.cloud.xy)ctx.fillRect(x,y,Math.max(.025,1/scale),Math.max(.025,1/scale));}
 if(floorVisible){const resolution=scene.floor.resolution;for(const [x,y,value] of scene.floor.cells){ctx.fillStyle=value===0?'#fff':value===100?'#24394a':'#b5c2cc';ctx.fillRect(x*resolution,y*resolution,resolution,resolution);}}
 if(scene?.uncertain&&!simulation){ctx.fillStyle='#d47d21cc';for(const [x,y] of scene.uncertain.xy)ctx.fillRect(x-.025,y-.025,.05,.05);}
 if(scene?.obstacles&&!simulation){ctx.fillStyle='#ca4f43cc';for(const [x,y] of scene.obstacles.xy)ctx.fillRect(x-.025,y-.025,.05,.05);}
 if(scene?.path?.xy.length&&!simulation){ctx.strokeStyle='#169ec4';ctx.lineWidth=Math.max(.05,2.5/scale);ctx.lineJoin='round';ctx.beginPath();scene.path.xy.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));ctx.stroke();}
 if(simulation){const line=(xy,color,width)=>{if(!xy?.length)return;ctx.strokeStyle=color;ctx.lineWidth=Math.max(width,2/scale);ctx.lineJoin='round';ctx.beginPath();xy.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));ctx.stroke();};for(const segment of simulation.segments)line(segment.xy,'#169ec470',.04);line([simulation.robot.slice(0,2),...simulation.path],'#1673b8',.07);ctx.beginPath();ctx.arc(simulation.robot[0],simulation.robot[1],simulation.radius,0,Math.PI*2);ctx.fillStyle='#1673b81c';ctx.fill();ctx.strokeStyle='#1673b8';ctx.lineWidth=1.5/scale;ctx.stroke();arrow(...simulation.robot,'#1673b8',Math.max(.35,14/scale));}
 if(simulation){for(const obstacle of simulation.obstacles||[]){if(obstacle.kind==='crossing'){ctx.strokeStyle='#ca4f4370';ctx.lineWidth=1/scale;ctx.setLineDash([.08,.08]);ctx.beginPath();ctx.moveTo(...obstacle.start);ctx.lineTo(...obstacle.end);ctx.stroke();ctx.setLineDash([]);}ctx.beginPath();ctx.arc(obstacle.x,obstacle.y,obstacle.radius,0,Math.PI*2);ctx.fillStyle='#ca4f43cc';ctx.fill();if(obstacle.moving){ctx.save();ctx.translate(obstacle.x,obstacle.y);ctx.scale(1,-1);ctx.font=`600 ${12/scale}px sans-serif`;ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillStyle='#fff';ctx.fillText('人',0,0);ctx.restore();}}}
 if(!mapping&&state?.routes_ready){const labels=new Map();if(activeRoute()){routeIds.forEach((id,index)=>{if(!labels.has(id))labels.set(id,[]);labels.get(id).push(index+1);});}else for(const point of state.points)labels.set(point.id,[point.id]);for(const [id,stops] of labels){const point=state.points.find(p=>p.id===id);if(!point)continue;arrow(point.x,point.y,point.yaw,'#d47d21',Math.max(.35,13/scale));ctx.save();ctx.translate(point.x,point.y+.40);ctx.scale(1,-1);ctx.font=`600 ${12/scale}px sans-serif`;ctx.textAlign='center';ctx.lineWidth=3/scale;ctx.strokeStyle='#fff';ctx.strokeText(stops.join('/'),0,0);ctx.fillStyle='#7a4a15';ctx.fillText(stops.join('/'),0,0);ctx.restore();}}
 const pose=scene?.pose;if(pose&&!simulation)arrow(pose.x,pose.y,pose.yaw,'#007a85',Math.max(.45,17/scale));if(simulation)arrow(...simulation.robot,'#1673b8',Math.max(.35,14/scale));if(mapping&&scene?.sensor){ctx.fillStyle='#007a85';ctx.beginPath();ctx.arc(scene.sensor.x,scene.sensor.y,Math.max(.10,5/scale),0,Math.PI*2);ctx.fill();}
 if(goalDrag){const yaw=Math.atan2(goalDrag.end.y-goalDrag.start.y,goalDrag.end.x-goalDrag.start.x);arrow(goalDrag.start.x,goalDrag.start.y,yaw,pickingMode==='initial'?'#00a86b':'#197fb0',Math.max(.5,20/scale));}
 ctx.restore();$('mapScale').textContent=`1 m ≈ ${Math.round(scale)} px`;}
const pointers=new Map();let pinch=null,pan=null;
function local(event){const rect=canvas.getBoundingClientRect();return {x:event.clientX-rect.left,y:event.clientY-rect.top};}
canvas.addEventListener('pointerdown',event=>{canvas.setPointerCapture(event.pointerId);const point=local(event);pointers.set(event.pointerId,point);if(pointers.size===2){const [a,b]=[...pointers.values()];pinch={distance:Math.hypot(a.x-b.x,a.y-b.y),scale};pan=null;goalDrag=null;}else if(picking){const world=screenToWorld(point.x,point.y);goalDrag={start:world,end:world};draw();}else pan={start:point,center:{...center}};});
canvas.addEventListener('pointermove',event=>{const point=local(event);if(online&&!picking){const world=screenToWorld(point.x,point.y);const cc=$('cursorCoords');if(cc){cc.hidden=false;cc.textContent=`指针 (${world.x.toFixed(2)}, ${world.y.toFixed(2)}) m`;}}if(!pointers.has(event.pointerId))return;pointers.set(event.pointerId,point);if(pointers.size===2&&pinch){const [a,b]=[...pointers.values()];scale=Math.max(3,Math.min(500,pinch.scale*Math.hypot(a.x-b.x,a.y-b.y)/Math.max(1,pinch.distance)));manualView=true;draw();}else if(goalDrag){goalDrag.end=screenToWorld(point.x,point.y);draw();}else if(pan){center={x:pan.center.x-(point.x-pan.start.x)/scale,y:pan.center.y+(point.y-pan.start.y)/scale};manualView=true;draw();}});
canvas.addEventListener('pointerleave',()=>{const cc=$('cursorCoords');if(cc)cc.hidden=true;});
function pointerEnd(event,cancel=false){pointers.delete(event.pointerId);if(goalDrag&&pointers.size===0){const {start,end}=goalDrag;if(!cancel){const yaw=Math.hypot(end.x-start.x,end.y-start.y)>.05?Math.atan2(end.y-start.y,end.x-start.x):0;send(pickingMode==='initial'?'localization/initial_pose':'goal/preview',{x:start.x,y:start.y,yaw});}setPicking(false);}if(pointers.size<2)pinch=null;if(pointers.size===0)pan=null;}
canvas.addEventListener('pointerup',event=>pointerEnd(event));canvas.addEventListener('pointercancel',event=>pointerEnd(event,true));canvas.addEventListener('wheel',event=>{event.preventDefault();const point=local(event),before=screenToWorld(point.x,point.y);scale=Math.max(3,Math.min(500,scale*Math.exp(-event.deltaY*.001)));const after=screenToWorld(point.x,point.y);center.x+=before.x-after.x;center.y+=before.y-after.y;manualView=true;draw();},{passive:false});

// API secret show/hide toggles
for(const btn of document.querySelectorAll('[data-toggle-secret]')){
 btn.addEventListener('click',()=>{
  const input=$(btn.dataset.toggleSecret);
  if(!input)return;
  const masked=input.type==='password';
  input.type=masked?'text':'password';
  btn.textContent=masked?'隐藏':'显示';
 });
}

// LED quick control
let lightMode='steady';
for(const btn of document.querySelectorAll('[data-light-mode]')){
 btn.addEventListener('click',()=>{
  lightMode=btn.dataset.lightMode;
  for(const other of document.querySelectorAll('[data-light-mode]'))other.classList.toggle('selected',other===btn);
 });
}
for(const btn of document.querySelectorAll('#lightSwatches [data-rgb]')){
 btn.addEventListener('click',()=>{
  const rgb=btn.dataset.rgb.split(',').map(Number);
  send('light/set',{mode:lightMode,rgb});
 });
}

// Desktop keyboard shortcuts (ignored while typing or in modal dialogs)
document.addEventListener('keydown',event=>{
 const tag=document.activeElement?.tagName;
 if(tag==='INPUT'||tag==='TEXTAREA'||tag==='SELECT'||document.querySelector('dialog[open]'))return;
 if(event.key==='Escape'&&picking){setPicking(false);}
 else if(event.key==='f'||event.key==='F'){manualView=false;fit();}
 else if(event.key==='+'||event.key==='='){scale=Math.min(500,scale*1.25);manualView=true;draw();}
 else if(event.key==='-'||event.key==='_'){scale=Math.max(3,scale/1.25);manualView=true;draw();}
});

new ResizeObserver(()=>{if(!manualView)fit();draw();}).observe(wrap);
async function loop(){await poll();setTimeout(loop,state?.simulation?200:1000);}loop();
