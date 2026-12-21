'use strict';
const $=id=>document.getElementById(id),P=DebugPlatform;
let busy=false,connected=false,bundled=false,available=false,powerAvailable=false,logText='',device=null;
const live=new P.TelemetryStore(),decoder=new P.LineDecoder();
let replay=null,replayIndex=0,replayPlaying=false,replayStart=0,replayHostStart=0;
let statusRetryAt=0;
let monitoring=false,polling=false,frozen=false,frozenEnd=0,recording=false,recorded=[],recordIdentity={},lastUiTime=0;
let pidRequest=0,pidBusy=false,pidMode='heat',pidStream=false,stability=null,stabilityNotified=false;
const pidPending=new Map(),pidHistory=new Map(),pidCache=new Map();
let stabilityChannels=[];
const pidGroups=[{target:3,profile:2,name:'左眼温度'},{target:4,profile:2,name:'右眼温度'},
  ...[0,1].flatMap(profile=>['升压','保压','脉冲'].map((stage,target)=>({target,profile,name:(profile?'双眼':'单眼')+'压力 · '+stage})))];
const visible=new Set(),pageNames={overview:'设备概览',workbench:'调试工作台',power:'电源控制板PCBA烧录',firmware:'热脉动控制板PCBA烧录',tests:'检查与诊断',logs:'日志与记录',settings:'连接与设置'};
function state(text,error=false,success=false){$('status').textContent=text;$('status').className=error?'error':success?'success':'';}
function navigate(name){for(const [key,title] of Object.entries(pageNames)){$('page-'+key).hidden=key!==name;document.querySelector(`[data-page="${key}"]`).classList.toggle('selected',key===name);if(key===name)$('page-label').textContent=title;}draw();}
for(const b of document.querySelectorAll('[data-page]'))b.onclick=()=>navigate(b.dataset.page);
function showResult(title,detail,error=false){const dialog=$('success-dialog');dialog.classList.toggle('failure',error);dialog.querySelector('.success-mark').textContent=error?'!':'✓';$('success-title').textContent=title;$('success-detail').textContent=detail;if(!dialog.open)dialog.showModal();}
function showSuccess(title,detail){showResult(title,detail);}
function showFailure(title,error){let message=String(error?.message??error??'未知错误').replace(/^Error invoking remote method ['"]action['"]:\s*(?:Error:\s*)?/,'');state(message,true);append('flash-log',message+'\n');$('flash-details').open=true;showResult(title,message+'\n\n详细输出见“任务日志”。',true);}
$('success-close').onclick=()=>$('success-dialog').close();
function append(id,text){$(id).textContent=($(id).textContent+text).slice(-150000);$(id).scrollTop=$(id).scrollHeight;}
let pumpBusy=false;
let holdSession=0,holdBusy=false,holdTimer,holdGeneration=0;
let autotuneRunner=null,autotuneBusy=false,lastAutotuneResult=null,savedMotorProfiles=[];
function clearHold(){
  ++holdGeneration;
  clearTimeout(holdTimer);
  holdSession=0;
}
function renewHold(generation){
  holdTimer=setTimeout(async()=>{
    if(generation!==holdGeneration||!holdSession)return;
    try{
      await pidCall('hold',[4,holdSession]);
      if(generation===holdGeneration)renewHold(generation);
    }catch(error){
      if(generation!==holdGeneration)return;
      clearHold();
      $('hold-result').textContent='保压续期失败，设备将自动停泵放气：'+error.message;
      render();
    }
  },400);
}
$('hold-start').onclick=async()=>{
  const target=$('hold-target'),route=Number($('hold-route').value);
  if(holdBusy||holdSession||!target.checkValidity()||![1,2,3].includes(route))return;
  const generation=++holdGeneration;
  holdBusy=true;
  render();
  try{
    const result=await pidCall('hold',[route,target.valueAsNumber]);
    if(generation!==holdGeneration)return;
    holdSession=result.ack;
    $('hold-result').textContent='持续保压中，目标 '+target.value+' mmHg。';
    renewHold(generation);
  }catch(error){
    if(generation===holdGeneration)$('hold-result').textContent='启动保压未确认：'+error.message;
  }finally{
    holdBusy=false;
    render();
  }
};
$('hold-stop').onclick=async()=>{
  clearHold();
  try{
    await pidCall('hold',[0,0]);
    $('hold-result').textContent='设备已确认停止保压。';
  }catch(error){
    $('hold-result').textContent='停止命令未确认，固件将因续期超时自动停泵放气：'+error.message;
  }
  render();
};
async function benchPump(start){
  const input=$('pump-duty');
  if(start&&(pumpBusy||!input.value||!input.checkValidity()))return;
  if(start)pumpBusy=true;
  render();
  try{
    await pidCall('pump',[start?Math.round(input.valueAsNumber*10):0]);
    $('pump-result').textContent=start?'设备已接受启动，最多运行 2 秒。':'设备已确认停止手动控泵。';
  }catch(error){
    $('pump-result').textContent='气泵操作未确认：'+error.message;
  }finally{
    if(start)pumpBusy=false;
    render();
  }
}
$('pump-start').onclick=()=>benchPump(true);
$('pump-stop').onclick=()=>benchPump(false);
function render(){
  const testing=stability?.result==='RUNNING';
  const tuning=autotuneBusy;
  $('pump-start').disabled=!connected||!!replay||testing||tuning||pumpBusy||holdBusy||!!holdSession;
  $('hold-start').disabled=!connected||!!replay||testing||tuning||pumpBusy||holdBusy||!!holdSession;
  $('hold-stop').disabled=!connected||!!replay||tuning;
  $('pump-stop').disabled=!connected||!!replay||tuning;
  for(const id of ['pid-read','pid-write','pid-stream-on','pid-stream-off'])$(id).disabled=busy||!connected||!!replay||pidBusy||tuning||(testing&&id==='pid-write');
  $('pid-read-all').disabled=busy||!connected||!!replay||pidBusy||tuning;
  for(const b of document.querySelectorAll('[data-stage-action]'))b.disabled=busy||!connected||!!replay||pidBusy||tuning||(testing&&b.dataset.stageAction==='write');
  for(const input of document.querySelectorAll('.stage-gain'))input.disabled=pidBusy||testing||tuning;
  $('autotune-config').disabled=tuning;
  $('autotune-start').disabled=busy||!connected||!!replay||testing||pidBusy||pumpBusy||holdBusy||!!holdSession||tuning;
  $('autotune-abort').disabled=!tuning;
  $('autotune-save').disabled=tuning||!lastAutotuneResult;
  $('autotune-export').disabled=tuning||!lastAutotuneResult;
  $('autotune-copy-c').disabled=tuning||!lastAutotuneResult;
  const hasSelectedProfile=!!$('autotune-profile-select')?.value;
  $('autotune-profile-select').disabled=tuning||!savedMotorProfiles.length;
  $('autotune-profile-apply').disabled=busy||!connected||!!replay||testing||pidBusy||tuning||!hasSelectedProfile;
  $('autotune-profile-delete').disabled=tuning||!hasSelectedProfile;
  $('stability-start').disabled=busy||!connected||!!replay||testing||pidBusy||holdBusy||!!holdSession||tuning;
  $('stability-stop').disabled=!testing;$('stability-config').disabled=testing;
  $('stability-export').disabled=!stability||testing;$('stability-csv').disabled=!stability||testing;
  $('load-session').disabled=testing||tuning;$('monitor').disabled=testing||tuning||busy||!connected||!!replay;
  for(const id of ['flash','verify'])$(id).disabled=busy||connected||!available;
  for(const id of ['power-flash','power-verify'])$(id).disabled=busy||connected||!powerAvailable;
  $('build').hidden=bundled;$('build').disabled=busy||connected;
  $('choose').hidden=bundled;$('choose').disabled=busy||connected;
  for(const id of ['upload','deploy-existing','publish-settings'])$(id).disabled=busy||connected;
  for(const id of ['serial','speed'])$(id).disabled=busy||connected;
  $('connect').disabled=busy||connected||!!replay;$('disconnect').disabled=busy||!connected;
  for(const id of ['rtt-info','rtt-status','rtt-help','check-device'])$(id).disabled=busy||!connected||!!replay||tuning;
  $('monitor').textContent=monitoring?'暂停采集':'开始采集';
  $('record').disabled=(!connected||!!replay)&&!recording;$('record').textContent=recording?'停止录制':'开始录制';
  $('return-live').hidden=!replay;$('replay-controls').hidden=!replay;
  $('rtt-state').textContent=connected?'RTT 已连接':'未连接';
  $('connection-pill').textContent=connected?'● RTT 在线':'● 未连接';$('connection-pill').classList.toggle('online',connected);
  $('side-connection').textContent=connected?'TPS130 · RTT 在线':'设备未连接';
  $('data-mode').textContent=replay?'REPLAY · 离线回放':connected?monitoring?'LIVE · 实时采集':'LIVE · 采集暂停':'LIVE · 等待连接';
  $('record-dot').classList.toggle('recording',recording);
  $('record-state').textContent=recording?`正在录制 · ${recorded.length} 个快照`:recorded.length?`已录制 ${recorded.length} 个快照，可保存记录`:'未开始录制';
}
function configure(d){
  device=P.validateDevice(d);
  stabilityChannels=Stability.channelsFor(d.channels);
  $('parameter-notice').textContent=d.parameterNotice;$('telemetry-notice').textContent='RTT 状态快照 · 5 Hz 请求 · 非传感器原始采样';
  for(const c of stabilityChannels){
    visible.add(c.id);const card=document.createElement('div');card.className='metric';card.style.setProperty('--metric-color',c.color);
    const label=document.createElement('div');label.className='metric-label';label.textContent=c.name;
    const symbol=document.createElement('span');symbol.className='metric-symbol';symbol.textContent=c.group==='temperature'?'◉':'⌁';label.append(symbol);
    const value=document.createElement('div');value.className='metric-value';const num=document.createElement('span');num.id='value-'+c.id;num.textContent='—';const unit=document.createElement('small');unit.textContent=c.unit;value.append(num,unit);
    const note=document.createElement('div');note.className='metric-note';note.id='note-'+c.id;note.textContent='等待设备回复';card.append(label,value,note);$('metric-grid').append(card);
    const toggle=document.createElement('label'),input=document.createElement('input'),dot=document.createElement('span');input.type='checkbox';input.checked=true;dot.className='legend-dot';dot.style.setProperty('--line-color',c.color);
    toggle.append(input,dot,document.createTextNode(c.name));$(c.group+'-legend').append(toggle);
    input.onchange=()=>{input.checked?visible.add(c.id):visible.delete(c.id);draw();};
  }
  for(const field of d.parameters){const row=document.createElement('div');row.className='parameter-field';const name=document.createElement('span'),value=document.createElement('strong');name.textContent=field.name;value.id='param-'+field.id;value.textContent='—';row.append(name,value);$('parameter-fields').append(row);}
  selectPidMode('heat');
  configureStages();
  for(const c of stabilityChannels){const label=document.createElement('label');label.textContent=c.name+'下限 / 上限（'+c.unit+'）';const row=document.createElement('div');row.className='stability-range';
    for(const [bound,value] of [['min',c.group==='temperature'?0:-37.5],['max',c.group==='temperature'?60:450]]){const input=document.createElement('input');input.type='number';input.step='any';input.value=Number(value.toFixed(2));input.id='limit-'+c.id+'-'+bound;input.setAttribute('aria-label',c.name+bound);row.append(input);}label.append(row);$('stability-limits').append(label);
    const card=document.createElement('div');card.className='metric';card.style.setProperty('--metric-color',c.color);const name=document.createElement('div');name.className='metric-label';name.textContent=c.name+' · '+c.unit;const value=document.createElement('div');value.className='metric-value';value.id='stability-value-'+c.id;value.textContent='—';const note=document.createElement('div');note.className='metric-note';note.id='stability-note-'+c.id;note.textContent='等待测试数据';card.append(name,value,note);$('stability-metrics').append(card);
    const tr=document.createElement('tr');for(const key of ['name','min','max','mean','stddev','span','violations']){const cell=document.createElement(key==='name'?'th':'td');if(key==='name'){cell.scope='row';cell.textContent=c.name+' ('+c.unit+')';}else{cell.id='stability-stat-'+c.id+'-'+key;cell.textContent='—';}tr.append(cell);}$('stability-statistics').append(tr);
  }
}
function identity(){return replay?replay.identity||{}:live.identity;}
function updateIdentity(){if(!device)return;const data=identity();for(const f of device.parameters)$('param-'+f.id).textContent=data[f.id]||'—';
  const box=$('overview-identity');box.replaceChildren();for(const [name,value] of [['产品','TPS130'],['目标板',device.board],['设备实测 App',live.identity.app||'尚未读取'],['硬件修订',live.identity.hw||'尚未读取'],['连接通道',connected?'J-Link RTT':'未连接']]){const a=document.createElement('dt'),b=document.createElement('dd');a.textContent=name;b.textContent=value;box.append(a,b);}
}
async function refresh(){
  const data=await window.tps.invoke('info');bundled=data.bundled;available=!!data.firmware;powerAvailable=!!data.powerFirmware;
  if(data.powerFirmware){const m=data.powerFirmware;$('power-firmware').textContent=`PowerManage 电源板 · ${m.device}\nFlash 16 KiB / RAM 4 KiB · 烧录地址 ${m.flash_address}\n源码构建标识 ${m.build_id}${m.source.dirty?' · 本地源码快照':''}\n程序 ${m.files['power_app.bin'].size} B · 完整镜像 ${m.files['power_flash.bin'].size} B\nSHA256 ${m.files['power_flash.bin'].sha256}\n固件未提供独立版本号，构建标识不代表设备实测版本。\n实机验证 ${m.hardware_validation}`;}else $('power-firmware').textContent='未找到有效电源板固件：'+data.powerError;
  if(!device)configure(data.device);
  $('jlink').value=data.jlink;$('source').textContent=data.root;$('software-version').textContent='TPS130 Studio '+data.version;
  if(data.firmware){const m=data.firmware;$('firmware').textContent=`内置 App ${m.identity.version} · ${m.device} · Target 0x${m.identity.target.toString(16).toUpperCase()} · HW ${m.identity.hardware} · RTT ON\nBoot 16 KiB / App 108 KiB / Metadata 4 KiB\nFactory SHA256  ${m.files['tps_factory.bin'].sha256}\nOTA SHA256      ${m.files['tps_app.tpsfw'].sha256}\n源码 ${m.source.commit.slice(0,12)}${m.source.dirty?' + 工作区快照':''} · 实机验收 ${m.hardware_validation.status}`;
  }else $('firmware').textContent='未找到有效交付固件：'+data.error;
  render();updateIdentity();draw();return data;
}
function opts(){return {serial:$('serial').value.trim(),speed:$('speed').value};}
async function task(fn){if(busy)return;busy=true;render();try{await fn();}catch(e){showFailure('操作失败',e);}finally{busy=false;render();}}
async function query(command){if(!connected||replay||polling)return;polling=true;try{await window.tps.invoke('rtt-command',command);}finally{polling=false;}}
function ingest(text){
  logText=(logText+text).slice(-150000);renderLogs();
  for(const line of decoder.feed(text)){const event=DeviceAdapter.decode(line);if(!event)continue;
    if(event.type==='pid-ack'){const job=pidPending.get(event.values.ack);if(job){clearTimeout(job.timer);pidPending.delete(event.values.ack);event.values.ok===1?job.resolve(event.values):job.reject(Error('设备拒绝参数请求：'+event.reason));}continue;}
    if(event.type==='pid-sample'){const v={...event.values};
      const key=v.target+':'+v.profile;let history=pidHistory.get(key);if(!history){history=[];pidHistory.set(key,history);}const rec={time:event.time,deviceTick:v.tick,values:v};history.push(rec);if(history.length>6000)history.splice(0,history.length-6000);autotuneRunner?.onPidSample(rec);continue;}
    if(event.type==='identity'){live.identity=event.values;updateIdentity();}
    if(event.type==='sample'){
      statusRetryAt=0;
      const s=live.push(event.sample);
      stability?.push(s);
      autotuneRunner?.onStatusSample(s);
      if(recording){if(recorded.length<50000)recorded.push(s);else{recording=false;state('录制达到 50000 点上限，请保存记录');}}
      if($('check-result').dataset.pending==='1'){$('check-result').textContent=`已收到设备状态回复\n设备Tick ${s.deviceTick} · 治疗标志 ${s.running}\n设备App ${live.identity.app||'尚未收到身份回复'}`;delete $('check-result').dataset.pending;}
    }
  }render();draw();
}
function renderLogs(){if($('pause').checked)return;const filter=$('log-filter').value.toLowerCase();$('rtt-log').textContent=filter?logText.split('\n').filter(l=>l.toLowerCase().includes(filter)).join('\n'):logText;$('rtt-log').scrollTop=$('rtt-log').scrollHeight;}
function displayedSamples(){return replay?replay.samples.slice(0,replayIndex+1):live.samples;}
function draw(){
  if(!device)return;const all=displayedSamples(),end=replay?all.at(-1)?.time||Date.now():frozen?frozenEnd:Date.now();
  const samples=all.filter(s=>s.time<=end),last=samples.at(-1),isStale=!replay&&(!connected||!monitoring||!last||Date.now()-last.time>1500);
  for(const c of stabilityChannels){const value=last?.values[c.id];$('value-'+c.id).textContent=Number.isFinite(value)?value.toFixed(c.precision):'—';$('note-'+c.id).textContent=replay?'离线记录':isStale?last?'历史快照 · 已过期':'等待设备回复':'设备实测 · RTT';}
  $('freshness').textContent=replay?'记录数据':isStale?'数据未更新':'设备回复正常';$('freshness').className='tag '+(isStale?'muted':'');
  $('sample-counter').textContent=`${samples.length} 个有效快照${frozen?' · 查看已暂停':''}`;
  $('runtime-running').textContent=last?String(last.running):'—';$('runtime-tick').textContent=last?last.deviceTick+' ms':'—';$('runtime-heap').textContent=last?.free_heap!==undefined?last.free_heap+' B':'—';$('runtime-drops').textContent=last?.log_drops!==undefined?String(last.log_drops):'—';
  for(const group of ['temperature','pressure'])drawTelemetryChart($(group+'-chart'),samples,stabilityChannels.filter(c=>c.group===group),end,Number($('time-window').value),visible);
  if(replay){$('replay-time').textContent=last?new Date(last.time).toLocaleTimeString('zh-CN',{hour12:false}):'空记录';$('replay-position').value=replayIndex;}
  drawPid();drawStability();
}
$('build').onclick=()=>task(async()=>{state('编译中');await window.tps.invoke('build');await refresh();state('构建完成',false,true);showSuccess('构建成功','固件编译、打包及文件校验已完成。');});
for(const id of ['flash','verify'])$(id).onclick=()=>task(async()=>{state(id==='flash'?'正在烧录热脉动控制板PCBA':'正在校验热脉动控制板PCBA');$('progress-wrap').hidden=false;$('progress').value=0;const r=await window.tps.invoke(id,opts());if(r.canceled)return;state('热脉动控制板PCBA回读校验通过',false,true);showSuccess(id==='flash'?'热脉动控制板PCBA烧录成功':'热脉动控制板PCBA校验成功',`版本 ${r.version}\n完整 Flash 回读 SHA256 一致。\n已发送复位运行命令。`);});
for(const id of ['power-flash','power-verify'])$(id).onclick=()=>task(async()=>{state(id==='power-flash'?'正在烧录电源控制板PCBA':'正在校验电源控制板PCBA');$('power-progress-wrap').hidden=false;$('power-progress').value=0;const r=await window.tps.invoke(id,opts());state('电源控制板PCBA回读校验通过',false,true);showSuccess(id==='power-flash'?'电源控制板PCBA烧录成功':'电源控制板PCBA校验成功',`PowerManage / STM32F030F4\n构建 ${r.build_id}\n完整 16 KiB Flash 回读 SHA256 一致。\n已发送复位运行命令。`);});
$('power-output').onclick=()=>task(()=>window.tps.invoke('power-output'));
function deploymentSuccess(r){state('更新任务已核对：'+r.name,false,true);showSuccess('更新任务已就绪',`${r.name}\n服务器负载及更新任务已核对。\n任务状态：${r.deployment_status}\n${r.deployment_scope==='all-compatible'?'全部兼容 TPS130 设备':'历史定向任务'} · ${r.deployment_devices?.length??1} 台\n请在各机器更新页手动开始并确认写入。`);}
$('upload').onclick=()=>task(async()=>{state('上传并向全部 TPS130 分配更新任务');const r=await window.tps.invoke('upload');if(r.canceled){state('已取消上传');return;}deploymentSuccess(r);});
$('deploy-existing').onclick=()=>task(async()=>{state('核对已上传包的定向更新任务');const r=await window.tps.invoke('deploy-existing');if(!r.canceled)deploymentSuccess(r);});
$('choose').onclick=()=>task(async()=>{await window.tps.invoke('choose-jlink');await refresh();});
$('publish-settings').onclick=()=>task(async()=>{if(await window.tps.invoke('publish-settings'))state('发布设置已保存');});
$('connect').onclick=()=>task(async()=>{state('连接 RTT');const r=await window.tps.invoke('rtt-connect',opts());connected=true;monitoring=true;decoder.reset();live.disconnect();live.identity={};pidHistory.clear();pidCache.clear();resetStages();pidStream=false;fillPid();append('rtt-log',`\n连接 RTT ${r.control_block}\n`);await query('info');state('RTT 已连接',false,true);updateIdentity();});
$('disconnect').onclick=()=>task(async()=>{monitoring=false;await window.tps.invoke('rtt-disconnect');connected=false;live.disconnect();recording=false;decoder.reset();updateIdentity();state('RTT 已断开');draw();});
for(const name of ['info','status','help'])$('rtt-'+name).onclick=()=>task(async()=>{await query(name);state('请求已发送，等待设备回复');});
$('monitor').onclick=()=>{monitoring=!monitoring;render();};
$('freeze').onclick=()=>{frozen=!frozen;frozenEnd=Date.now();$('freeze').textContent=frozen?'恢复跟随':'暂停查看';draw();};
$('time-window').onchange=draw;
$('record').onclick=()=>{if(recording){recording=false;}else{recorded=[];recordIdentity={...live.identity};recording=true;}render();};
async function saveData(csv){
  const samples=replay?replay.samples:recorded.length?recorded:live.samples;
  if(!samples.length){state('暂无设备数据可导出');return;}

  const content=csv?P.csv(samples,stabilityChannels):JSON.stringify({schema:2,pressureUnit:'mmHg',pressureSource:'device-native',device:device.id,identity:replay?replay.identity:recorded.length?recordIdentity:live.identity,created_at:new Date().toISOString(),source:'RTT status snapshots',samples},null,2);
  if(await window.tps.invoke(csv?'save-csv':'save-recording',{content}))showSuccess('保存成功',csv?'已导出设备快照 CSV。':'已保存记录，可离线回放。');
}
$('export-session').onclick=()=>task(()=>saveData(false));$('export-csv').onclick=()=>task(()=>saveData(true));
$('load-session').onclick=()=>task(async()=>{if(recording){state('请先停止录制');return;}const r=await window.tps.invoke('load-recording');if(!r)return;replay=P.validateRecording(r,device);if(replay.schema===2&&replay.pressureSource!=='device-native'){const legacy=stabilityChannels.filter(c=>c.group==='pressure').map(c=>({...c,scale:1/Stability.KPA_TO_MMHG}));replay={...replay,samples:replay.samples.map(s=>Stability.convertSample(s,legacy))};}monitoring=false;replayIndex=0;replayPlaying=false;frozen=false;$('replay-position').max=Math.max(0,replay.samples.length-1);render();updateIdentity();draw();state('离线回放 · 不发送设备命令');});
$('return-live').onclick=()=>{replay=null;replayPlaying=false;monitoring=connected;render();updateIdentity();draw();};
$('replay-position').oninput=()=>{replayIndex=Number($('replay-position').value);replayPlaying=false;$('play-replay').textContent='播放';draw();};
$('play-replay').onclick=()=>{if(!replay?.samples.length)return;replayPlaying=!replayPlaying;if(replayPlaying){if(replayIndex===replay.samples.length-1)replayIndex=0;replayStart=replay.samples[replayIndex].time;replayHostStart=Date.now();}$('play-replay').textContent=replayPlaying?'暂停':'播放';};
$('identity-tab').onclick=()=>{$('identity-content').hidden=false;$('pid-content').hidden=true;$('identity-tab').classList.add('selected');$('pid-tab').classList.remove('selected');};
$('pid-tab').onclick=()=>{$('identity-content').hidden=true;$('pid-content').hidden=false;$('identity-tab').classList.remove('selected');$('pid-tab').classList.add('selected');};
$('check-device').onclick=()=>task(async()=>{$('check-result').textContent='等待真实设备回复…';$('check-result').dataset.pending='1';await query('info');await query('status');setTimeout(()=>{if($('check-result').dataset.pending==='1'){$('check-result').textContent='未收到状态回复，不能确认设备检查通过。';delete $('check-result').dataset.pending;}},2000);});
$('check-package').onclick=()=>task(async()=>{const data=await refresh();$('check-result').textContent=data.firmware?'交付文件哈希、镜像布局与身份检查通过。\n不代表实机烧录或设备运行通过。':'交付文件检查失败：'+data.error;});
$('output').onclick=()=>task(()=>window.tps.invoke('output'));$('save').onclick=()=>task(()=>window.tps.invoke('save-log',logText));
$('clear').onclick=()=>{logText='';$('rtt-log').textContent='';};$('pause').onchange=renderLogs;$('log-filter').oninput=renderLogs;
window.tps.onEvent((event,value)=>{
  if(event==='log')append('flash-log',value);
  if(event==='progress'){const labels=['','连接、下载及校验','核对完整 Flash 回读','Flash 回读 SHA256 一致'];for(const prefix of ['','power-']){$(prefix+'progress').value=value;$(prefix+'progress-label').textContent=labels[value];}}
  if(event==='rtt-log')ingest(value);
  if(event==='rtt-state'){connected=!!value;if(!connected){statusRetryAt=0;if(autotuneRunner?.running)autotuneRunner.abort('RTT 已断开，固件将在续期超时后停泵放气');if(holdSession||holdBusy){clearHold();$('hold-result').textContent='RTT 已断开，固件将在续期超时后停泵放气。';}monitoring=false;recording=false;pidStream=false;stability?.disconnect();for(const job of pidPending.values()){clearTimeout(job.timer);job.reject(Error('RTT 已断开'));}pidPending.clear();live.disconnect();decoder.reset();}render();updateIdentity();draw();}
});
setInterval(async()=>{if(connected&&monitoring&&!replay&&!busy&&!pidBusy&&!autotuneBusy&&!polling&&Date.now()>=statusRetryAt){statusRetryAt=Date.now()+2000;try{await query('status');}catch(e){state('采集请求失败：'+e.message,true);monitoring=false;render();}}},200);
setInterval(()=>{
  stability?.tick();
  if(replayPlaying&&replay?.samples.length){const t=replayStart+Date.now()-replayHostStart;while(replayIndex<replay.samples.length-1&&replay.samples[replayIndex+1].time<=t)replayIndex++;if(replayIndex===replay.samples.length-1){replayPlaying=false;$('play-replay').textContent='播放';}}
  if(Date.now()-lastUiTime>200){lastUiTime=Date.now();draw();}
},100);
window.addEventListener('resize',draw);
function currentPid(){return pidGroups.find(g=>g.target+':'+g.profile===$('pid-group').value);}
function selectPidMode(mode){pidMode=mode;$('pid-heat').classList.toggle('selected',mode==='heat');$('pid-pressure').classList.toggle('selected',mode==='pressure');$('pid-group').replaceChildren();
  for(const g of pidGroups.filter(g=>(g.target>=3)===(mode==='heat'))){const o=document.createElement('option');o.value=g.target+':'+g.profile;o.textContent=g.name;$('pid-group').append(o);}fillPid();drawPid();}
function fillPid(){const v=pidCache.get($('pid-group').value);for(const k of ['kp','ki','kd'])$('pid-'+k).value=v?.[k]??'';$('pid-result').textContent=v?'设备已确认参数（RAM 临时生效）':'当前组尚未读取；请先读取设备参数';}
function configureStages(){
  for(const g of pidGroups.filter(g=>g.target<3)){
    const key=g.target+':'+g.profile,tr=document.createElement('tr');tr.dataset.stageKey=key;
    const name=document.createElement('th');name.scope='row';name.textContent=g.name;tr.append(name);
    for(const gain of ['kp','ki','kd']){const td=document.createElement('td'),input=document.createElement('input');input.type='number';input.min='0';input.max='1000';input.step='any';input.className='stage-gain';input.id=`stage-${key}-${gain}`;input.setAttribute('aria-label',g.name+' '+gain);input.placeholder='先读取';input.oninput=()=>{$('stage-state-'+key).textContent='未应用';};td.append(input);tr.append(td);}
    const status=document.createElement('td');status.id='stage-state-'+key;status.textContent='未读取';tr.append(status);
    const actions=document.createElement('td');actions.className='stage-actions';
    for(const [action,label] of [['read','读取'],['write','应用'],['chart','查看曲线']]){const b=document.createElement('button');b.className=action==='write'?'secondary small':'quiet small';b.textContent=label;b.dataset.stageAction=action;b.dataset.stageKey=key;
      b.onclick=()=>action==='chart'?selectStageChart(g):stageAction(g,action==='write');actions.append(b);}
    tr.append(actions);$('pid-stage-rows').append(tr);
  }
}
async function selectStageChart(g){selectPidMode('pressure');$('pid-group').value=g.target+':'+g.profile;fillPid();drawPid();$('pid-tab').click();$('pid-analysis').scrollIntoView({behavior:'smooth',block:'start'});if(connected&&!replay&&!pidStream)await setPidStream(1);}
function fillStage(g,v){const key=g.target+':'+g.profile;pidCache.set(key,v);for(const k of ['kp','ki','kd'])$(`stage-${key}-${k}`).value=v[k];$('stage-state-'+key).textContent='设备已确认';if($('pid-group').value===key)fillPid();}
function resetStages(){for(const g of pidGroups.filter(g=>g.target<3)){for(const k of ['kp','ki','kd'])$(`stage-${g.target}:${g.profile}-${k}`).value='';$('stage-state-'+g.target+':'+g.profile).textContent='未读取';}}
async function requestStage(g,write){const key=g.target+':'+g.profile,args=[g.target,g.profile];
  if(write){for(const k of ['kp','ki','kd']){const text=$(`stage-${key}-${k}`).value,value=Number(text);if(!text.trim()||!Number.isFinite(value)||value<0||value>1000)throw Error(g.name+'：请填写 0–1000 的 Kp、Ki、Kd');args.push(value);}}
  $('stage-state-'+key).textContent=write?'应用中…':'读取中…';
  try{const v=await pidCall(write?'set':'get',args);if(v.target!==g.target||v.profile!==g.profile||!['kp','ki','kd'].every(k=>Number.isFinite(v[k])))throw Error('参数回执与请求组不一致');fillStage(g,v);return v;}
  catch(e){$('stage-state-'+key).textContent=write?'未确认，请读取':'读取失败';throw e;}
}
async function stageAction(g,write){if(pidBusy)return;pidBusy=true;render();try{const v=await requestStage(g,write);state(g.name+(write?'参数已生效':'参数已读取'),false,true);if(write)showSuccess('阶段 PID 应用成功',`${g.name}\nKp ${v.kp} / Ki ${v.ki} / Kd ${v.kd}\n设备已执行并回读。${v.volatile===0?'已写入 EEPROM，重启后保留。':'本次仅在 RAM 生效。'}`);}catch(e){showFailure('阶段 PID 操作失败',e);}finally{pidBusy=false;render();}}
$('pid-read-all').onclick=async()=>{if(pidBusy)return;pidBusy=true;render();let count=0;try{for(const g of pidGroups.filter(g=>g.target<3)){await requestStage(g,false);count++;}state('六组阶段 PID 已全部读取',false,true);showSuccess('阶段 PID 读取成功','单眼、双眼的升压、保压、脉冲共六组参数已读取。');}catch(e){showFailure('读取阶段 PID 未完成',`已完成 ${count}/6 组。${e.message}`);}finally{pidBusy=false;render();}};
function pidCall(operation,args){
  if(!connected||replay)return Promise.reject(Error('请先连接实时设备'));
  const req=pidRequest=pidRequest%1000000+1,command=`pid ${operation} ${req} ${args.join(' ')}`;
  if(!PidCommands.valid(command))return Promise.reject(Error('PID 参数格式或范围无效'));
  return new Promise((resolve,reject)=>{const timer=setTimeout(()=>{pidPending.delete(req);reject(Error('未收到下位机执行回执；请核对已烧录 App 0.1.2 或更新版本，读取确认后再重试'));},3500);pidPending.set(req,{resolve,reject,timer});
    window.tps.invoke('rtt-command',command).catch(e=>{const job=pidPending.get(req);if(job){clearTimeout(timer);pidPending.delete(req);reject(e);}});
  });
}
async function pidAction(write){if(pidBusy)return;const g=currentPid();if(!g)return;pidBusy=true;render();
  try{const args=[g.target,g.profile];if(write){const values=['kp','ki','kd'].map(k=>{if(!$('pid-'+k).value.trim())throw Error('请填写全部增益参数');return Number($('pid-'+k).value);});if(values.some(v=>!Number.isFinite(v)||v<0||v>1000))throw Error('增益必须为 0–1000 的有限数值');args.push(...values);}
    const v=await pidCall(write?'set':'get',args);if(v.target!==g.target||v.profile!==g.profile||!['kp','ki','kd'].every(k=>Number.isFinite(v[k])))throw Error('设备参数回执与请求不一致');
    pidCache.set(g.target+':'+g.profile,v);if(g.target<3)fillStage(g,v);fillPid();state(g.name+(write?'参数已生效':'参数已读取'),false,true);if(write)showSuccess('参数应用成功',`${g.name}\nKp ${v.kp} / Ki ${v.ki} / Kd ${v.kd}\n下位机已执行并回读。${v.volatile===0?'已写入 EEPROM，重启后保留。':'本次仅在 RAM 生效。'}`);
  }catch(e){showFailure('PID 参数操作失败',e);$('pid-result').textContent=e.message;}finally{pidBusy=false;render();}
}
function drawPid(){const g=currentPid();if(!g)return;const samples=replay?[]:pidHistory.get(g.target+':'+g.profile)||[],last=samples.at(-1),end=frozen?frozenEnd:Date.now();
  const stale=!connected||!pidStream||!last||Date.now()-last.time>1500;
  $('pid-freshness').textContent=replay?'离线记录不含 PID 流':stale?'等待当前组实时数据':'PID 设备实测 · 10 Hz';$('pid-freshness').className='tag '+(stale?'muted':'');
  const chart=(id,keys,colors)=>{const channels=keys.map((id,i)=>({id,color:colors[i]}));drawTelemetryChart($(id),samples,channels,end,Number($('time-window').value),new Set(keys));};
  chart('pid-response-chart',['setpoint','measurement','error'],['#d6813a','#168b96','#b44c6e']);chart('pid-output-chart',['p','i','d','output','mapped'],['#d6813a','#168b96','#b44c6e','#586cbb','#777']);
  const unit=g.target<3?'mmHg':'°C';
  const responseValue=field=>`${last.values[field].toFixed(2)} ${unit}`;
  $('pid-values').textContent=last?`${g.name}${stale?' · 历史快照':''}\n目标(橙) ${responseValue('setpoint')}  实测(青) ${responseValue('measurement')}  误差(红) ${responseValue('error')}\nP(橙) ${last.values.p}  I(青) ${last.values.i}  D(红) ${last.values.d}\nPID输出(蓝) ${last.values.output}  映射输出(灰) ${last.values.mapped}\n运行增益 ${last.values.kp} / ${last.values.ki} / ${last.values.kd}`:'暂无当前参数组的 PID 实测数据';
}
$('pid-heat').onclick=()=>selectPidMode('heat');$('pid-pressure').onclick=()=>selectPidMode('pressure');$('pid-group').onchange=()=>{fillPid();drawPid();};
$('pid-read').onclick=()=>pidAction(false);$('pid-write').onclick=()=>pidAction(true);
async function setPidStream(enabled){if(pidBusy)return;pidBusy=true;render();try{const v=await pidCall('stream',[enabled]);if(v.stream!==enabled)throw Error('数据流回执不一致');pidStream=!!enabled;state(enabled?'PID 实时数据流已开启':'PID 实时数据流已关闭',false,true);}catch(e){showFailure('PID 数据流操作失败',e);}finally{pidBusy=false;render();}}
for(const enabled of [0,1])$('pid-stream-'+(enabled?'on':'off')).onclick=()=>setPidStream(enabled);
function drawStability(){
  if(!device)return;const now=Date.now(),end=stability?.end??now,history=stability?.history??[];
  for(const group of ['temperature','pressure']){const channels=stabilityChannels.filter(c=>c.group===group);drawTelemetryChart($('stability-'+group+'-chart'),history,channels,end,Number($('stability-window').value),new Set(channels.map(c=>c.id)));}
  if(!stability)return;const r=stability.report();$('stability-badge').textContent={RUNNING:'测试进行中',PASS:'通过',FAIL:'未通过',ABORTED:'手动结束 · 未完成'}[r.result];$('stability-badge').className='tag '+(['FAIL','ABORTED'].includes(r.result)?'warning':'');
  const fresh=r.result==='RUNNING'&&connected&&stability.last&&now-stability.last.time<=r.config.gapMs;
  $('stability-elapsed').textContent=(r.elapsedMs/60000).toFixed(1)+' / '+(r.config.durationMs/60000).toFixed(1)+' 分钟';$('stability-count').textContent=String(r.samples);$('stability-events').textContent=String(r.eventCount);$('stability-max-gap').textContent=Math.round(r.maxGapMs)+' ms';
  $('stability-chart-state').textContent=r.result!=='RUNNING'?'测试已结束 · 曲线已保留':fresh?'实时采集中 · 5 Hz':'等待数据 · 快照已过期';
  $('stability-progress').value=Math.min(100,r.elapsedMs/r.config.durationMs*100);
  const lines=[`结果 ${r.result} · 已运行 ${(r.elapsedMs/60000).toFixed(1)} / ${(r.config.durationMs/60000).toFixed(1)} 分钟`,`有效快照 ${r.samples} · 最大数据间隔 ${Math.round(r.maxGapMs)} ms · 异常事件 ${r.eventCount}`];
  for(const c of stabilityChannels){const s=r.stats[c.id];$('stability-value-'+c.id).textContent=stability.last?.values[c.id]?.toFixed(2)??'—';$('stability-note-'+c.id).textContent=fresh?'测试实时值':r.result==='RUNNING'?'历史快照 · 已过期':'测试结束值';
    for(const key of ['min','max','mean','stddev','span','violations']){const value=key==='span'&&s.count?s.max-s.min:s[key];$('stability-stat-'+c.id+'-'+key).textContent=key==='violations'?String(value):value?.toFixed(key==='stddev'?3:2)??'—';}
    lines.push(`${c.name}：最小 ${s.min?.toFixed(2)??'—'} / 最大 ${s.max?.toFixed(2)??'—'} / 均值 ${s.mean?.toFixed(2)??'—'} / 标准差 ${s.stddev?.toFixed(3)??'—'} ${c.unit} · 越限 ${s.violations} 次`);}
  lines.push(...r.events.slice(-8).map(e=>new Date(e.time).toLocaleTimeString()+' '+e.message));$('stability-result').textContent=lines.join('\n');
  if(r.result!=='RUNNING'&&!stabilityNotified){stabilityNotified=true;render();if(r.result==='PASS')showSuccess('稳定性测试通过',`完成 ${(r.elapsedMs/60000).toFixed(1)} 分钟观察，共 ${r.samples} 个有效快照。\n配置阈值内未发现异常，可导出报告。`);else if(r.result==='FAIL')showFailure('稳定性测试未通过',`异常事件 ${r.eventCount} 次，请查看测试记录并导出报告。`);else state('稳定性测试已手动结束，未完成预定时长');}
}
$('stability-start').onclick=()=>{try{if(!connected||replay||!live.latest()||Date.now()-live.latest().time>1500||!live.identity.app)throw Error('请先连接设备并取得身份和新鲜状态快照');
  const limits={};for(const c of stabilityChannels)limits[c.id]=['min','max'].map(k=>{const text=$('limit-'+c.id+'-'+k).value;if(!text.trim())throw Error('请填写测点上下限');return Number(text);});
  stability=new Stability.Run({durationMs:Number($('stability-minutes').value)*60000,gapMs:Number($('stability-gap').value)*1000,limits},stabilityChannels,live.identity);stabilityNotified=false;monitoring=true;render();drawStability();state('稳定性测试已开始');
}catch(e){showFailure('无法开始稳定性测试',e);}};
$('stability-stop').onclick=()=>{stability?.finish(true);drawStability();render();};
for(const format of ['export','csv'])$('stability-'+format).onclick=()=>task(async()=>{if(!stability||stability.result==='RUNNING')return;const r=stability.report();
  const content=format==='export'?JSON.stringify(r,null,2):'\uFEFF'+['result,channel,unit,count,min,max,mean,stddev,violations',...stabilityChannels.map(c=>{const s=r.stats[c.id];return [r.result,c.id,s.unit,s.count,s.min,s.max,s.mean,s.stddev,s.violations].join(',');})].join('\r\n');
  if(await window.tps.invoke(format==='csv'?'save-csv':'save-recording',{content,kind:'stability'}))showSuccess('报告导出成功',format==='csv'?'已导出测点统计 CSV。':'已导出配置、结果、异常事件、统计量及每秒采样记录。');
});
$('stability-window').onchange=drawStability;
function renderAutotuneResult(result){
  lastAutotuneResult=result||null;
  if(!result){
    $('autotune-metrics').hidden=true;$('autotune-report').hidden=true;
    return;
  }
  const p=result.plant,v=result.verification;
  $('autotune-metrics').hidden=false;
  $('autotune-report').hidden=false;
  $('autotune-m-pwm').textContent=p?`${p.pwm0}‰ / ${p.intermittentHold?`脉动 ${Math.round(p.minDutyFraction*100)}%`:p.pwmEq+'‰'}`:'—';
  $('autotune-m-km').textContent=p?`${p.km} · ${p.rate30}→${p.rate50}`:'—';
  $('autotune-m-dyn').textContent=p?`${Math.round(p.deadTimeS*1000)} ms / ${p.tauLeakS} s`:'—';
  $('autotune-m-verify').textContent=v?.ok?`${v.pass?'通过':'需复核'} · ${v.overshootPct}% / ${v.ripplePpMmHg} mmHg`:'未运行闭环验证';
  const lines=[`电机档案：${result.motorLabel}  ·  气路：${MotorAutoTune.routeLabel(result.config?.route)}  ·  目标：${result.config?.targetMmHg} mmHg`];
  if(p){
    lines.push(`电机特性：起动死区 PWM₀=${p.pwm0}‰ | 斜率 Km=${p.km} mmHg/s/‰ (Ku=${p.ku}) | 速率 30‰=${p.rate30} / 40‰=${p.rate40} / 50‰=${p.rate50} mmHg/s`);
    lines.push(`气路特性：滞后 L=${Math.round(p.deadTimeS*1000)} ms | 保压漏气 τ_leak=${p.tauLeakS} s (${p.leakDropRate} mmHg/s) | 放气 τ_vent=${p.tauVentS??'—'} s | R²=${p.fitR2} | 评级：${p.strengthGrade}`);
    if(p.warnings?.length)lines.push('诊断提示：'+p.warnings.join('；'));
  }
  for(const [profKey,prof] of Object.entries(result.profiles||{})){
    const title=Number(profKey)===1?'双眼 (profile=1)':'单眼 (profile=0)';
    const tag=prof.measured?'实测整定':'由容积比推导';
    lines.push(`${title} [${tag}]：升压(${prof.rise.kp}, ${prof.rise.ki}, ${prof.rise.kd}) | 保压(${prof.hold.kp}, ${prof.hold.ki}, ${prof.hold.kd}) | 脉冲(${prof.pulse.kp}, ${prof.pulse.ki}, ${prof.pulse.kd})`);
  }
  if(v?.ok){
    lines.push(`闭环验证${result.trimApplied?'（含自动微调复测）':''}：${v.pass?'PASS':'需复核'} | 上升时间 ${v.riseTimeS??'—'} s | 超调 ${v.overshootPct}% (${v.overshootMmHg} mmHg) | 稳态误差 ${v.steadyErrorMmHg} mmHg | 波动峰峰值 ${v.ripplePpMmHg} mmHg | 均值 PWM ${v.avgPwm}‰`);
  }
  if(result.note)lines.push(result.note);
  $('autotune-report').textContent=lines.join('\n');
}
function renderMotorProfileList(list){
  savedMotorProfiles=Array.isArray(list)?list:[];
  const sel=$('autotune-profile-select');
  const prev=sel.value;
  sel.replaceChildren();
  if(!savedMotorProfiles.length){
    const o=document.createElement('option');o.value='';o.textContent='暂无已保存档案';sel.append(o);
  }else{
    for(const item of savedMotorProfiles){
      const o=document.createElement('option');
      o.value=item.id;
      const kmText=item.plant?`Km=${item.plant.km}, PWM₀=${item.plant.pwm0}‰`:'PID 档案';
      o.textContent=`${item.motorLabel} · ${MotorAutoTune.routeLabel(item.config?.route??3)} · ${kmText}`;
      sel.append(o);
    }
    if(savedMotorProfiles.some(x=>x.id===prev))sel.value=prev;
  }
  render();
}
async function loadMotorProfiles(){
  try{renderMotorProfileList(await window.tps.invoke('motor-profiles-list'));}catch{renderMotorProfileList([]);}
}
function syncAutotuneToStageTable(profiles){
  for(const [profKey,prof] of Object.entries(profiles||{})){
    const profileNum=Number(profKey);
    for(const [target,name] of [[0,'rise'],[1,'hold'],[2,'pulse']]){
      const g=pidGroups.find(x=>x.target===target&&x.profile===profileNum);
      if(g&&prof[name])fillStage(g,{target,profile:profileNum,...prof[name]});
    }
  }
}
$('autotune-profile-select').onchange=()=>{
  const found=savedMotorProfiles.find(x=>x.id===$('autotune-profile-select').value);
  if(found)renderAutotuneResult(found);
  render();
};
$('autotune-start').onclick=async()=>{
  if(autotuneBusy)return;
  const cfg={
    route:Number($('autotune-route').value),
    targetMmHg:Number($('autotune-target').value),
    style:$('autotune-style').value,
    motorLabel:$('autotune-label').value.trim(),
    syncOtherProfile:$('autotune-sync').checked,
    verifyClosedLoop:$('autotune-verify').checked
  };
  try{MotorAutoTune.validateConfig(cfg);}catch(e){showFailure('参数无效',e);return;}
  autotuneBusy=true;
  $('autotune-badge').textContent='辨识中';$('autotune-badge').className='tag warning';
  $('autotune-progress').value=2;
  $('autotune-status').textContent='正在启动电机一键自整定…';
  render();
  const runner=new MotorAutoTune.MotorAutoTuneRunner({
    pidCall,
    queryStatus:()=>query('status'),
    getLatestStatus:()=>live.latest(),
    getIdentity:()=>live.identity,
    now:()=>Date.now(),
    sleep:ms=>new Promise(r=>setTimeout(r,ms)),
    onProgress:({pct,message})=>{
      $('autotune-progress').value=pct;
      $('autotune-status').textContent=message;
      state('电机自整定：'+message);
    }
  });
  autotuneRunner=runner;
  try{
    const result=await runner.run(cfg);
    pidStream=true;
    syncAutotuneToStageTable(result.profiles);
    renderAutotuneResult(result);
    $('autotune-badge').textContent=result.verification?.ok?(result.verification.pass?'整定通过':'已应用 · 建议复核'):'已应用';
    $('autotune-badge').className='tag '+(result.verification?.ok&&!result.verification.pass?'warning':'');
    $('autotune-status').textContent='电机特性辨识与三阶段 PID 自动写入已完成；可保存为档案以便下次一键下发。';
    const holdGroup=pidGroups.find(x=>x.target===1&&x.profile===cfg.profile);
    if(holdGroup){selectPidMode('pressure');$('pid-group').value=`1:${cfg.profile}`;fillPid();drawPid();}
    state('电机一键自整定完成，三阶段 PID 已写入设备',false,true);
    const p=result.plant,v=result.verification;
    const h=result.profiles[cfg.profile].hold,r=result.profiles[cfg.profile].rise,pu=result.profiles[cfg.profile].pulse;
    showSuccess('电机一键自整定完成',
      `气路：${MotorAutoTune.routeLabel(cfg.route)} · 目标 ${cfg.targetMmHg} mmHg\n`+
      `电机特性：死区 ${p.pwm0}‰ · 斜率 ${p.km} mmHg/s/‰ · 滞后 ${Math.round(p.deadTimeS*1000)} ms · 漏气 τ=${p.tauLeakS} s\n`+
      `已写入 PID（RAM）：\n升压 (${r.kp}, ${r.ki}, ${r.kd}) / 保压 (${h.kp}, ${h.ki}, ${h.kd}) / 脉冲 (${pu.kp}, ${pu.ki}, ${pu.kd})\n`+
      (v?.ok?`闭环实测：超调 ${v.overshootPct}% · 稳态误差 ${v.steadyErrorMmHg} mmHg · 波动 ${v.ripplePpMmHg} mmHg`:'未执行闭环验证'));
  }catch(e){
    $('autotune-badge').textContent='已中止';$('autotune-badge').className='tag warning';
    $('autotune-status').textContent='电机自整定未完成：'+e.message;
    showFailure('电机一键自整定未完成',e);
  }finally{
    autotuneRunner=null;autotuneBusy=false;render();draw();
  }
};
$('autotune-abort').onclick=()=>{
  if(autotuneRunner?.running){
    $('autotune-status').textContent='正在中止并放气，恢复原有 PID 参数…';
    autotuneRunner.abort('用户手动中止自整定');
  }
};
$('autotune-save').onclick=()=>task(async()=>{
  if(!lastAutotuneResult)return;
  const label=$('autotune-label').value.trim()||lastAutotuneResult.motorLabel;
  const entry={...lastAutotuneResult,id:lastAutotuneResult.id||String(Date.now()),motorLabel:label};
  const list=await window.tps.invoke('motor-profiles-save',entry);
  lastAutotuneResult=list[0]||entry;
  renderMotorProfileList(list);
  if(list[0])$('autotune-profile-select').value=list[0].id;
  render();
  state('电机特性档案已保存：'+label,false,true);
  showSuccess('电机档案已保存',`${label}\n下次连接设备后可直接选择该档案一键下发全套 PID，无需再次调参。`);
});
$('autotune-export').onclick=()=>task(async()=>{
  if(!lastAutotuneResult)return;
  if(await window.tps.invoke('save-recording',{content:JSON.stringify(lastAutotuneResult,null,2),kind:'autotune'}))
    showSuccess('导出成功','已导出电机特性辨识与 PID 自整定完整 JSON 报告。');
});
$('autotune-copy-c').onclick=async()=>{
  if(!lastAutotuneResult)return;
  const snippet=lastAutotuneResult.firmwareSnippet||MotorAutoTune.formatFirmwareSnippet(lastAutotuneResult);
  try{
    await navigator.clipboard.writeText(snippet);
    state('已复制固件默认 PID C 代码片段',false,true);
    showSuccess('已复制到剪贴板','可直接粘贴替换 Modules/Pressure/treatment_pressure_control.c 中的默认 PID 表，编译后永久生效：\n\n'+snippet);
  }catch(e){showFailure('复制失败',e);}
};
$('autotune-profile-apply').onclick=async()=>{
  if(pidBusy||autotuneBusy)return;
  const item=savedMotorProfiles.find(x=>x.id===$('autotune-profile-select').value);
  if(!item)return;
  pidBusy=true;render();
  let count=0;
  try{
    const confirmedProfiles={};
    for(const [profKey,prof] of Object.entries(item.profiles||{})){
      const profileNum=Number(profKey);
      confirmedProfiles[profileNum]={...prof};
      for(const [target,name] of [[0,'rise'],[1,'hold'],[2,'pulse']]){
        const g=prof[name];
        const v=await pidCall('set',[target,profileNum,g.kp,g.ki,g.kd]);
        confirmedProfiles[profileNum][name]={kp:v.kp,ki:v.ki,kd:v.kd};
        count++;
      }
    }
    syncAutotuneToStageTable(confirmedProfiles);
    renderAutotuneResult(item);
    state(`已一键下发档案「${item.motorLabel}」的 ${count} 组压力 PID`,false,true);
    showSuccess('电机档案 PID 下发成功',`${item.motorLabel}\n已向设备写入并回读确认 ${count} 组压力 PID 参数（RAM 临时生效）。`);
  }catch(e){showFailure('档案 PID 下发未完成',`已完成 ${count} 组。${e.message}`);}
  finally{pidBusy=false;render();}
};
$('autotune-profile-delete').onclick=()=>task(async()=>{
  const id=$('autotune-profile-select').value;
  if(!id)return;
  renderMotorProfileList(await window.tps.invoke('motor-profiles-delete',id));
  state('已删除选中的电机档案');
});
refresh().then(()=>loadMotorProfiles()).then(()=>state('就绪 · 等待连接设备')).catch(e=>showFailure('初始化失败',e));
