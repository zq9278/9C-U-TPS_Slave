'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const AT=require('./platform/autotune.js');
const {valid}=require('./devices/tps130/commands.js');

/**
 * Virtual hardware harness driving MotorAutoTuneRunner against a firmware-faithful
 * 2ms PidController + SetHoldPwm + PneumaticCuff simulator, using a fast virtual clock.
 */
function makeHarness(plantParams,options={}){
  const plant=AT.createSimulatedPlant(plantParams);
  const route=options.route??3;
  const profile=AT.routeProfile(route);
  const profiles={
    0:{0:{kp:0.5,ki:0,kd:0},1:{kp:0.6,ki:0.5,kd:0},2:{kp:0.3,ki:0,kd:0}},
    1:{0:{kp:0.5,ki:0,kd:0},1:{kp:0.6,ki:0.5,kd:0},2:{kp:0.3,ki:0,kd:0}}
  };
  let simTime=10000;
  let ackSeq=0;
  let activeHoldSession=0;
  let holdDeadline=0;
  let streamOn=false;
  let deviceRunning=options.deviceRunning??0;
  let initialPress=options.initialPress??0;
  let lastStatus={time:simTime,deviceTick:simTime,running:deviceRunning,values:{pressL:initialPress,pressR:initialPress,tempL:30,tempR:30}};
  let timers=[];
  let nextTimerId=1;
  const commands=[];
  const progressLog=[];
  let runner=null;

  function stepVirtual(ms){
    const chunks=Math.max(1,Math.round(ms/100));
    const stepSize=ms/chunks;
    for(let i=0;i<chunks;i++){
      simTime+=stepSize;
      if(activeHoldSession&&simTime>=holdDeadline){
        activeHoldSession=0;
        plant.stopHold();
      }
      const st=plant.stepMs(stepSize);
      const pVal=initialPress>0&&!st.holdActive&&st.trueP===0?initialPress:st.p;
      lastStatus={time:simTime,deviceTick:simTime,running:deviceRunning,values:{pressL:pVal,pressR:pVal,tempL:30,tempR:30}};
      if(streamOn&&activeHoldSession&&runner){
        const g=profiles[profile][1];
        runner.onPidSample({
          time:simTime,
          deviceTick:simTime,
          values:{
            target:1,profile,tick:simTime,
            kp:g.kp,ki:g.ki,kd:g.kd,
            p:0,i:0,d:0,error:st.holdTarget-pVal,
            output:st.pidOut,mapped:st.mapped,
            setpoint:st.holdTarget,measurement:pVal
          }
        });
      }
      // Fire due virtual timers
      const due=timers.filter(t=>t.due<=simTime);
      timers=timers.filter(t=>t.due>simTime);
      for(const t of due)t.fn();
    }
  }

  const api={
    now:()=>simTime,
    setTimer:(fn,ms)=>{const id=nextTimerId++;timers.push({id,due:simTime+ms,fn});return id;},
    clearTimer:id=>{timers=timers.filter(t=>t.id!==id);},
    sleep:async ms=>{stepVirtual(ms);},
    queryStatus:async()=>{
      if(runner)runner.onStatusSample(lastStatus);
    },
    getLatestStatus:()=>lastStatus,
    getIdentity:()=>({app:'0.1.5',hw:'1',target:'0x9C01'}),
    onProgress:p=>progressLog.push(p),
    pidCall:async(op,args)=>{
      const req=++ackSeq;
      const cmd=`pid ${op} ${req} ${args.join(' ')}`;
      // Every single command emitted MUST pass strict whitelist validation!
      assert.equal(valid(cmd),true,`Generated RTT command failed whitelist: ${cmd}`);
      commands.push({op,args:[...args],t:simTime});
      if(op==='stream'){streamOn=!!args[0];return {ack:req,ok:1,stream:args[0]};}
      if(op==='get'){
        const [target,prof]=args;
        return {ack:req,ok:1,target,profile:prof,...profiles[prof][target]};
      }
      if(op==='set'){
        const [target,prof,kp,ki,kd]=args;
        profiles[prof][target]={kp,ki,kd};
        if(prof===profile)plant.setGains(target,kp,ki,kd);
        return {ack:req,ok:1,target,profile:prof,kp,ki,kd,volatile:1};
      }
      if(op==='hold'){
        const [r,val]=args;
        if(r===0){activeHoldSession=0;plant.stopHold();return {ack:req,ok:1};}
        if(r===4){
          assert.equal(val,activeHoldSession,'Lease renewal must match active hold session');
          holdDeadline=simTime+2000;
          return {ack:req,ok:1};
        }
        activeHoldSession=req;
        holdDeadline=simTime+2000;
        plant.startHold(val);
        return {ack:req,ok:1};
      }
      throw Error('Unexpected op '+op);
    }
  };
  runner=new AT.MotorAutoTuneRunner(api);
  return {runner,plant,profiles,commands,progressLog};
}

test('validateConfig enforces safe pressure bounds and computes safety ceiling below 550 mmHg',()=>{
  const cfg=AT.validateConfig({route:3,targetMmHg:220,style:'balanced'});
  assert.equal(cfg.profile,1);
  assert.equal(cfg.safetyCeilingMmHg,285);
  assert.equal(AT.validateConfig({route:1,targetMmHg:400}).safetyCeilingMmHg,465);
  assert.throws(()=>AT.validateConfig({route:4,targetMmHg:200}));
  assert.throws(()=>AT.validateConfig({route:3,targetMmHg:50}));
  assert.throws(()=>AT.validateConfig({route:3,targetMmHg:450}));
});

test('one-click autotune identifies diverse motors and converges cleanly without manual PID tuning',async()=>{
  const cases=[
    {name:'nominal motor (dual)',route:3,target:200,style:'balanced',plant:{km:4.0,pwm0:25,leakRate:0.05,deadTimeS:0.10}},
    {name:'weak motor (dual)',route:3,target:200,style:'balanced',plant:{km:1.6,pwm0:27,leakRate:0.04,deadTimeS:0.12}},
    {name:'strong motor (dual)',route:3,target:220,style:'balanced',plant:{km:9.5,pwm0:22,leakRate:0.05,deadTimeS:0.08}},
    {name:'high-deadzone motor (>30‰ stall)',route:3,target:200,style:'balanced',plant:{km:5.5,pwm0:32,leakRate:0.05,deadTimeS:0.10}},
    {name:'leaky cuff (high leak)',route:3,target:180,style:'balanced',plant:{km:5.0,pwm0:24,leakRate:0.16,deadTimeS:0.09}},
    {name:'single-eye left route (conservative)',route:1,target:200,style:'conservative',plant:{km:6.5,pwm0:24,leakRate:0.05,deadTimeS:0.09}},
  ];

  for(const tc of cases){
    const h=makeHarness(tc.plant,{route:tc.route});
    const res=await h.runner.run({
      route:tc.route,targetMmHg:tc.target,style:tc.style,
      syncOtherProfile:true,verifyClosedLoop:true,motorLabel:tc.name
    });
    // Must produce valid plant identification & firmware snippet
    assert.ok(res.plant.km>0.2&&res.plant.km<40,`${tc.name}: valid km=${res.plant.km}`);
    assert.ok(res.plant.tauLeakS>1&&res.plant.tauLeakS<200,`${tc.name}: valid tauLeak=${res.plant.tauLeakS}`);
    assert.ok(res.firmwareSnippet.includes('s_press_pid_dual_eye'),`${tc.name}: firmware C snippet present`);
    // Both profiles applied via pid set
    assert.ok(res.profiles[0]&&res.profiles[1],`${tc.name}: both single and dual profiles generated`);
    // Closed-loop verification MUST pass!
    assert.equal(res.verification.ok,true,`${tc.name}: verification ran`);
    assert.equal(res.verification.pass,true,`${tc.name}: verification PASS failed -> ${JSON.stringify(res.verification)}`);
    assert.ok(res.verification.overshootPct<=8.0,`${tc.name}: overshoot=${res.verification.overshootPct}%`);
    assert.ok(Math.abs(res.verification.steadyErrorMmHg)<=8.0,`${tc.name}: ess=${res.verification.steadyErrorMmHg}`);
    // Strong motor must get lower Kp than weak motor; single/dual scaling respected
    assert.ok(h.commands.some(c=>c.op==='hold'&&c.args[0]===4),`${tc.name}: hold lease renewed`);
    assert.equal(h.commands.at(-1).op,'hold',`${tc.name}: ends with hold stop`);
    assert.equal(h.commands.at(-1).args[0],0,`${tc.name}: hold stopped cleanly`);
  }
});

test('strong motor automatically receives strictly lower Kp than weak motor',async()=>{
  const weakH=makeHarness({km:1.5,pwm0:26,leakRate:0.04,deadTimeS:0.10});
  const strongH=makeHarness({km:10.0,pwm0:22,leakRate:0.04,deadTimeS:0.10});
  const weakRes=await weakH.runner.run({route:3,targetMmHg:200,style:'balanced',verifyClosedLoop:false});
  const strongRes=await strongH.runner.run({route:3,targetMmHg:200,style:'balanced',verifyClosedLoop:false});
  assert.ok(strongRes.profiles[1].hold.kp < weakRes.profiles[1].hold.kp * 0.4,
    `Expected strong Kp (${strongRes.profiles[1].hold.kp}) << weak Kp (${weakRes.profiles[1].hold.kp})`);
  assert.ok(strongRes.profiles[1].rise.kp < weakRes.profiles[1].rise.kp * 0.4);
  assert.ok(strongRes.profiles[1].pulse.kp < weakRes.profiles[1].pulse.kp * 0.4);
});

test('safety guards reject busy/pressurized device and restore original PIDs on stalled pump or abort',async()=>{
  // 1. Reject while treatment is running
  const busyH=makeHarness({km:4},{deviceRunning:1});
  await assert.rejects(()=>busyH.runner.run({route:3,targetMmHg:200}),/正在治疗运行/);
  assert.equal(busyH.commands.length,0,'No actuator commands sent when device busy');

  // 2. Reject when residual cuff pressure > 35 mmHg
  const pressH=makeHarness({km:4},{initialPress:60});
  await assert.rejects(()=>pressH.runner.run({route:3,targetMmHg:200}),/余压过高/);
  assert.equal(pressH.commands.length,0);

  // 3. Disconnected hose / stalled motor (km=0.01 -> <15 mmHg rise) fails and restores original PIDs!
  const stallH=makeHarness({km:0.01,pwm0:25,leakRate:0.2,deadTimeS:0.1});
  await assert.rejects(()=>stallH.runner.run({route:3,targetMmHg:200}),/建压幅度过小/);
  assert.equal(stallH.profiles[1][1].kp,0.6,'Hold Kp restored after stalled motor failure');
  assert.equal(stallH.profiles[1][1].ki,0.5,'Hold Ki restored after stalled motor failure');
  assert.equal(stallH.commands.some(c=>c.op==='hold'&&c.args[0]===0),true,'Hold stopped on failure');

  // 4. Manual abort during step_mid stops hold and restores original PIDs!
  const abortH=makeHarness({km:3.5,pwm0:25,leakRate:0.05,deadTimeS:0.1});
  const origProgress=abortH.runner.api.onProgress;
  abortH.runner.api.onProgress=p=>{
    origProgress(p);
    if(p.phase==='step_mid')abortH.runner.abort('测试手动中止');
  };
  await assert.rejects(()=>abortH.runner.run({route:3,targetMmHg:200}),/测试手动中止/);
  assert.equal(abortH.profiles[1][1].kp,0.6,'Hold Kp restored after manual abort');
  assert.equal(abortH.profiles[1][1].ki,0.5,'Hold Ki restored after manual abort');

  // 5. Over-pressure safety ceiling triggers immediate abort and restores original PIDs!
  const overH=makeHarness({km:45.0,pwm0:10,leakRate:0.01,deadTimeS:0.25});
  await assert.rejects(()=>overH.runner.run({route:3,targetMmHg:150}),/软件安全上限保护触发/);
  assert.equal(overH.profiles[1][1].kp,0.6,'Hold Kp restored after over-pressure abort');
  assert.equal(overH.commands.at(-1).op==='set'||overH.commands.some(c=>c.op==='hold'&&c.args[0]===0),true,'Hold stopped on over-pressure');
});
