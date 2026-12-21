(function(root,factory){
  const api=factory();
  if(typeof module==='object'&&module.exports)module.exports=api;
  else root.MotorAutoTune=api;
})(typeof globalThis!=='undefined'?globalThis:this,function(){
  'use strict';

  // Exact actuator constants from Modules/Pressure/treatment_pressure_control.c
  const PUMP_MIN_PWM=30;      // ‰ (3.0%)
  const PUMP_MAX_PWM=50;      // ‰ (5.0%)
  const PUMP_RAW_MAX=25;      // PID raw output mapping to PUMP_MAX_PWM
  const PWM_PER_RAW=(PUMP_MAX_PWM-PUMP_MIN_PWM)/PUMP_RAW_MAX; // 0.8 ‰ per raw unit
  const INTEGRAL_MAX=12;      // PidController integral_max in firmware
  const HOLD_SLEW_FULL_S=0.16;// 64 ticks * 2.5 ms/tick
  const FIRM_OVERPRESSURE_MMHG=550;

  const STYLES={
    conservative:{id:'conservative',label:'平稳优先（低超调）',lambda:3.4,minTauC:0.50,riseScale:0.72,pulseScale:0.58,riseKiRatio:0.0,kdFactor:0.0},
    balanced:{id:'balanced',label:'均衡标准（推荐）',lambda:2.5,minTauC:0.36,riseScale:0.80,pulseScale:0.65,riseKiRatio:0.15,kdFactor:0.0},
    fast:{id:'fast',label:'快速响应',lambda:1.85,minTauC:0.26,riseScale:0.88,pulseScale:0.74,riseKiRatio:0.22,kdFactor:0.10}
  };

  function clamp(value,min,max){return Math.min(max,Math.max(min,value));}
  function round4(value){return Math.round(value*10000)/10000;}
  function round2(value){return Math.round(value*100)/100;}
  function mean(values){return values.length?values.reduce((a,b)=>a+b,0)/values.length:0;}

  function routeProfile(route){return Number(route)===3?1:0;}
  function routeLabel(route){return ({1:'左眼（单眼）',2:'右眼（单眼）',3:'双眼'})[Number(route)]||'未知气路';}

  function routePressure(statusSample,route){
    if(!statusSample||!statusSample.values)return NaN;
    const L=statusSample.values.pressL,R=statusSample.values.pressR;
    if(Number(route)===1)return Number.isFinite(L)?L:NaN;
    if(Number(route)===2)return Number.isFinite(R)?R:NaN;
    if(Number.isFinite(L)&&Number.isFinite(R))return Math.max(L,R);
    return Number.isFinite(L)?L:Number.isFinite(R)?R:NaN;
  }

  function validateConfig(raw={}){
    const route=Number(raw.route??3);
    const targetMmHg=Number(raw.targetMmHg??200);
    const style=STYLES[raw.style]?raw.style:'balanced';
    const syncOtherProfile=raw.syncOtherProfile!==false;
    const verifyClosedLoop=raw.verifyClosedLoop!==false;
    const motorLabel=String(raw.motorLabel||'').trim().slice(0,48);
    if(![1,2,3].includes(route))throw Error('请选择有效的测试气路（左眼 / 右眼 / 双眼）');
    if(!Number.isFinite(targetMmHg)||!Number.isInteger(targetMmHg)||targetMmHg<100||targetMmHg>400)
      throw Error('目标测试压力须为 100–400 mmHg 的整数');
    const safetyCeilingMmHg=Math.min(targetMmHg+65,480);
    return {route,profile:routeProfile(route),targetMmHg,style,syncOtherProfile,verifyClosedLoop,motorLabel,safetyCeilingMmHg};
  }

  /**
   * Compute smoothed dP/dt (mmHg/s) using central differences on sorted samples.
   * Each sample: {t: seconds, p: mmHg, pwm: permille, phase: string}
   */
  function computeSlopes(samples){
    const out=[];
    for(let i=0;i<samples.length;i++){
      const prev=samples[Math.max(0,i-1)],next=samples[Math.min(samples.length-1,i+1)];
      const dt=next.t-prev.t;
      const dpdt=dt>0.02?(next.p-prev.p)/dt:0;
      out.push({...samples[i],dpdt});
    }
    return out;
  }

  /**
   * Estimate sealed pneumatic leakage rate a (1/s) from PWM=0, VALVE=1 coasting segment:
   *   dP/dt = -a * P  =>  ln(P(t)/P0) = -a * (t - t0)
   */
  function estimateLeakRate(leakSamples){
    const valid=leakSamples.filter(s=>Number.isFinite(s.t)&&Number.isFinite(s.p)&&s.p>10);
    if(valid.length<4)return {a:0.015,tauLeakS:66.7,r2:0,dropRateMmHgPerS:0,valid:false};
    // Skip first 0.2s after PWM drop to avoid pump spin-down transient.
    const t0=valid[0].t;
    const trimmed=valid.filter(s=>s.t-t0>=0.2);
    const pts=trimmed.length>=4?trimmed:valid;
    const baseT=pts[0].t,baseP=pts[0].p;
    let sumT2=0,sumTY=0,sumY=0;
    const ys=[];
    for(const s of pts){
      const dt=s.t-baseT;
      const y=-Math.log(Math.max(s.p,1)/baseP); // expect y = a * dt
      ys.push({dt,y});
      sumT2+=dt*dt;
      sumTY+=dt*y;
      sumY+=y;
    }
    const aRaw=sumT2>1e-6?sumTY/sumT2:0;
    const a=clamp(aRaw,0.001,0.45);
    const yMean=sumY/ys.length;
    let ssTot=0,ssRes=0;
    for(const item of ys){
      ssTot+=(item.y-yMean)**2;
      ssRes+=(item.y-a*item.dt)**2;
    }
    const r2=ssTot>1e-9?clamp(1-ssRes/ssTot,0,1):1;
    const totalDt=Math.max(pts[pts.length-1].t-pts[0].t,0.1);
    const dropRateMmHgPerS=Math.max(0,(pts[0].p-pts[pts.length-1].p)/totalDt);
    return {a,tauLeakS:1/a,r2,dropRateMmHgPerS,valid:true};
  }

  /**
   * Estimate vent valve decay time constant tau_vent (s) from post-hold venting.
   */
  function estimateVentTau(ventSamples){
    const valid=ventSamples.filter(s=>Number.isFinite(s.t)&&Number.isFinite(s.p)&&s.p>5);
    if(valid.length<3)return {tauVentS:null,ventOk:true};
    const p0=valid[0].p,t0=valid[0].t;
    let sumT2=0,sumTY=0;
    for(const s of valid){
      const dt=s.t-t0;
      if(dt<=0)continue;
      const y=-Math.log(Math.max(s.p,1)/Math.max(p0,1));
      sumT2+=dt*dt;
      sumTY+=dt*y;
    }
    const rate=sumT2>1e-6?sumTY/sumT2:0;
    if(rate<=0.05)return {tauVentS:null,ventOk:false};
    const tau=1/rate;
    return {tauVentS:round2(tau),ventOk:tau<4.0};
  }

  function interpPwm(samples,tQuery){
    if(!samples.length)return 0;
    if(tQuery<=samples[0].t)return samples[0].pwm;
    if(tQuery>=samples[samples.length-1].t)return samples[samples.length-1].pwm;
    let lo=0,hi=samples.length-1;
    while(hi-lo>1){
      const mid=(lo+hi)>>1;
      if(samples[mid].t<=tQuery)lo=mid;else hi=mid;
    }
    const s0=samples[lo],s1=samples[hi];
    const dt=s1.t-s0.t;
    if(dt<=1e-6)return s0.pwm;
    return s0.pwm+(s1.pwm-s0.pwm)*(tQuery-s0.t)/dt;
  }

  /**
   * Identify physical motor + pneumatic model from multi-phase step excitation data:
   *   dP/dt + a * P(t) = Km * max(PWM(t - L) - pwm0, 0)   for PWM > 0
   */
  function identifyMotorPlant(rawSamples,options={}){
    const targetMmHg=Number(options.targetMmHg??200);
    const route=Number(options.route??3);
    const basePressureMmHg=Number(options.basePressureMmHg??0);
    if(!Array.isArray(rawSamples)||rawSamples.length<8)
      throw Error('采集到的有效辨识样本不足，请检查 RTT 连接与气路状态');

    const sorted=[...rawSamples]
      .filter(s=>Number.isFinite(s.t)&&Number.isFinite(s.p)&&Number.isFinite(s.pwm))
      .sort((a,b)=>a.t-b.t);
    if(sorted.length<8)throw Error('有效数值样本不足，无法辨识电机特性');

    const peakP=sorted.reduce((m,s)=>Math.max(m,s.p),basePressureMmHg);
    const totalRise=peakP-basePressureMmHg;
    if(totalRise<15)throw Error(`建压幅度过小（仅上升 ${totalRise.toFixed(1)} mmHg），请检查气泵供电、气路连接及眼罩密封性`);

    // 1. Sealed leakage identification
    const leakSeg=sorted.filter(s=>s.phase==='leak_coast');
    const leak=estimateLeakRate(leakSeg);
    const a=leak.a;

    // 2. Active pumping excitation segment
    const pumpSeg=sorted.filter(s=>s.phase==='step_low'||s.phase==='step_mid'||s.phase==='step_high');
    const sloped=computeSlopes(pumpSeg);
    if(sloped.length<6)throw Error('加压阶段样本不足，无法拟合电机流量曲线');

    // Estimate onset dead-time L_onset from step_low start until P rises >= 3 mmHg
    const firstActive=pumpSeg.find(s=>s.pwm>=PUMP_MIN_PWM-0.5);
    let onsetDelayS=0.12;
    if(firstActive){
      const risePt=pumpSeg.find(s=>s.t>=firstActive.t&&s.p>=firstActive.p+3.0);
      if(risePt){
        const dt=risePt.t-firstActive.t;
        if(dt>0.01&&dt<1.5)onsetDelayS=clamp(dt,0.03,0.60);
      }
    }

    // 3. Sweep dead-time L in [0.02, 0.40] s to maximize fit of Q = dP/dt + a*P vs PWM(t - L)
    // Skip samples right after a phase transition (first 0.15s) to exclude slew/median transient.
    const phaseStarts=new Map();
    for(const s of sloped){if(!phaseStarts.has(s.phase))phaseStarts.set(s.phase,s.t);}
    const cleanIdx=[];
    for(let i=1;i<sloped.length-1;i++){
      const s=sloped[i];
      if(s.pwm<PUMP_MIN_PWM-0.5)continue;
      if(s.t-phaseStarts.get(s.phase)<0.15)continue;
      if(s.p>=targetMmHg*0.97)continue; // avoid setpoint clipping boundary
      cleanIdx.push(i);
    }
    const fitIndices=cleanIdx.length>=5?cleanIdx:sloped.map((_,i)=>i).filter(i=>sloped[i].pwm>=PUMP_MIN_PWM-0.5);

    let best=null;
    const lagGrid=[];
    for(let lag=0.02;lag<=0.401;lag+=0.02)lagGrid.push(Number(lag.toFixed(2)));

    for(const lag of lagGrid){
      const pairs=[];
      for(const i of fitIndices){
        const s=sloped[i];
        const pwmLagged=interpPwm(pumpSeg,s.t-lag);
        if(pwmLagged<PUMP_MIN_PWM-0.5)continue;
        const q=s.dpdt+a*s.p;
        if(Number.isFinite(q)&&q>-5)pairs.push({x:pwmLagged,y:Math.max(0,q),phase:s.phase});
      }
      if(pairs.length<4)continue;
      // Fit linear Q = km * x + c  (where pwm0 = -c / km)
      const xMean=mean(pairs.map(p=>p.x));
      const yMean=mean(pairs.map(p=>p.y));
      let sxx=0,sxy=0,syy=0;
      for(const p of pairs){
        const dx=p.x-xMean,dy=p.y-yMean;
        sxx+=dx*dx;sxy+=dx*dy;syy+=dy*dy;
      }
      let km,pwm0,r2;
      if(sxx>4.0&&sxy>0){
        km=sxy/sxx;
        const c=yMean-km*xMean;
        pwm0=-c/km;
        let ssRes=0;
        for(const p of pairs){
          const pred=Math.max(0,km*(p.x-pwm0));
          ssRes+=(p.y-pred)**2;
        }
        r2=syy>1e-6?clamp(1-ssRes/syy,0,1):0.85;
      }else{
        // Narrow PWM excitation (e.g. very strong motor reached target in step_low alone)
        // Use physically grounded nominal intercept pwm0 = 24‰ to get secant slope km.
        pwm0=24.0;
        km=Math.max(0.25,yMean/Math.max(xMean-pwm0,2.0));
        r2=0.75;
      }
      if(km<=0.05)continue;
      // Mild preference near measured onsetDelayS when R^2 is tied.
      const score=r2-0.08*Math.abs(lag-onsetDelayS);
      if(!best||score>best.score){
        best={lag,km,pwm0,r2,score,pairs,narrowSpan:sxx<=4.0};
      }
    }

    if(!best){
      // Last-resort fallback from overall average inflation rate
      const active=sloped.filter(s=>s.pwm>=PUMP_MIN_PWM-0.5);
      const qAvg=Math.max(2.0,mean(active.map(s=>Math.max(0,s.dpdt+a*s.p))));
      const pwmAvg=mean(active.map(s=>s.pwm))||38;
      const pwm0=24.0;
      best={lag:onsetDelayS,km:Math.max(0.25,qAvg/Math.max(pwmAvg-pwm0,2)),pwm0,r2:0.5,pairs:[],narrowSpan:true};
    }

    // Clamp identified motor parameters to physically sound bounds
    const km=clamp(best.km,0.2,40.0);
    const pwm0=clamp(best.pwm0,0.0,47.5);
    const deadTimeS=clamp(best.narrowSpan?onsetDelayS:0.5*(best.lag+onsetDelayS),0.04,0.60);
    const ku=km*PWM_PER_RAW; // mmHg/s per unit PID raw output u (0..25)

    // Measure empirical rates at low (~30‰), mid (~40‰), high (~50‰)
    const rateOf=phase=>{
      const pts=sloped.filter(s=>s.phase===phase&&s.pwm>=PUMP_MIN_PWM-0.5&&s.p<targetMmHg*0.95);
      if(pts.length<2)return null;
      return Math.max(0,mean(pts.map(s=>s.dpdt+a*s.p)));
    };
    const r30Emp=rateOf('step_low');
    const r40Emp=rateOf('step_mid');
    const r50Emp=rateOf('step_high');
    const r30=r30Emp!==null?r30Emp:Math.max(0,km*(PUMP_MIN_PWM-pwm0));
    const r40=r40Emp!==null?r40Emp:Math.max(0,km*(40-pwm0));
    const r50=r50Emp!==null?r50Emp:Math.max(0.5,km*(PUMP_MAX_PWM-pwm0));

    // Steady-state equilibrium at targetMmHg
    const leakFlowAtTarget=a*targetMmHg; // mmHg/s
    const pwmEq=pwm0+leakFlowAtTarget/km;
    const intermittentHold=pwmEq<PUMP_MIN_PWM;
    const minDutyFraction=intermittentHold&&r30>0.5?clamp(leakFlowAtTarget/r30,0,1):1.0;
    const rawOutputEq=intermittentHold?0:clamp((pwmEq-PUMP_MIN_PWM)/PWM_PER_RAW,0,PUMP_RAW_MAX);

    // Vent check
    const ventSeg=sorted.filter(s=>s.phase==='vent_check');
    const vent=estimateVentTau(ventSeg);

    // Strength classification (empirical for TPS130 pneumatic cuffs)
    let strengthGrade='正常';
    if(r50<45||pwmEq>46)strengthGrade='偏弱（建议核查泵电压/气路阻力）';
    else if(r50>180||r30>65)strengthGrade='偏强（已自动降低增益防超调）';

    const warnings=[];
    if(pwm0>=PUMP_MIN_PWM)warnings.push(`电机有效起动阈值约 ${pwm0.toFixed(1)}‰，高于最低 30‰ 档位`);
    if(leak.tauLeakS<4.0)warnings.push(`保压漏气偏快（τ_leak=${leak.tauLeakS.toFixed(1)} s），请检查气路/眼罩密封`);
    if(!vent.ventOk)warnings.push('放气衰减偏慢，请检查波形放气阀是否通畅');
    if(best.r2<0.65)warnings.push(`模型拟合优度偏低（R²=${best.r2.toFixed(2)}），建议关注闭环验证曲线`);
    if(pwmEq>PUMP_MAX_PWM*0.92)warnings.push(`维持 ${targetMmHg} mmHg 所需占空比接近 50‰ 上限，裕量不足`);

    return {
      route,
      profile:routeProfile(route),
      targetMmHg,
      basePressureMmHg:round2(basePressureMmHg),
      peakPressureMmHg:round2(peakP),
      km:round4(km),                    // mmHg/s per ‰ PWM
      ku:round4(ku),                    // mmHg/s per PID output unit
      pwm0:round2(pwm0),                // ‰ effective deadzone intercept
      deadTimeS:round4(deadTimeS),      // s total loop dead-time
      leakRatePerS:round4(a),           // 1/s
      tauLeakS:round2(leak.tauLeakS),   // s
      leakDropRate:round2(leak.dropRateMmHgPerS),
      tauVentS:vent.tauVentS,
      ventOk:vent.ventOk,
      rate30:round2(r30),
      rate40:round2(r40),
      rate50:round2(r50),
      pwmEq:round2(clamp(pwmEq,0,60)),
      rawOutputEq:round2(rawOutputEq),
      intermittentHold,
      minDutyFraction:round2(minDutyFraction),
      fitR2:round4(best.r2),
      narrowSpan:best.narrowSpan,
      strengthGrade,
      warnings,
      sampleCount:sorted.length
    };
  }

  /**
   * Synthesize Rise / Hold / Pulse PID gains for the identified motor & pneumatic plant
   * using SIMC (Skogestad IMC) adapted to STM32G070 firmware's exact PWM mapping,
   * hold slew limit (160ms full swing), derivative-on-measurement, and integral_max=12.
   */
  function synthesizeStagePids(plant,options={}){
    const style=STYLES[options.style]||STYLES.balanced;
    const ku=Math.max(plant.ku,0.15);
    const a=Math.max(plant.leakRatePerS,0.001);
    const tauLeak=1/a;

    // Effective lag in HOLD includes SetHoldPwm upward slew (~half full stroke = 0.08 s).
    const lHold=clamp(plant.deadTimeS+HOLD_SLEW_FULL_S*0.5,0.08,0.80);
    const tauC=Math.max(style.lambda*lHold,style.minTauC);

    // Core SIMC formula for FOPDT/IPDT: Kp = 1 / (Ku * (tauC + L_eff))
    let kpHold=1/(ku*(tauC+lHold));

    // When minimum 30‰ floor already delivers high inflation rate (strong motor),
    // damp Kp slightly to prevent bang-bang overshoot at the 0 <-> 30‰ discontinuity.
    if(plant.rate30>35){
      const floorDamp=clamp(35/plant.rate30,0.52,1.0);
      kpHold*=0.65+0.35*floorDamp;
    }

    // SIMC integral time Ti = min(tau_leak, 4*(tauC + L_eff))
    const tiHold=Math.min(tauLeak,4*(tauC+lHold));
    let kiHold=kpHold/Math.max(tiHold,0.4);

    // Firmware integral clamp check: I_max = ki * 12 must comfortably cover steady-state leak u_eq.
    if(!plant.intermittentHold&&plant.rawOutputEq>0.5){
      const minKiForLeak=(1.35*plant.rawOutputEq)/INTEGRAL_MAX;
      if(kiHold<minKiForLeak)kiHold=Math.min(minKiForLeak,kpHold*2.2);
    }else if(plant.intermittentHold){
      // Intermittent pulsing below 30‰ needs gentler Ki to avoid integral windup bursts.
      kiHold*=0.75;
    }

    const kdHold=(style.kdFactor>0&&plant.fitR2>=0.70)?kpHold*lHold*style.kdFactor:0;

    // Rise & Pulse stages do not use SetHoldPwm slew, so scale cleanly from Kp_hold
    const kpRise=kpHold*style.riseScale;
    const kiRise=Math.min(kiHold*style.riseKiRatio,0.20);
    const kdRise=0;

    const kpPulse=kpHold*style.pulseScale;
    const kiPulse=0;
    const kdPulse=0;

    const pack=(kp,ki,kd)=>({
      kp:round4(clamp(kp,0.01,50)),
      ki:round4(clamp(ki,0,50)),
      kd:round4(clamp(kd,0,10))
    });

    const primary={
      profile:plant.profile,
      measured:true,
      rise:pack(kpRise,kiRise,kdRise),
      hold:pack(kpHold,kiHold,kdHold),
      pulse:pack(kpPulse,kiPulse,kdPulse)
    };

    // Dual-eye cuff compliance is ~1.75x single-eye compliance:
    // Dual -> Single scales gains down (~0.60x); Single -> Dual scales gains up (~1.55x).
    const scaleOther=plant.profile===1?0.60:1.55;
    const other={
      profile:plant.profile===1?0:1,
      measured:false,
      scaleFactor:scaleOther,
      rise:pack(kpRise*scaleOther,kiRise*scaleOther,kdRise*scaleOther),
      hold:pack(kpHold*scaleOther,kiHold*scaleOther,kdHold*scaleOther),
      pulse:pack(kpPulse*scaleOther,kiPulse*scaleOther,kdPulse*scaleOther)
    };

    return {
      style:style.id,
      tauC:round4(tauC),
      lHold:round4(lHold),
      profiles:{[primary.profile]:primary,[other.profile]:other},
      primaryProfile:primary.profile
    };
  }

  /**
   * Evaluate closed-loop step verification metrics on a hold segment.
   * samples: [{t (s), p (mmHg), pwm (‰)}]
   */
  function evaluateStepResponse(samples,targetMmHg){
    const valid=samples.filter(s=>Number.isFinite(s.t)&&Number.isFinite(s.p)).sort((a,b)=>a.t-b.t);
    if(valid.length<5){
      return {ok:false,reason:'闭环验证样本不足',sampleCount:valid.length};
    }
    const t0=valid[0].t,p0=valid[0].p;
    const span=Math.max(targetMmHg-p0,1);
    const p10=p0+0.10*span,p90=p0+0.90*span;
    const t10=valid.find(s=>s.p>=p10)?.t;
    const t90=valid.find(s=>s.p>=p90)?.t;
    const riseTimeS=(t10!==undefined&&t90!==undefined)?round2(Math.max(0,t90-t10)):null;

    const peakP=valid.reduce((m,s)=>Math.max(m,s.p),-Infinity);
    const overshootMmHg=Math.max(0,peakP-targetMmHg);
    const overshootPct=round2((overshootMmHg/targetMmHg)*100);

    // Steady-state window: after reaching 92% of target (plus 0.6s), or last 2.2s
    const tEnd=valid[valid.length-1].t;
    const reachedPt=valid.find(s=>s.p>=targetMmHg*0.92);
    const ssCut=reachedPt
      ?Math.max(reachedPt.t+0.6,tEnd-2.2)
      :Math.max(t0+(tEnd-t0)*0.60,tEnd-2.0);
    const ss=valid.filter(s=>s.t>=ssCut);
    const ssPts=ss.length>=5?ss:valid.slice(-Math.min(8,valid.length));
    const ssMean=mean(ssPts.map(s=>s.p));
    const steadyErrorMmHg=round2(ssMean-targetMmHg);
    const ssMin=ssPts.reduce((m,s)=>Math.min(m,s.p),Infinity);
    const ssMax=ssPts.reduce((m,s)=>Math.max(m,s.p),-Infinity);
    const ripplePpMmHg=round2(ssMax-ssMin);
    const rmseMmHg=round2(Math.sqrt(mean(ssPts.map(s=>(s.p-targetMmHg)**2))));
    const avgPwm=round2(mean(ssPts.map(s=>Number.isFinite(s.pwm)?s.pwm:0)));
    const onDutyPct=round2(mean(ssPts.map(s=>s.pwm>0?100:0)));

    // Settling time: last time pressure leaves ±max(6 mmHg, 4% target) band
    const band=Math.max(6,0.04*targetMmHg);
    let settleTimeS=null;
    if(Math.abs(valid[valid.length-1].p-targetMmHg)<=band){
      let lastOut=-1;
      for(let i=0;i<valid.length;i++){
        if(Math.abs(valid[i].p-targetMmHg)>band)lastOut=i;
      }
      const idx=Math.min(valid.length-1,lastOut+1);
      settleTimeS=round2(Math.max(0,valid[idx].t-t0));
    }

    const passOvershoot=overshootPct<=8.0;
    const passError=Math.abs(steadyErrorMmHg)<=Math.max(8,0.04*targetMmHg);
    const passRipple=ripplePpMmHg<=Math.max(12,0.06*targetMmHg);
    const pass=passOvershoot&&passError&&passRipple;

    // Never classify a still-rising/undershooting weak motor as "damp"!
    const reachedTarget=peakP>=targetMmHg*0.96;
    let action='none';
    if(overshootPct>6.5||(reachedTarget&&ripplePpMmHg>Math.max(10,0.05*targetMmHg)))action='damp';
    else if(ssMean<targetMmHg*0.94&&avgPwm<PUMP_MAX_PWM-2)action='boost';

    return {
      ok:true,
      pass,
      action,
      targetMmHg,
      peakPressureMmHg:round2(peakP),
      riseTimeS,
      settleTimeS,
      overshootMmHg:round2(overshootMmHg),
      overshootPct,
      steadyMeanMmHg:round2(ssMean),
      steadyErrorMmHg,
      ripplePpMmHg,
      rmseMmHg,
      avgPwm,
      onDutyPct,
      sampleCount:valid.length
    };
  }

  /**
   * Compute 1-pass closed-loop trim gains when verification detects overshoot/ripple or sluggish rise.
   */
  function computeTrimmedGains(synthesis,verify){
    const factorKp=verify.action==='damp'
      ?clamp(1-Math.min(0.32,(verify.overshootPct-4)*0.025+Math.max(0,verify.ripplePpMmHg-8)*0.015),0.62,0.85)
      :verify.action==='boost'?1.28:1.0;
    const factorKi=verify.action==='damp'?clamp(factorKp*0.92,0.55,0.80):verify.action==='boost'?1.35:1.0;
    const scaleStage=stage=>({
      kp:round4(clamp(stage.kp*factorKp,0.01,50)),
      ki:round4(clamp(stage.ki*factorKi,0,50)),
      kd:round4(clamp(stage.kd,0,10))
    });
    const profiles={};
    for(const [k,p] of Object.entries(synthesis.profiles)){
      profiles[k]={
        ...p,
        rise:scaleStage(p.rise),
        hold:scaleStage(p.hold),
        pulse:scaleStage(p.pulse)
      };
    }
    return {...synthesis,profiles,trimmed:verify.action,trimFactors:{kp:round2(factorKp),ki:round2(factorKi)}};
  }

  /**
   * Generate ready-to-paste C struct defaults for Modules/Pressure/treatment_pressure_control.c
   */
  function formatFirmwareSnippet(result){
    const fmt=g=>`{${g.kp.toFixed(4)}f, ${g.ki.toFixed(4)}f, ${g.kd.toFixed(4)}f}`;
    const p0=result.profiles[0],p1=result.profiles[1];
    const lines=['/* Auto-tuned by TPS130 Studio Motor AutoTune */'];
    if(result.plant){
      lines.push(`/* Motor: Km=${result.plant.km} mmHg/s/permille, PWM0=${result.plant.pwm0}‰, L=${(result.plant.deadTimeS*1000).toFixed(0)}ms, tau_leak=${result.plant.tauLeakS}s */`);
    }
    if(p0){
      lines.push('static TreatmentPressurePidProfile s_press_pid_single_eye = {');
      lines.push(`    ${fmt(p0.rise)}, /* 升压${p0.measured?' (实测整定)':' (推导)'} */`);
      lines.push(`    ${fmt(p0.hold)}, /* 保压${p0.measured?' (实测整定)':' (推导)'} */`);
      lines.push(`    ${fmt(p0.pulse)}, /* 脉冲${p0.measured?' (实测整定)':' (推导)'} */`);
      lines.push('};');
    }
    if(p1){
      lines.push('static TreatmentPressurePidProfile s_press_pid_dual_eye = {');
      lines.push(`    ${fmt(p1.rise)}, /* 升压${p1.measured?' (实测整定)':' (推导)'} */`);
      lines.push(`    ${fmt(p1.hold)}, /* 保压${p1.measured?' (实测整定)':' (推导)'} */`);
      lines.push(`    ${fmt(p1.pulse)}, /* 脉冲${p1.measured?' (实测整定)':' (推导)'} */`);
      lines.push('};');
    }
    return lines.join('\n');
  }

  /**
   * End-to-end automated motor identification & PID auto-tune state machine.
   * Uses ONLY existing firmware RTT commands: pid get / set / stream / hold + status.
   */
  class MotorAutoTuneRunner {
    constructor(api){
      this.api=api; // {pidCall, queryStatus, getLatestStatus, getIdentity, onProgress, sleep}
      this.running=false;
      this.aborted=false;
      this.abortReason='';
      this.holdSession=0;
      this.holdTimer=null;
      this.holdGeneration=0;
      this.backup=null;
      this.config=null;
      this.activePhase='idle';
      this.samples=[];
      this.verifySamples=[];
      this.startHostMs=0;
      this.lastPidSampleTime=0;
      this.stepSamples=[];
    }

    onPidSample(sample){
      if(!this.running||!this.config)return;
      if(sample.values.target!==1||sample.values.profile!==this.config.profile)return;
      const t=(sample.time-this.startHostMs)/1000;
      const rec={
        t,
        tick:sample.deviceTick,
        p:sample.values.measurement,
        setpoint:sample.values.setpoint,
        pwm:sample.values.mapped,
        output:sample.values.output,
        phase:this.activePhase
      };
      this.lastPidSampleTime=sample.time;
      if(this.activePhase==='verify'||this.activePhase==='verify_trim')this.verifySamples.push(rec);
      else this.samples.push(rec);
      if(rec.p>=this.config.safetyCeilingMmHg){
        this.abort(`软件安全上限保护触发：实测压力 ${rec.p.toFixed(1)} mmHg 超过 ${this.config.safetyCeilingMmHg} mmHg`);
      }
    }

    onStatusSample(sample){
      if(!this.running||!this.config)return;
      const p=routePressure(sample,this.config.route);
      if(!Number.isFinite(p))return;
      if(p>=this.config.safetyCeilingMmHg){
        this.abort(`软件安全上限保护触发：实测压力 ${p.toFixed(1)} mmHg 超过 ${this.config.safetyCeilingMmHg} mmHg`);
        return;
      }
      if(this.activePhase==='vent_check'||this.activePhase==='vent_before_trim'){
        const t=(sample.time-this.startHostMs)/1000;
        if(this.activePhase==='vent_check'){
          this.samples.push({t,tick:sample.deviceTick,p,setpoint:0,pwm:0,output:0,phase:'vent_check'});
        }
      }
    }

    abort(reason='用户手动中止自整定'){
      if(!this.running)return;
      this.aborted=true;
      this.abortReason=reason;
      this._clearHoldTimer();
      // Best-effort immediate stop command without waiting
      this.api.pidCall('hold',[0,0]).catch(()=>{});
    }

    _clearHoldTimer(){
      ++this.holdGeneration;
      const clr=this.api.clearTimer||clearTimeout;
      if(this.holdTimer){clr(this.holdTimer);this.holdTimer=null;}
      this.holdSession=0;
    }

    _scheduleRenew(gen){
      const setT=this.api.setTimer||setTimeout;
      this.holdTimer=setT(async()=>{
        if(gen!==this.holdGeneration||!this.holdSession||this.aborted)return;
        try{
          await this.api.pidCall('hold',[4,this.holdSession]);
          if(gen===this.holdGeneration&&this.holdSession&&!this.aborted)this._scheduleRenew(gen);
        }catch(err){
          if(gen===this.holdGeneration&&!this.aborted)this.abort('保压续期失败：'+err.message);
        }
      },400);
    }

    async _startHold(route,targetMmHg){
      this._clearHoldTimer();
      const gen=++this.holdGeneration;
      const res=await this.api.pidCall('hold',[route,targetMmHg]);
      if(this.aborted||gen!==this.holdGeneration){
        await this.api.pidCall('hold',[0,0]).catch(()=>{});
        throw Error(this.abortReason||'已中止');
      }
      this.holdSession=res.ack;
      this._scheduleRenew(gen);
      return res;
    }

    async _stopHold(){
      this._clearHoldTimer();
      await this.api.pidCall('hold',[0,0]).catch(()=>{});
    }

    _progress(phase,pct,message){
      this.activePhase=phase;
      this.api.onProgress?.({phase,pct,message});
    }

    _checkAbort(){
      if(this.aborted)throw Error(this.abortReason||'自整定已中止');
    }

    async _waitCondition(maxMs,predicate,pollStatus=false){
      const t0=this.api.now();
      while(this.api.now()-t0<maxMs){
        this._checkAbort();
        if(pollStatus)await this.api.queryStatus().catch(()=>{});
        if(predicate(this.api.now()-t0))return true;
        await this.api.sleep(100);
      }
      this._checkAbort();
      return false;
    }

    async _waitVent(baseP,maxMs,phaseName){
      this._progress(phaseName,phaseName==='vent_check'?58:84,'正在放气归零并检测放气阀响应…');
      await this._stopHold();
      const threshold=Math.max(baseP+12,18);
      await this._waitCondition(maxMs,elapsed=>{
        if(elapsed<300)return false;
        const st=this.api.getLatestStatus();
        const p=routePressure(st,this.config.route);
        return Number.isFinite(p)&&p<=threshold;
      },true);
    }

    async _writeProfileStages(profileObj){
      const confirmed={};
      for(const [target,name] of [[0,'rise'],[1,'hold'],[2,'pulse']]){
        const g=profileObj[name];
        const res=await this.api.pidCall('set',[target,profileObj.profile,g.kp,g.ki,g.kd]);
        confirmed[name]={kp:res.kp,ki:res.ki,kd:res.kd};
      }
      return confirmed;
    }

    async _restoreBackup(){
      if(!this.backup)return;
      for(const item of this.backup){
        await this.api.pidCall('set',[item.target,item.profile,item.kp,item.ki,item.kd]).catch(()=>{});
      }
    }

    async run(rawConfig){
      if(this.running)throw Error('电机自整定正在进行中');
      const cfg=validateConfig(rawConfig);
      this.config=cfg;
      this.running=true;
      this.aborted=false;
      this.abortReason='';
      this.samples=[];
      this.verifySamples=[];
      this.backup=[];
      this.startHostMs=this.api.now();
      this.lastPidSampleTime=0;
      let appliedFinal=false;
      let actuatorStarted=false;

      try{
        // Phase 0: Pre-check & backup
        this._progress('backup',4,'核对设备空闲状态与初始压力，并备份当前 PID…');
        await this.api.queryStatus().catch(()=>{});
        await this.api.sleep(120);
        const initialStatus=this.api.getLatestStatus();
        if(!initialStatus||this.api.now()-initialStatus.time>2000)
          throw Error('未获取到新鲜设备状态快照，请确认 RTT 通信正常');
        if(initialStatus.running!==0)
          throw Error('设备正在治疗运行中，请先停止治疗再执行电机自整定');
        const baseP=routePressure(initialStatus,cfg.route);
        if(!Number.isFinite(baseP))throw Error('压力传感器读数无效');
        if(baseP>35)throw Error(`当前余压过高（${baseP.toFixed(1)} mmHg），请先等待气路完全放气后再启动`);

        // Backup existing gains for target profile (and other profile if syncing)
        const profilesToBackup=cfg.syncOtherProfile?[cfg.profile,cfg.profile===1?0:1]:[cfg.profile];
        for(const prof of profilesToBackup){
          for(const target of [0,1,2]){
            const r=await this.api.pidCall('get',[target,prof]);
            this.backup.push({target,profile:prof,kp:r.kp,ki:r.ki,kd:r.kd});
          }
        }
        this._checkAbort();

        // Enable 10 Hz PID stream
        await this.api.pidCall('stream',[1]);
        this._checkAbort();

        // Phase 1: Low-drive (~30‰ minimum PWM) step
        this._progress('step_low',14,`阶段 1/5：低速起动与死区辨识（~30‰ 最低 PWM，目标 ${cfg.targetMmHg} mmHg）…`);
        await this.api.pidCall('set',[1,cfg.profile,0.001,0,0]);
        actuatorStarted=true;
        await this._startHold(cfg.route,cfg.targetMmHg);
        const pLowStop=baseP+0.35*(cfg.targetMmHg-baseP);
        await this._waitCondition(2600,elapsed=>{
          const last=this.samples[this.samples.length-1];
          return elapsed>=700&&last&&last.p>=pLowStop;
        });
        if(!this.samples.length)throw Error('未收到 10 Hz PID 遥测流，请确认下位机固件为 App 0.1.5 或更新版本');

        // Phase 2: Mid-drive (~40‰ PWM) step
        const pAfterLow=this.samples[this.samples.length-1].p;
        if(pAfterLow<cfg.targetMmHg*0.80){
          this._progress('step_mid',28,'阶段 2/5：中速建压辨识（~40‰ PWM）…');
          const errMid=Math.max(cfg.targetMmHg-pAfterLow,15);
          const kpMid=round4(clamp(12.5/errMid,0.02,2.5));
          await this.api.pidCall('set',[1,cfg.profile,kpMid,0,0]);
          const pMidStop=baseP+0.68*(cfg.targetMmHg-baseP);
          await this._waitCondition(2400,elapsed=>{
            const last=this.samples[this.samples.length-1];
            return elapsed>=600&&last&&last.p>=pMidStop;
          });
        }

        // Phase 3: High-drive (~50‰ max PWM) step
        const pAfterMid=this.samples[this.samples.length-1].p;
        if(pAfterMid<cfg.targetMmHg*0.88){
          this._progress('step_high',40,'阶段 3/5：满驱建压辨识（~50‰ 最大 PWM）…');
          const errHigh=Math.max(cfg.targetMmHg*0.12,12);
          const kpHigh=round4(clamp(25.0/errHigh,0.25,10.0));
          await this.api.pidCall('set',[1,cfg.profile,kpHigh,0,0]);
          const pHighStop=cfg.targetMmHg*0.88;
          await this._waitCondition(3000,elapsed=>{
            const last=this.samples[this.samples.length-1];
            return elapsed>=500&&last&&last.p>=pHighStop;
          });
        }

        // Phase 4: Sealed leakage coast-down (VALVE=1, PWM=0 via Kp=Ki=Kd=0)
        this._progress('leak_coast',52,'阶段 4/5：闭阀保压漏气特性辨识（PWM=0‰，阀保持密封）…');
        await this.api.pidCall('set',[1,cfg.profile,0,0,0]);
        await this._waitCondition(1900,()=>false);

        // Phase 5: Vent valve check & return to baseline
        await this._waitVent(baseP,3000,'vent_check');

        // Phase 6: Mathematical identification & PID synthesis
        this._progress('identify',66,'阶段 5/5：正在拟合电机/气路动力学模型并计算三阶段 PID…');
        const plant=identifyMotorPlant(this.samples,{route:cfg.route,targetMmHg:cfg.targetMmHg,basePressureMmHg:baseP});
        let synthesis=synthesizeStagePids(plant,{style:cfg.style});

        // Apply synthesized gains to primary (and optionally complementary) profile
        this._progress('apply',72,'正在向设备写入整定后的升压 / 保压 / 脉冲 PID…');
        const appliedProfiles={};
        const toWrite=cfg.syncOtherProfile?[cfg.profile,cfg.profile===1?0:1]:[cfg.profile];
        for(const prof of toWrite){
          appliedProfiles[prof]={...synthesis.profiles[prof],...(await this._writeProfileStages(synthesis.profiles[prof]))};
        }
        appliedFinal=true;

        // Phase 7: Optional closed-loop verification (+ 1 automatic fine-trim pass if needed)
        let verification=null;
        let trimApplied=false;
        if(cfg.verifyClosedLoop){
          const netMaxRate=Math.max(plant.rate50-plant.leakRatePerS*cfg.targetMmHg*0.5,12);
          const estRiseMs=(cfg.targetMmHg/netMaxRate)*1000;
          const verifyMaxMs=Math.round(clamp(estRiseMs*1.8+3200,5000,12000));
          const runVerifyWindow=async(phaseName,pct,label)=>{
            this._progress(phaseName,pct,label);
            this.verifySamples=[];
            await this._startHold(cfg.route,cfg.targetMmHg);
            let reachedAt=null;
            await this._waitCondition(verifyMaxMs,elapsed=>{
              const last=this.verifySamples[this.verifySamples.length-1];
              if(last&&last.p>=cfg.targetMmHg*0.94&&reachedAt===null)reachedAt=elapsed;
              return reachedAt!==null&&(elapsed-reachedAt)>=2600&&elapsed>=4500;
            });
            await this._stopHold();
            return evaluateStepResponse(this.verifySamples,cfg.targetMmHg);
          };

          verification=await runVerifyWindow('verify',78,`闭环实测验证：以新参数保压 ${cfg.targetMmHg} mmHg…`);

          if(verification.ok&&!verification.pass&&(verification.action==='damp'||verification.action==='boost')){
            this._progress('trim',86,verification.action==='damp'
              ?`检测到超调/波动（${verification.overshootPct}% / ${verification.ripplePpMmHg} mmHg），自动降增益微调并复测…`
              :'检测到上升偏慢，自动适度增强增益并复测…');
            synthesis=computeTrimmedGains(synthesis,verification);
            for(const prof of toWrite){
              appliedProfiles[prof]={...synthesis.profiles[prof],...(await this._writeProfileStages(synthesis.profiles[prof]))};
            }
            trimApplied=true;
            await this._waitVent(baseP,3000,'vent_before_trim');
            verification=await runVerifyWindow('verify_trim',92,`复测验证中：保压 ${cfg.targetMmHg} mmHg…`);
          }
          // Return cuff safely to atmospheric pressure
          await this._waitVent(baseP,2000,'vent_final');
        }

        const result={
          schema:1,
          createdAt:new Date().toISOString(),
          motorLabel:cfg.motorLabel||`TPS130-${routeLabel(cfg.route)}-${new Date().toISOString().slice(0,10)}`,
          identity:{...(this.api.getIdentity?.()||{})},
          config:cfg,
          plant,
          synthesis,
          profiles:appliedProfiles,
          trimApplied,
          verification,
          appliedTargets:toWrite,
          firmwareSnippet:'',
          note:'参数已通过 RTT 写入下位机 RAM 并回读确认（重启后恢复编译默认）；可保存为电机档案一键复发或复制 C 代码固化至固件。本自整定仅优化台架压力响应，不替代医疗安全与整机认证。'
        };
        result.firmwareSnippet=formatFirmwareSnippet(result);
        this._progress('done',100,'电机特性辨识与 PID 自整定完成');
        return result;
      }catch(err){
        if(actuatorStarted||this.holdSession)await this._stopHold();
        if(!appliedFinal&&this.backup&&this.backup.length){
          await this._restoreBackup();
        }
        throw err;
      }finally{
        this._clearHoldTimer();
        this.running=false;
        this.activePhase='idle';
      }
    }
  }

  /**
   * Firmware-faithful closed-loop pneumatic motor plant simulator for automated unit tests ONLY.
   * Mirrors PidController (pid_controller.c) + SetHoldPwm (treatment_pressure_control.c).
   */
  function createSimulatedPlant(params={}){
    const km=params.km??4.0;
    const pwm0=params.pwm0??25.0;
    const leakRate=params.leakRate??0.05;
    const ventRate=params.ventRate??2.2;
    const deadTimeS=params.deadTimeS??0.10;
    const noiseAmp=params.noiseAmp??0.25;
    const dt=0.002; // 2ms ControlTask period
    const delaySteps=Math.max(1,Math.round(deadTimeS/dt));
    const pwmQueue=new Array(delaySteps).fill(0);
    let p=0,pulseTicks=0,slewAcc=0,integral=0,prevMeas=0,hasPrev=false,dFilt=0;
    let gains={0:{kp:0.5,ki:0,kd:0},1:{kp:0.6,ki:0.5,kd:0},2:{kp:0.3,ki:0,kd:0}};
    let holdActive=false,holdTarget=0,simMs=0;
    let seed=1234567;
    const rand=()=>{seed=(seed*1664525+1013904223)>>>0;return (seed/0x100000000)-0.5;};

    function resetPid(){integral=0;prevMeas=p;hasPrev=false;dFilt=0;pulseTicks=0;slewAcc=0;}

    function stepMs(ms){
      const steps=Math.max(1,Math.round(ms/2));
      let mapped=0,pidOut=0;
      for(let s=0;s<steps;s++){
        simMs+=2;
        if(holdActive){
          const g=gains[1];
          const err=holdTarget-p;
          integral=clamp(integral+err*dt,-200,INTEGRAL_MAX);
          const dRaw=hasPrev?-(p-prevMeas)/dt:0;
          dFilt=0.80*dFilt+0.20*dRaw;
          prevMeas=p;hasPrev=true;
          pidOut=clamp(g.kp*err+g.ki*integral+g.kd*dFilt,0,PUMP_RAW_MAX);
          if(pidOut<=0){
            pulseTicks=0;slewAcc=0;mapped=0;
          }else{
            const minT=Math.floor(3200*PUMP_MIN_PWM/1000);
            const maxT=Math.floor(3200*PUMP_MAX_PWM/1000);
            const targetT=minT+Math.floor(Math.min(pidOut/PUMP_RAW_MAX,1)*(maxT-minT));
            if(pulseTicks<minT){pulseTicks=minT;slewAcc=0;}
            else if(pulseTicks>=targetT){pulseTicks=targetT;slewAcc=0;}
            else{slewAcc+=dt;if(slewAcc>=0.0025){pulseTicks++;slewAcc-=0.0025;}}
            mapped=(1000*pulseTicks)/3200;
          }
        }else{
          pulseTicks=0;slewAcc=0;mapped=0;pidOut=0;
        }
        pwmQueue.push(mapped);
        const laggedPwm=pwmQueue.shift();
        const flow=laggedPwm>=PUMP_MIN_PWM-0.5?km*Math.max(laggedPwm-pwm0,0):0;
        const decay=(holdActive?leakRate:ventRate)*p;
        p=Math.max(0,p+(flow-decay)*dt);
      }
      const meas=Math.max(0,p+rand()*2*noiseAmp);
      return {simMs,p:meas,trueP:p,mapped,pidOut,holdTarget,holdActive};
    }

    return {
      get pressure(){return p;},
      get timeMs(){return simMs;},
      getGains(stage){return {...gains[stage]};},
      setGains(stage,kp,ki,kd){gains[stage]={kp,ki,kd};if(stage===1)resetPid();},
      startHold(target){holdActive=true;holdTarget=target;resetPid();},
      stopHold(){holdActive=false;holdTarget=0;resetPid();},
      stepMs
    };
  }

  return {
    STYLES,
    PUMP_MIN_PWM,
    PUMP_MAX_PWM,
    PUMP_RAW_MAX,
    validateConfig,
    routeProfile,
    routeLabel,
    routePressure,
    estimateLeakRate,
    estimateVentTau,
    identifyMotorPlant,
    synthesizeStagePids,
    evaluateStepResponse,
    computeTrimmedGains,
    formatFirmwareSnippet,
    MotorAutoTuneRunner,
    createSimulatedPlant
  };
});
