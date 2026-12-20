// Isolate the real pilot event handlers. No browser, timers, radio or network.
const fs=require('node:fs'),vm=require('node:vm'),path=require('node:path')
const {execFileSync}=require('node:child_process')
const assert=require('node:assert/strict')
const root=path.resolve(__dirname,'../..'), file='firmware/r7i_flight_cam/r7i_flight_cam.ino'
const prior=execFileSync('git',['show','62cc7e0:'+file],{cwd:root,encoding:'utf8'})
const next=fs.readFileSync(path.join(root,file),'utf8')
function harness(s){
  const first=s.includes('function releaseConsole(')?'function releaseConsole(':'function stop(reason'
  function part(a,b){
    const i=s.indexOf(a),j=s.indexOf(b,i)
    assert(i>=0&&j>i,a)
    return s.slice(i,j)
  }
  const events={},sent=[],requests=[]
  const ctx={events,sent,requests,ms:1584,AbortController,local:false,
    document:{hidden:false,addEventListener(){}},addEventListener:(k,f)=>events[k]=f,
    performance:{now:()=>ctx.ms},requestAnimationFrame(){},setInterval(){},
    fetch:async url=>{sent.push(url)},api:async (route,data)=>{
      if(route==='stick')requests.push(data)
      return route==='state'?null:ctx.reply
    },reply:{ok:1,arm:1,seq:228,tick:218631,altEst:323,tof:492},
    $:()=>({addEventListener(){}}),buttons:[],directions:[],keys:new Set(),fingers:new Map(),
    message(){},render(){},cancelHold(){},has:()=>false,
    state:{arm:1,altEst:323,tof:492,tick:217046},owner:1,seq:227,airborne:true,landing:false,
    throttle:533,arming:false,practice:false,gen:0,good:5,at:0,ackAt:0,holding:null,
    confirmStop:false,stopBusy:false,busy:false,lastFrame:0,zeroAt:-1,
    enabled:()=>!!ctx.owner&&ctx.ms-ctx.at<1500,clear(){ctx.throttle=0;ctx.airborne=ctx.landing=false}}
  const js=part(first,'async function arm()')+part('let pumpCtl=',"$('arm').addEventListener")+
    part('function inAirNow()', "$('stop').textContent")+part('function doTakeoff()', '// ===== v12.6 控制台本地存档')
  vm.createContext(ctx)
  vm.runInContext(js+';stkY=1;stkP=-.36;',ctx)
  return ctx
}
async function run(s,scenario){
  let c=harness(s)
  if(scenario==='blur')c.events.blur()
  if(scenario==='hidden'){c.document.hidden=true;c.events.blur();await c.pump();await c.pump()}
  if(scenario==='landButton')c.softStopOrLand('L')
  if(scenario==='reject'){c.ms=100;c.reply={ok:0};await c.pump()}
  if(scenario==='timeout'){c.ms=3000;c.landing=true;await c.pump()}
  if(scenario==='8s'){c.ms=c.at=8100;c.landing=true;c.frame(c.ms)}
  if(scenario==='gap')await c.pump()
  if(['Escape','Space'].includes(scenario))c.events.keydown({code:scenario,preventDefault(){},stopImmediatePropagation(){}})
  return c
}
;(async()=>{
  for(const scenario of ['blur','hidden','landButton','reject','timeout','8s']){
    const a=await run(prior,scenario),b=await run(next,scenario)
    assert.equal(a.sent[0],'/api/stop',scenario)
    assert.equal(b.sent.length,0,scenario)
    console.log(scenario,'old stop request -> no stop request')
  }
  const gap=await run(next,'gap')
  const cmd=gap.requests[0]
  assert.equal(cmd.thr,380)
  assert.deepEqual([cmd.r,cmd.p,cmd.y],[0,0,0])
  for(const k of ['Escape','Space']){
    const c=await run(next,k)
    assert.deepEqual(c.sent,['/api/stop?src='+(k==='Escape'?'esc':'space')])
  }
  console.log('PASS 1584 ms stale ACK, zero direction on descent and both explicit emergency keys')
})().catch(e=>{console.error(e);process.exitCode=1})
