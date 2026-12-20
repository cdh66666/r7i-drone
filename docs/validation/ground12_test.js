// Run only the display formatter and parse the pilot script without a network.
const fs = require('node:fs')
const vm = require('node:vm')
const path = require('node:path')
const assert = require('node:assert/strict')
const s = fs.readFileSync(path.join(__dirname, '../../firmware/r7i_flight_cam/r7i_flight_cam.ino'), 'utf8')
const page = s.split('static const char PAGE_HTML[] PROGMEM = R"HTML(')[1].split(')HTML"')[0]
const scripts = [...page.matchAll(/<script>([\s\S]*?)<\/script>/g)]
assert.ok(scripts.length)
for(const [,js] of scripts)new vm.Script(js)
const a = page.indexOf('function groundChecks(')
const b = page.indexOf('function render()',a)
assert.ok(a>0 && b>a)
const format = vm.runInNewContext(`(${page.slice(a,b)})`)
const ok = {rn:3,rs:0,tofRaw:27,tofAge:10,flowAge:7,fn:20,fq:34,flowOk:1}
assert.equal(format({}), '')
for(const [edits,pattern] of [
  [{},/测距 27 mm.*光流 Q 34/],
  [{tofRaw:0,fq:20,flowOk:0},/测距无效 0 mm.*光流偏低 Q 20/],
  [{tofRaw:14,flowAge:41},/等待近地稳定.*14 mm.*光流过期 41 ms/],
  [{tofRaw:9,nearStable:1},/已确认近地.*9 mm.*光流 Q 34/],
  [{tofRaw:90,flowOk:0},/超出起飞范围 90 mm.*未连续/],
  [{tofAge:101},/测距过期/],
  [{rs:4},/测距状态 4/],
  [{rn:0,fn:0},/测距未采样.*光流未采样/]
])assert.match(format({...ok,...edits}),pattern)
console.log('PASS pilot JS syntax and 9 diagnostic display cases')
if(process.argv.includes('--packets')){
  const unpack=vm.runInNewContext(`(${page.slice(page.indexOf('function unpackPilot('),page.indexOf('async function api('))})`)
  const [a,b]=JSON.parse(fs.readFileSync(0,'utf8'))
  const x=unpack(a),y=unpack(b)
  assert.equal(x.block,'光流未就绪')
  assert.equal(y.block,'')
  assert.deepEqual([x.guard,x.boot,x.tick,x.challenge,x.ack,x.vb,x.still,x.yp],[6,12,1000,31,654,3860,1,1.05])
  assert.deepEqual([x.tofRaw,x.tofAge,x.fq,x.fn,x.flowAge,x.flowOk,x.frames],[21,20,21,300,19,0,9550])
  assert.deepEqual([y.arm,y.thr,y.escAgeMs[3],y.rpm[1],y.d[3],y.linkStage,y.stickMs,y.px],[1,533,4,14970,650,1,500,.246])
  assert.throws(()=>unpack({...a,t6:a.t6.slice(1)}))
  assert.throws(()=>unpack({...b,t6:b.t6.map((n,i)=>i===4?null:n)}))
  console.log('PASS compact state round trip',Buffer.byteLength(JSON.stringify(a)),Buffer.byteLength(JSON.stringify(b)))
}
