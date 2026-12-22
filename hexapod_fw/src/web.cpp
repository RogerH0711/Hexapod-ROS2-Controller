#include "web.h"
#include <WebServer.h>
#include <WiFi.h>
#include "config.h"
#include "motion.h"
#include "pose.h"
#include "safety.h"
#include "gait.h"
#include "show.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "缺 src/secrets.h：複製 secrets.example.h 成 secrets.h，再改 WIFI_PASS"
#endif

namespace web {
namespace {

WebServer server(80);
ActionFn g_action = nullptr;
WalkFn g_walk = nullptr;
JointFn g_joint = nullptr;
bool g_up = false;

const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="zh-Hant"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Hexapod</title>
<style>
:root{--bg:#f4f4f2;--card:#fff;--fg:#1d1d1b;--mute:#6b6b66;--line:#e2e2dd;--acc:#2f6fdb;--warn:#c77700;--bad:#c62f2f;--ok:#2e8b57}
@media (prefers-color-scheme:dark){:root{--bg:#141413;--card:#1f1f1d;--fg:#eceae4;--mute:#9a988f;--line:#33322f;--acc:#6e9cf0;--warn:#e8a33d;--bad:#ef6b6b;--ok:#5fbf8a}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:16px/1.4 system-ui,-apple-system,"Noto Sans TC",sans-serif}
main{max-width:520px;margin:0 auto;padding:16px}
h1{font-size:20px;margin:4px 0 12px}
.chips{display:flex;gap:6px;flex-wrap:wrap;margin-bottom:12px}
.chip{padding:3px 10px;border-radius:999px;border:1px solid var(--line);background:var(--card);font-size:14px;color:var(--mute)}
.chip.on{color:var(--fg)}.chip.warn{color:var(--warn);border-color:var(--warn)}.chip.bad{color:var(--bad);border-color:var(--bad)}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:10px;margin-bottom:12px}
button{font:inherit;font-size:18px;padding:18px 8px;border-radius:12px;border:1px solid var(--line);background:var(--card);color:var(--fg)}
button:active{transform:scale(.98)}button.pri{background:var(--acc);border-color:var(--acc);color:#fff}
button.danger{color:var(--bad);border-color:var(--bad)}
button:disabled{opacity:.45}
/* 頂端固定列：狀態和訊息不會被操作搖桿、按鈕的手指擋住 */
.top{position:sticky;top:0;z-index:5;background:var(--bg);margin:0 -16px 12px;padding:10px 16px 8px;border-bottom:1px solid var(--line)}
.top h1{margin:0 0 6px}.top .chips{margin-bottom:6px}
#msg{min-height:1.4em;margin:0;padding:4px 8px;border-radius:8px;font-size:15px;color:var(--fg)}
#msg:empty::before{content:"訊息會顯示在這裡";color:var(--mute)}
@keyframes fl{from{background:var(--acc);color:#fff}to{background:transparent}}#msg.flash{animation:fl 1.2s}
button{touch-action:manipulation;-webkit-user-select:none;user-select:none;-webkit-touch-callout:none}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}
th,td{text-align:right;padding:4px 6px;font-size:14px}th:first-child,td:first-child{text-align:left}
th{color:var(--mute);font-weight:500}.warn{color:var(--warn)}.bad{color:var(--bad)}
.foot{margin-top:8px;color:var(--mute);font-size:13px}
.joywrap{display:flex;flex-direction:column;align-items:center;margin-bottom:12px}
.joy{position:relative;width:min(240px,70vw);aspect-ratio:1;border-radius:50%;background:var(--card);border:1px solid var(--line);
  touch-action:none;user-select:none;-webkit-user-select:none}
.joy::before,.joy::after{content:"";position:absolute;background:var(--line)}
.joy::before{left:50%;top:10%;bottom:10%;width:1px}.joy::after{top:50%;left:10%;right:10%;height:1px}
.knob{position:absolute;left:50%;top:50%;width:34%;aspect-ratio:1;margin:-17% 0 0 -17%;border-radius:50%;
  background:var(--acc);opacity:.85;z-index:1}
.joy .lab{position:absolute;font-size:12px;color:var(--mute)}
.hint{color:var(--mute);font-size:13px;margin-top:6px}
.seg{display:flex;gap:8px;align-items:center;margin-bottom:12px}.seg span{color:var(--mute);font-size:14px;margin-right:4px}
.seg button{flex:1;font-size:16px;padding:10px}.seg.show button{font-size:14px;padding:10px 2px}.seg button.on{background:var(--acc);border-color:var(--acc);color:#fff}
h2{font-size:16px;margin:0 0 10px}
td b{font-weight:600}td small{display:block;color:var(--mute);font-size:12px}td small.warn{color:var(--warn)}td small.bad{color:var(--bad)}
td.bad b,td.bad small{color:var(--bad)}tbody tr{cursor:pointer}tbody tr.sel td{background:var(--bg)}
.legend{margin-top:8px;color:var(--mute);font-size:13px;line-height:1.5}
.jname{font-size:17px;font-weight:600;margin:2px 0}.jnow{color:var(--mute);font-size:14px;margin-bottom:8px}.jnow b{color:var(--fg)}
.sl{display:flex;gap:8px;align-items:center}.sl button{font-size:16px;padding:10px 12px}.sl input{flex:1;accent-color:var(--acc)}
.ends{display:flex;justify-content:space-between;color:var(--mute);font-size:12px;margin:2px 52px 0}
</style></head><body><main>
<div class="top"><h1>Hexapod</h1>
<div class="chips"><span class="chip" id="cLoad">—</span><span class="chip" id="cBusy">—</span><span class="chip" id="cLock">—</span></div>
<p id="msg"></p></div>
<div class="grid">
<button class="pri" data-c="stand">站立</button><button data-c="sit">趴下</button>
<button data-c="stow">收納</button><button data-c="unfold">展開</button>
<button data-c="stop">停止</button><button class="danger" data-c="relax">卸力</button>
</div>
<div class="seg show"><span>表演</span><button data-c="wave">打招呼</button><button data-c="pushup">伏地挺身</button>
<button data-c="dance">跳舞</button><button data-c="stretch">伸懶腰</button><button data-c="circle">畫圓</button></div>
<div class="joywrap"><div class="joy" id="joy"><div class="knob" id="knob"></div>
<span class="lab" style="top:3%;left:50%;transform:translateX(-50%)">前進</span>
<span class="lab" style="bottom:3%;left:50%;transform:translateX(-50%)">後退</span>
<span class="lab" style="left:4%;top:50%;transform:translateY(-50%)">左轉</span>
<span class="lab" style="right:4%;top:50%;transform:translateY(-50%)">右轉</span></div>
<div class="hint">拖曳搖桿走路，推越多越快；放開就停</div></div>
<div class="seg"><span>速度</span><button data-p="normal">一般</button><button data-p="fast">快</button></div>
<div class="card" style="margin-bottom:12px"><table><thead><tr><th>腳</th><th>抬腿馬達</th><th>髖馬達</th></tr></thead><tbody id="tb"></tbody></table>
<div class="legend">每格：目前角度／馬達 ID・溫度。點一列可以在下面單獨控制那隻腳。<br>
抬腿：0° = 水平，<b>+ 往上</b>、− 往下（站立約 −85°）<br>
髖：0° = 朝外伸直，<b>+ = 從上往下看順時針</b>（往下一號腳那側）</div>
<div class="foot" id="foot">連線中…</div></div>
<div class="card"><h2>單顆馬達</h2>
<div class="seg" id="jLeg"><span>腳</span><button data-l="1">1</button><button data-l="2">2</button><button data-l="3">3</button>
<button data-l="4">4</button><button data-l="5">5</button><button data-l="6">6</button></div>
<div class="seg" id="jKind"><span>關節</span><button data-k="0">抬腿（上下）</button><button data-k="1">髖（左右）</button></div>
<div class="jname" id="jName">—</div>
<div class="jnow">目前 <b id="jNow">—</b>　→　目標 <b id="jVal">—</b></div>
<div class="sl"><button id="jm">−5°</button><input type="range" id="jR" step="1"><button id="jp">+5°</button></div>
<div class="ends"><span id="jLo"></span><span id="jHi"></span></div>
<div class="hint">以機器人現在的角度為準。拖到想要的角度，放開才送出；±5° 點一下轉 5°，按住會連續轉。走路、表演、姿勢動作中不能調。</div></div>
</main><script>
const $=id=>document.getElementById(id);
const W=60,S=65;
function tcls(t){return t>=S?'bad':t>=W?'warn':''}
// 訊息有變化就閃一下，提醒使用者看頂端（例如「要先站好」）
let lastMsg='';new MutationObserver(()=>{const m=$('msg');if(m.textContent===lastMsg)return;lastMsg=m.textContent;
  m.classList.remove('flash');void m.offsetWidth;m.classList.add('flash')}).observe($('msg'),{childList:true,characterData:true,subtree:true});
async function cmd(c){
  if(c==='relax'&&!confirm('全部卸力：站著時機身會掉下來。確定？'))return;
  $('msg').textContent='送出 '+c+'…';
  try{const r=await fetch('/cmd?c='+c,{method:'POST'});$('msg').textContent=await r.text()}
  catch(e){$('msg').textContent='送不出去：'+e}
}
document.querySelectorAll('button[data-c]').forEach(b=>b.onclick=()=>cmd(b.dataset.c));
// 搖桿：上下 = 前進／後退（vx），左右 = 轉向（w）。拖曳時每 200ms 送一次目前的值；
// 放開送 0。韌體 500ms 沒收到就自己收步（手機斷線也安全）。中心 10% 是死區。
const joy=$('joy'),knob=$('knob');let jv=[0,0],timer=null,busy=false,pid=null;
function walk(v){return fetch('/walk?'+new URLSearchParams({vx:v[0],vy:0,w:v[1]}),{method:'POST'}).then(r=>r.text()).then(t=>$('msg').textContent=t).catch(()=>{})}
function send(){if(busy)return;busy=true;walk(jv).finally(()=>busy=false)}  // 上一次還沒回就跳過，避免排隊延遲
function setKnob(dx,dy){knob.style.transform=`translate(${dx}px,${dy}px)`}
function move(e){
  const r=joy.getBoundingClientRect(),R=r.width/2*0.66;
  let dx=e.clientX-(r.left+r.width/2),dy=e.clientY-(r.top+r.height/2);
  const d=Math.hypot(dx,dy);if(d>R){dx*=R/d;dy*=R/d}
  setKnob(dx,dy);
  const dz=v=>Math.abs(v)<0.1?0:(v-Math.sign(v)*0.1)/0.9;  // 死區外重新縮放到 0..1
  jv=[+dz(-dy/R).toFixed(2),+dz(dx/R).toFixed(2)];
}
function release(){if(pid===null)return;pid=null;clearInterval(timer);timer=null;jv=[0,0];setKnob(0,0);walk([0,0])}
joy.addEventListener('pointerdown',e=>{e.preventDefault();pid=e.pointerId;joy.setPointerCapture(pid);move(e);send();timer=setInterval(send,200)});
joy.addEventListener('pointermove',e=>{if(e.pointerId===pid)move(e)});
['pointerup','pointercancel'].forEach(n=>joy.addEventListener(n,e=>{if(e.pointerId===pid)release()}));
document.addEventListener('visibilitychange',()=>{if(document.hidden)release()});
document.querySelectorAll('button[data-p]').forEach(b=>b.onclick=()=>
  fetch('/speed?p='+b.dataset.p,{method:'POST'}).then(r=>r.text()).then(t=>$('msg').textContent=t).then(poll));
async function poll(){
  if(!J)return;
  try{
    const s=await (await fetch('/status')).json();
    $('cLoad').textContent=s.engaged?'上力':'卸力';$('cLoad').className='chip on';
    const m=s.show?'表演中':s.walking?'走路中':s.busy?'動作中':'停著';$('cBusy').textContent=m;$('cBusy').className='chip'+(m!=='停著'?' on':'');
    $('cLock').textContent=s.locked?s.lockReason+'鎖定':s.batLow?'電量低':'正常';$('cLock').className='chip '+(s.locked?'bad':s.batLow?'warn':'on');
    document.querySelectorAll('button[data-p]').forEach(b=>b.classList.toggle('on',b.dataset.p===(s.fast?'fast':'normal')));
    S0=s;
    let h='';for(let i=0;i<6;i++)h+=`<tr data-l="${i+1}" class="${sel[0]===i+1?'sel':''}"><td>${i+1}</td>${cell(i,s)}${cell(6+i,s)}</tr>`;
    $('tb').innerHTML=h;
    $('jNow').textContent=fmt(s.pos[jIdx()]);
    if(!standing())okStand=false;
    if(!hold&&!drag&&!inflight&&Date.now()-lastUser>1500)syncSlider();  // 沒在操作時，滑桿跟著機器人現在的角度
    $('foot').textContent='電池 '+(s.bat>0?s.bat.toFixed(2)+' V（約 '+s.pct+'%）':'—')+'　最高溫 '+s.maxTemp+'°C';
    $('foot').className='foot'+(s.locked&&s.lockReason==='電量過低'?' bad':s.batLow?' warn':'');
  }catch(e){$('foot').textContent='連不到機器人'}
}
// 單顆馬達。關節編號 0..5 = 第 1..6 隻腳的抬腿、6..11 = 髖（和 /status 的陣列順序一樣）
let J=null,S0=null,sel=[1,0],okStand=false;
const fmt=d=>d==null?'—':(d>0?'+':d<0?'−':'')+Math.abs(d).toFixed(1)+'°';
const jIdx=()=>sel[1]*6+sel[0]-1;
const TOL=3.6;  // 和韌體一樣：超出可動範圍 3.6° 以上就不能動作
// 超出範圍時提示要往哪轉（和韌體的錯誤訊息一致）：太大往負的方向、太小往正的方向
function turn(i,d){const down=d>J.fmax[i],n=Math.ceil(down?d-J.fmax[i]:J.fmin[i]-d);
  if(i<6)return (down?'要往下轉':'要往上轉')+' ≥'+n+'°';
  const l=i-5,to=down?(l===1?6:l-1):(l===6?1:l+1);
  return (down?'要逆時針轉':'要順時針轉')+' ≥'+n+'°（往第 '+to+' 隻腳）'}
function cell(i,s){const d=s.pos[i],t=s.temp[i],out=d!=null&&(d<J.fmin[i]-TOL||d>J.fmax[i]+TOL);
  return `<td class="${out?'bad':''}"><b>${fmt(d)}</b><small class="${out?'':tcls(t)}">ID ${J.ids[i]}・${t||'—'}°C</small>${out?`<small>${turn(i,d)}</small>`:''}</td>`}
function standing(){return S0&&S0.engaged&&S0.pos.slice(0,6).some(d=>d!=null&&d<-45)}
function showSel(sync){
  const [l,k]=sel,i=jIdx(),r=$('jR');
  document.querySelectorAll('#jLeg button').forEach(b=>b.classList.toggle('on',+b.dataset.l===l));
  document.querySelectorAll('#jKind button').forEach(b=>b.classList.toggle('on',+b.dataset.k===k));
  document.querySelectorAll('#tb tr').forEach(tr=>tr.classList.toggle('sel',+tr.dataset.l===l));
  $('jName').textContent=`第 ${l} 隻腳的${k?'髖':'抬腿'}馬達（ID ${J.ids[i]}）`;
  r.min=Math.ceil(J.lo[i]);r.max=Math.floor(J.hi[i]);
  const prev=l===1?6:l-1,next=l===6?1:l+1;
  $('jLo').textContent=(k?`往第 ${prev} 隻腳 `:'↓ 往下 ')+fmt(+r.min);
  $('jHi').textContent=fmt(+r.max)+(k?` 往第 ${next} 隻腳`:' 往上 ↑');
  if(sync){syncSlider();$('jNow').textContent=fmt(S0&&S0.pos[i])}
  $('jVal').textContent=fmt(+r.value);
}
// 「現在的角度」：上力時用韌體的目標角度（最準，不受讀取延遲影響），卸力時用實際讀到的位置
let hold=null,drag=false,inflight=false,lastUser=0;
function cur(){const i=jIdx();return !S0?null:S0.engaged&&S0.tgt?S0.tgt[i]:S0.pos[i]}
function syncSlider(){const d=cur();if(d==null)return;$('jR').value=Math.round(d);$('jVal').textContent=fmt(+$('jR').value)}
// 範圍外（例如收納中抬腿 +105°）不能從這裡調，不然會一口氣跳到範圍邊界
function inRange(){const c=cur(),r=$('jR');if(c==null||(c>=+r.min-0.5&&c<=+r.max+0.5))return true;
  $('msg').textContent=`目前 ${fmt(c)} 超出單顆可調範圍 ${fmt(+r.min)}～${fmt(+r.max)}，請先用上面的姿勢按鈕回到範圍內`;return false}
// 站著時第一次調要確認；回傳 [可以送, 有沒有跳出確認視窗]
function ask(){if(!standing()||okStand)return [true,false];const ok=confirm('機器人站著，單獨動一個關節可能會晃或倒。確定要調？');okStand=ok;return [ok,true]}
// 上一次還沒回就先記著，回來後只送最新的值（目標是絕對角度，不用每一步都送到）
let pend=null;
async function sendJoint(deg){
  if(inflight){pend=deg;return}
  inflight=true;lastUser=Date.now();
  try{const r=await fetch('/joint?'+new URLSearchParams({leg:sel[0],k:sel[1],deg}),{method:'POST'});$('msg').textContent=await r.text()}
  catch(e){$('msg').textContent='送不出去：'+e}
  finally{inflight=false;lastUser=Date.now();if(pend!=null){const p=pend;pend=null;sendJoint(p)}}
}
function bump(n){const r=$('jR');r.value=Math.min(+r.max,Math.max(+r.min,+r.value+n));$('jVal').textContent=fmt(+r.value);sendJoint(+r.value)}
// ±5°：點一下轉 5°；按住 0.5 秒後每 0.12 秒轉 2°（約 17°/s），放開就停
function press(e,d){
  e.preventDefault();
  if(hold||!inRange())return;
  const [ok,asked]=ask();if(!ok)return;
  if(Date.now()-lastUser>1500)syncSlider();  // 從現在的角度開始加減
  bump(d);
  if(asked)return;  // 跳過確認視窗的話手指已經放開了，不進連續模式
  hold={t:setTimeout(()=>{if(hold)hold.i=setInterval(()=>bump(Math.sign(d)*2),120)},500)};
}
function unpress(){if(!hold)return;clearTimeout(hold.t);clearInterval(hold.i);hold=null;lastUser=Date.now()}
[['jm',-5],['jp',5]].forEach(([id,d])=>{const b=$(id);
  b.addEventListener('pointerdown',e=>press(e,d));
  ['pointerup','pointerleave','pointercancel'].forEach(n=>b.addEventListener(n,unpress));
  b.addEventListener('contextmenu',e=>e.preventDefault())});
document.addEventListener('visibilitychange',()=>{if(document.hidden)unpress()});
document.querySelectorAll('#jLeg button').forEach(b=>b.onclick=()=>{sel[0]=+b.dataset.l;showSel(true)});
document.querySelectorAll('#jKind button').forEach(b=>b.onclick=()=>{sel[1]=+b.dataset.k;showSel(true)});
$('tb').onclick=e=>{const tr=e.target.closest('tr');if(tr){sel[0]=+tr.dataset.l;showSel(true)}};
const jr=$('jR');
jr.addEventListener('pointerdown',()=>{drag=true;if(!inRange()){drag=false;syncSlider()}});
jr.oninput=()=>{drag=true;$('jVal').textContent=fmt(+jr.value)};
jr.onchange=()=>{drag=false;if(!inRange()){syncSlider();return}
  const [ok]=ask();if(!ok){syncSlider();return}sendJoint(+jr.value)};
fetch('/joints').then(r=>r.json()).then(j=>{J=j;return poll()}).then(()=>{showSel(true);setInterval(poll,1000)})
  .catch(()=>$('foot').textContent='連不到機器人');
</script></body></html>)HTML";

void handleStatus() {
  String j = "{\"engaged\":";
  j += motion::engaged() ? "true" : "false";
  j += ",\"busy\":";
  j += pose::busy() || motion::busy() ? "true" : "false";
  j += ",\"walking\":";
  j += gait::walking() ? "true" : "false";
  j += ",\"show\":";
  j += show::busy() ? "true" : "false";
  j += ",\"fast\":";
  j += gait::gear() == gait::GEAR_FAST ? "true" : "false";
  j += ",\"locked\":";
  j += safety::locked() ? "true" : "false";
  j += ",\"lockReason\":\"" + String(safety::lockReason()) + "\"";
  j += ",\"bat\":" + String(safety::batteryV(), 2) + ",\"pct\":" + String(safety::batteryPct());
  j += ",\"batLow\":";
  j += safety::batteryLow() ? "true" : "false";
  j += ",\"maxTemp\":" + String(safety::maxTemp()) + ",\"temp\":[";
  for (int i = 0; i < NUM_LEGS * 2; i++) j += (i ? "," : "") + String(safety::temp(i));
  j += "],\"vin\":[";
  for (int i = 0; i < NUM_LEGS * 2; i++) j += (i ? "," : "") + String(safety::vin(i));
  // 實際角度（背景監控輪流讀的，約 1.2 秒更新一輪）；沒讀到是 null
  j += "],\"pos\":[";
  for (int i = 0; i < NUM_LEGS * 2; i++) {
    int16_t p;
    j += i ? "," : "";
    j += safety::pos(i, p) ? String(motion::posToDeg(motion::joint(i), p), 1) : String("null");
  }
  // 上力時的目標角度：單顆控制以這個為基準（實際位置會有讀取延遲和誤差）
  if (motion::engaged()) {
    LegAngles t[NUM_LEGS];
    motion::target(t);
    j += "],\"tgt\":[";
    for (int i = 0; i < NUM_LEGS * 2; i++)
      j += (i ? "," : "") + String(i < NUM_LEGS ? t[i].lift : t[i - NUM_LEGS].hip, 1);
  }
  j += "]}";
  server.send(200, "application/json", j);
}

// 每個關節的 ID 和角度範圍（度）：lo..hi = 走路範圍（單顆控制可以調的範圍）、fmin..fmax = 舵機可動範圍
void handleJoints() {
  String ids, lo, hi, fmin, fmax;
  for (int i = 0; i < NUM_LEGS * 2; i++) {
    const JointCfg &c = motion::joint(i);
    const char *sep = i ? "," : "";
    float a = motion::posToDeg(c, c.walkMin), b = motion::posToDeg(c, c.walkMax);
    float fa = motion::posToDeg(c, c.posMin), fb = motion::posToDeg(c, c.posMax);
    ids += sep + String(c.id);
    lo += sep + String(min(a, b), 1);
    hi += sep + String(max(a, b), 1);
    fmin += sep + String(min(fa, fb), 1);
    fmax += sep + String(max(fa, fb), 1);
  }
  server.send(200, "application/json",
              "{\"ids\":[" + ids + "],\"lo\":[" + lo + "],\"hi\":[" + hi + "],\"fmin\":[" + fmin + "],\"fmax\":[" +
                  fmax + "]}");
}

void handleJoint() {
  int leg = server.arg("leg").toInt();
  bool hip = server.arg("k") == "1";
  float deg = server.arg("deg").toFloat();
  server.send(200, "text/plain; charset=utf-8", g_joint(leg, hip, deg));
}

void handleCmd() {
  String c = server.arg("c");
  server.send(200, "text/plain; charset=utf-8", g_action(c));
}

void handleWalk() {
  float vx = server.arg("vx").toFloat(), vy = server.arg("vy").toFloat(), w = server.arg("w").toFloat();
  server.send(200, "text/plain; charset=utf-8", g_walk(vx, vy, w, true));
}

// 速度檔位：整組切換（週期、擺動、該檔的直線修正），走路中切換也可以；檔位存 NVS
void handleSpeed() {
  bool fast = server.arg("p") == "fast";
  gait::setGear(fast ? gait::GEAR_FAST : gait::GEAR_NORMAL);
  server.send(200, "text/plain; charset=utf-8",
              String("速度：") + gait::gearName(gait::gear()) + "（週期 " + String(gait::period(), 0) + " ms、擺動 " +
                  String(gait::stroke(), 0) + "°、直線修正 " + String(gait::trim(), 2) + " / " +
                  String(gait::heading(), 0) + "°）");
}

}  // namespace

void begin(ActionFn action, WalkFn walk, JointFn joint) {
  g_action = action;
  g_walk = walk;
  g_joint = joint;
  if (strlen(WIFI_PASS) < 8 || strcmp(WIFI_PASS, "change-me") == 0) {
    Serial.println("[網頁] secrets.h 的 WIFI_PASS 還沒改（至少 8 個字元），不開熱點");
    return;
  }
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(WIFI_SSID, WIFI_PASS)) {
    Serial.println("[網頁] 開熱點失敗");
    return;
  }
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/cmd", HTTP_POST, handleCmd);
  server.on("/walk", HTTP_POST, handleWalk);
  server.on("/speed", HTTP_POST, handleSpeed);
  server.on("/joints", HTTP_GET, handleJoints);
  server.on("/joint", HTTP_POST, handleJoint);
  server.onNotFound([] { server.send(404, "text/plain", "not found"); });
  server.begin();
  g_up = true;
  Serial.printf("[網頁] 熱點 %s，打開 http://%s\n", WIFI_SSID, WiFi.softAPIP().toString().c_str());
}

void update() {
  if (g_up) server.handleClient();
}

}  // namespace web
