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
#msg{min-height:1.4em;margin:0 0 12px;color:var(--mute);font-size:14px}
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
</style></head><body><main>
<h1>Hexapod</h1>
<div class="chips"><span class="chip" id="cLoad">—</span><span class="chip" id="cBusy">—</span><span class="chip" id="cLock">—</span></div>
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
<p id="msg"></p>
<div class="card"><table><thead><tr><th>腳</th><th>抬腿</th><th>髖</th></tr></thead><tbody id="tb"></tbody></table>
<div class="foot" id="foot">連線中…</div></div>
</main><script>
const $=id=>document.getElementById(id);
const W=60,S=65;
function tcls(t){return t>=S?'bad':t>=W?'warn':''}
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
  try{
    const s=await (await fetch('/status')).json();
    $('cLoad').textContent=s.engaged?'上力':'卸力';$('cLoad').className='chip on';
    const m=s.show?'表演中':s.walking?'走路中':s.busy?'動作中':'停著';$('cBusy').textContent=m;$('cBusy').className='chip'+(m!=='停著'?' on':'');
    $('cLock').textContent=s.locked?s.lockReason+'鎖定':s.batLow?'電量低':'正常';$('cLock').className='chip '+(s.locked?'bad':s.batLow?'warn':'on');
    document.querySelectorAll('button[data-p]').forEach(b=>b.classList.toggle('on',b.dataset.p===(s.fast?'fast':'normal')));
    let h='';for(let i=0;i<6;i++){const a=s.temp[i],b=s.temp[6+i];
      h+=`<tr><td>${i+1}</td><td class="${tcls(a)}">${a||'—'}°C</td><td class="${tcls(b)}">${b||'—'}°C</td></tr>`}
    $('tb').innerHTML=h;
    $('foot').textContent='電池 '+(s.bat>0?s.bat.toFixed(2)+' V（約 '+s.pct+'%）':'—')+'　最高溫 '+s.maxTemp+'°C';
    $('foot').className='foot'+(s.locked&&s.lockReason==='電量過低'?' bad':s.batLow?' warn':'');
  }catch(e){$('foot').textContent='連不到機器人'}
}
poll();setInterval(poll,1000);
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
  j += gait::period() <= gait::FAST_PERIOD_MS ? "true" : "false";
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
  j += "]}";
  server.send(200, "application/json", j);
}

void handleCmd() {
  String c = server.arg("c");
  server.send(200, "text/plain; charset=utf-8", g_action(c));
}

void handleWalk() {
  float vx = server.arg("vx").toFloat(), vy = server.arg("vy").toFloat(), w = server.arg("w").toFloat();
  server.send(200, "text/plain; charset=utf-8", g_walk(vx, vy, w, true));
}

// 速度檔位：只改步態週期（步長不變），走路中切換也可以
void handleSpeed() {
  bool fast = server.arg("p") == "fast";
  gait::setPeriod(fast ? gait::FAST_PERIOD_MS : gait::PERIOD_MS);
  server.send(200, "text/plain; charset=utf-8",
              String("速度：") + (fast ? "快" : "一般") + "（週期 " + String(gait::period(), 0) + " ms）");
}

}  // namespace

void begin(ActionFn action, WalkFn walk) {
  g_action = action;
  g_walk = walk;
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
  server.onNotFound([] { server.send(404, "text/plain", "not found"); });
  server.begin();
  g_up = true;
  Serial.printf("[網頁] 熱點 %s，打開 http://%s\n", WIFI_SSID, WiFi.softAPIP().toString().c_str());
}

void update() {
  if (g_up) server.handleClient();
}

}  // namespace web
