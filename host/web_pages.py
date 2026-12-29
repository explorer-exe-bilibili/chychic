"""Web 控制台前端页面模板（主遥控页 PAGE / 标定页 CALIB_PAGE / 考核调试页 DEMO_PAGE）。

从 teleop.py 独立拆分出来，避免 2100+ 行内联 HTML/JS/CSS 与后端控制循环混在一起；
teleop.py 通过 ``from web_pages import CALIB_PAGE, DEMO_PAGE, PAGE`` 导出，对外接口完全兼容。
"""

from __future__ import annotations

PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>机甲遥控</title>
<style>
:root{
  --bg:#0e1114; --panel:#161b20; --panel2:#1b2128; --line:#2a323a;
  --text:#dfe6ee; --muted:#8a97a3; --accent:#3f9bfa;
  --ok:#3ddc84; --warn:#f0b429; --bad:#ff5c52; --radius:14px;
}
*{box-sizing:border-box}
html,body{margin:0;min-height:100%}
body{background:var(--bg);color:var(--text);
  font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
  padding:10px;max-width:1280px;margin:0 auto;
  display:flex;flex-direction:column;gap:10px;padding-bottom:24px}
header{display:flex;align-items:center;gap:8px;flex-wrap:wrap;
  background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
  padding:8px 12px;position:sticky;top:0;z-index:20}
header .t{font-weight:650;letter-spacing:.4px;margin-right:4px}
.pill{font-size:12px;padding:3px 9px;border-radius:999px;background:var(--panel2);
  color:var(--muted);border:1px solid var(--line);font-variant-numeric:tabular-nums;white-space:nowrap}
.pill.ok{color:#b9f5cf;border-color:#2c5b3c;background:#15261c}
.pill.warn{color:#ffe1a3;border-color:#5b4a20;background:#2a2213}
.pill.bad{color:#ffc9c4;border-color:#5e2a26;background:#2a1716}
a.pill{text-decoration:none;cursor:pointer}
a.pill:hover{color:var(--text);border-color:#3b4753}
header .sp{flex:1}
button{font:inherit;color:var(--text);background:#212a32;border:1px solid var(--line);
  border-radius:10px;padding:9px 14px;cursor:pointer;transition:background .15s,transform .05s}
button:hover{background:#28323c}
button:active{transform:scale(.98)}
button.primary{background:var(--accent);border-color:transparent;color:#04121f;font-weight:650}
button.danger{background:#3a1d1b;border-color:#6b2f2a;color:#ffbdb7}
button.on{background:#1c3323;border-color:#2f6b41;color:#c9f7d8}
button:disabled{opacity:.45;cursor:not-allowed}
.stopal{padding:10px 20px;font-size:16px;font-weight:700;flex:0 0 auto}

main{display:grid;gap:10px;grid-template-columns:1fr;align-items:start}
@media(min-width:880px){main{grid-template-columns:minmax(0,2fr) minmax(0,3fr)}}
.col{display:flex;flex-direction:column;gap:10px;min-width:0}
.card{background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
  padding:12px;min-width:0}
.card h2{margin:0 0 10px;font-size:12px;font-weight:650;color:var(--muted);
  letter-spacing:.8px;text-transform:uppercase}
#cam{width:100%;aspect-ratio:16/9;object-fit:contain;background:#05070a;
  border-radius:10px;display:block}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
.row.wrap{flex-wrap:wrap}
.row+.row{margin-top:8px}
.muted{font-size:12px;color:var(--muted);line-height:1.6}
.ok{color:var(--ok)} .warn{color:var(--warn)} .bad{color:var(--bad)}
.msg{font-size:13px;color:#9fd7ff;margin-top:8px;min-height:18px}
.note{font-size:12px;color:var(--muted);margin-top:2px;min-height:16px;
  font-variant-numeric:tabular-nums}

/* 摇杆 */
#drive-pad{display:flex;justify-content:center}
#pad{position:relative;width:min(72vw,340px);max-width:100%;aspect-ratio:1;
  border-radius:50%;background:radial-gradient(circle at 50% 42%,#232d36,#141a20 72%);
  border:2px solid var(--line);touch-action:none;user-select:none}
#pad::after{content:"";position:absolute;inset:24%;border:1px dashed #39434d;
  border-radius:50%;pointer-events:none}
#knob{position:absolute;width:24%;aspect-ratio:1;border-radius:50%;left:38%;top:38%;
  background:radial-gradient(circle at 35% 30%,#7bb8ff,#2f6fb8);
  box-shadow:0 0 18px rgba(63,155,250,.45);pointer-events:none;transition:background .15s}
#knob.drag{background:radial-gradient(circle at 35% 30%,#a7d2ff,#3f9bfa)}
#sliders{display:none;flex-direction:column;gap:12px}
.srow{display:flex;align-items:center;gap:10px}
.slab{width:34px;font-size:13px;color:var(--muted)}
.sval{width:52px;text-align:right;font-size:13px;color:var(--accent);
  font-variant-numeric:tabular-nums}
input[type=range]{-webkit-appearance:none;appearance:none;height:34px;flex:1;background:transparent}
input[type=range]::-webkit-slider-runnable-track{height:8px;border-radius:999px;
  background:linear-gradient(90deg,#28323c,#39434d)}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:26px;height:26px;
  margin-top:-9px;border-radius:50%;background:var(--accent);border:2px solid #0b1520}
input[type=range]::-moz-range-track{height:8px;border-radius:999px;background:#39434d}
input[type=range]::-moz-range-thumb{width:24px;height:24px;border-radius:50%;
  background:var(--accent);border:2px solid #0b1520}
details.card > summary{cursor:pointer;font-size:12px;font-weight:650;color:var(--muted);
                       list-style:none;margin:0}
details.card > summary::-webkit-details-marker{display:none}
details.card > summary::before{content:"▸ "}
details.card[open] > summary::before{content:"▾ "}
details.card[open] > summary{margin-bottom:10px}
details.mini{margin-top:10px}
details.mini summary{cursor:pointer;font-size:12px;color:var(--muted);
  list-style:none;padding:4px 0}
details.mini summary::-webkit-details-marker{display:none}
details.mini summary::before{content:"▸ "}
details.mini[open] summary::before{content:"▾ "}
input[type=number]{width:78px;background:#0f1418;color:var(--text);
  border:1px solid var(--line);border-radius:8px;padding:7px;font-size:13px}

/* 升降 */
#liftstate{font-size:13px;color:var(--muted);font-variant-numeric:tabular-nums}
.sep{border:0;border-top:1px solid var(--line);margin:14px 0 10px}
.sectitle{font-size:12px;font-weight:650;color:var(--muted);letter-spacing:.8px;
  text-transform:uppercase}
#hint-lift{margin-top:6px}
  #chartcard canvas { width: 100%; height: 200px; display: block; background: #0d0d0d;
                     border: 1px solid var(--line); border-radius: 8px; }
  #chartkeys label { display: flex; align-items: center; gap: 4px; }
  #lfcard canvas { width: 100%; height: 150px; display: block; background: #0d0d0d;
                   border: 1px solid var(--line); border-radius: 8px; }
</style></head>
<body>

<header>
  <span class="t">机甲遥控</span>
  <a class="pill" href="/demo" title="算法组中期考核实时检测">中期考核</a>
  <span id="link" class="pill bad">未连接</span>
  <span id="mode" class="pill">模式 —</span>
  <span id="hz" class="pill">上报 0.0 Hz</span>
  <span id="fault" class="pill bad" style="display:none"></span>
  <span class="sp"></span>
  <button id="stop" class="danger stopal">急停</button>
</header>

<main>
  <div class="col">
    <section class="card">
      <h2>摄像头</h2>
      <img id="cam" src="/video" alt="camera">
      <div id="camoff" class="muted" style="display:none;padding:18px 8px;text-align:center;border:1px dashed #333;border-radius:10px">视频预览已关闭（已断开推流，不影响视觉检测）</div>
      <div class="row" style="margin-top:10px">
        <button id="rec">● 录制</button>
        <span class="muted" id="recmsg">录到「下载」文件夹</span>
      </div>
      <div class="row wrap">
        <label class="muted" style="display:flex;align-items:center;gap:4px">
          <input type="checkbox" id="camon" checked> 摄像头画面（关掉省手机 CPU）
        </label>
        <label class="muted" style="display:flex;align-items:center;gap:4px">
          <input type="checkbox" id="ringov" checked> 画环（只画实际用的三个）
        </label>
        <label class="muted" style="display:flex;align-items:center;gap:4px">
          <input type="checkbox" id="usegyro"> 使用陀螺仪转向（默认编码器）
        </label>
      </div>
      <div class="row">
        <span class="muted" id="imuLine">IMU —</span>
      </div>
      <div class="row">
        <span class="muted" id="rvis">视觉 —</span>
      </div>
    </section>

    <section class="card">
      <h2>剧本 mission.py</h2>
      <div class="row wrap">
        <button data-mission="a">A 区</button>
        <button data-mission="b">B 区</button>
        <button data-mission="c">C 区</button>
        <button data-mission="d">D 区</button>
        <button data-mission="all" class="primary">整个任务</button>
      </div>
      <div class="row wrap">
        <button id="mstop" class="danger">停止</button>
        <button id="mreload">重新加载</button>
        <button id="qrclr">清二维码</button>
        <button id="bbdump">导出黑匣子</button>
      </div>
      <div class="row wrap">
        <button id="lfon">基础循迹</button>
        <button id="lfoff">循迹停</button>
        <label style="display:inline-flex;align-items:center;gap:6px;font-size:13px;"
               title="手动循迹模式下连续脱线超时自动刹车，用相机在有限扇区内找回黑线">
          <input type="checkbox" id="lfrec"> 脱线相机找线
        </label>
      </div>
      <div class="msg" id="mmsg">改完 mission.py 保存，点「重新加载」即可，不用重启</div>
      <div class="note" id="mnote"></div>
      <div class="note" id="mstate"></div>
    </section>
  </div>

  <div class="col">
    <details class="card" id="drivecard" open>
      <summary>控制 / 升降</summary>
      <div id="drive-pad"><div id="pad"><div id="knob"></div></div></div>
      <div id="sliders">
        <div class="srow">
          <span class="slab">前进</span>
          <input id="sv" type="range" min="-100" max="100" step="5" value="0">
          <span class="sval" id="svv">0</span>
        </div>
        <div class="srow">
          <span class="slab">转向</span>
          <input id="sw" type="range" min="-100" max="100" step="5" value="0">
          <span class="sval" id="swv">0</span>
        </div>
      </div>
      <div class="row" style="margin-top:10px">
        <button id="m-knob" class="on">圆盘</button>
        <button id="m-dpad">双滑块</button>
        <span style="flex:1"></span>
        <span class="muted" id="readout">拖动摇杆，或 W A S D</span>
      </div>
      <details class="mini"><summary>限幅</summary>
        <div class="row">
          <label class="muted">v-max <input id="lv" type="number" step="0.05" min="0.05" max="2" value="__MAXV__"></label>
          <label class="muted">w-max <input id="lw" type="number" step="0.1" min="0.1" max="4" value="__MAXW__"></label>
          <button id="lapply">应用</button>
          <span class="muted" id="lmsg"></span>
        </div>
      </details>

      <hr class="sep">
      <div class="row">
        <span class="sectitle">升降台</span>
        <span id="liftstate">—</span>
      </div>
      <div class="row">
        <input id="lmm" type="number" min="0" step="1" value="70" inputmode="numeric">
        <button data-lift="move">移到</button>
        <button data-lift="zero">设零</button>
        <button data-lift="stop">停</button>
      </div>
      <div class="row">
        <input id="ljog" type="range" min="100" max="1000" step="50" value="600">
        <span class="sval" id="ljogv">600‰</span>
      </div>
      <div class="row">
        <button id="lup">↑ 点动上升</button>
        <button id="ldn">↓ 点动下降</button>
        <span class="muted">按住才转，松手自停</span>
      </div>
      <div class="muted" id="liftmsg" style="margin-top:6px"></div>
    </details>

    <section class="card" id="chartcard">
      <h2>实时曲线</h2>
      <canvas id="chart"></canvas>
      <div class="row wrap" id="chartkeys">
        <label class="muted"><input type="checkbox" data-series="line" checked> 视觉线</label>
        <label class="muted"><input type="checkbox" data-series="vl" checked> 轮速 L</label>
        <label class="muted"><input type="checkbox" data-series="vr" checked> 轮速 R</label>
        <label class="muted"><input type="checkbox" data-series="dist"> 距离</label>
        <label class="muted"><input type="checkbox" data-series="lift"> 升降</label>
      </div>
      <div class="muted" id="chartinfo">最近约 55 秒（300ms 一点，指数平滑）</div>
    </section>

    <section class="card" id="lfcard">
      <h2>循迹模块 <span class="muted" id="lfinfo">—</span></h2>
      <canvas id="lfchart"></canvas>
      <div class="muted" id="lfbottom">五路红外（上=1号最左，下=5号最右），曲线在上方=压到黑线</div>
    </section>

  </div>
</main>

<footer class="row" style="margin-top:4px">
  <a href="/calib" style="text-decoration:none;color:var(--text);background:#212a32;
     border:1px solid var(--line);border-radius:10px;padding:9px 14px">标定页 →</a>
  <span class="muted">页面在后台会自动停车</span>
</footer>

<script>
const $ = id => document.getElementById(id);
const MAXV0 = __MAXV__, MAXW0 = __MAXW__;
let MAXV = MAXV0, MAXW = MAXW0;

/* ---------------- 指令上报：20Hz ---------------- */
const CID = Math.random().toString(36).slice(2, 10);
let v = 0, w = 0, dead = false, lastSendOk = 0, sentCount = 0, hz = 0;
let cmdInFlight = false, cmdPending = false, cmdIgnored = false;

async function fetchWithTimeout(url, opts = {}, ms = 1200) {
  const ac = new AbortController();
  const timer = setTimeout(() => ac.abort(), ms);
  try {
    return await fetch(url, { ...opts, signal: ac.signal });
  } finally {
    clearTimeout(timer);
  }
}

let missionActive = false;
let lastCmdAt = 0;

async function sendCmd(force = false) {
  // 页面在后台时不要持续发空闲包，避免和前台页面抢主控锁或占满浏览器 6 路连接池
  if (document.hidden && !force) return;
  // 跑剧本或静止未拖动摇杆时降频到 4Hz（250ms < 800ms 看门狗），手动操控期间保持 20Hz
  const idleOrMission = (missionActive || (!dragging && Math.abs(v) < 1e-4 && Math.abs(w) < 1e-4));
  const nowMs = performance.now();
  if (!force && idleOrMission && (nowMs - lastCmdAt) < 240) return;
  if (cmdInFlight) { cmdPending = true; return; }
  cmdInFlight = true;
  lastCmdAt = nowMs;
  const q = `v=${v.toFixed(3)}&w=${w.toFixed(3)}&dead=${dead ? 1 : 0}&cid=${CID}`;
  try {
    const resp = await fetchWithTimeout('/cmd?' + q, { method: 'POST' }, 1000);
    if (resp.ok) {
      const data = await resp.json().catch(() => null);
      cmdIgnored = Boolean(data && data.ignored);
      lastSendOk = performance.now(); sentCount++;
    }
  } catch (e) { /* 断连或超时自动释放，下个周期继续 */ }
  finally {
    cmdInFlight = false;
    if (cmdPending && !document.hidden) {
      cmdPending = false;
      queueMicrotask(() => sendCmd());
    }
  }
}
setInterval(sendCmd, 50);
setInterval(() => {
  const now = performance.now();
  hz = sentCount; sentCount = 0;
  const ok = now - lastSendOk < 1200;
  $('hz').textContent = cmdIgnored ? '上报 被另页占用' : ('上报 ' + hz.toFixed(1) + ' Hz');
  $('hz').className = 'pill ' + ((ok && !cmdIgnored) ? 'ok' : 'bad');
}, 1000);

/* ---------------- 摇杆 / 滑块 ---------------- */
const pad = $('pad'), knob = $('knob');
let dragging = false;

function setKnob(x, y) {          // x,y ∈ [-1,1]
  knob.style.left = (38 + x * 38) + '%';
  knob.style.top = (38 - y * 38) + '%';
  knob.classList.toggle('drag', dragging);
}
function applyPad(x, y) {         // 圆盘：x 右为正、y 上为正
  v = y * MAXV; w = -x * MAXW;
  setKnob(x, y);
  $('readout').textContent = `前进 ${v.toFixed(2)} m/s   转向 ${w.toFixed(2)} rad/s`;
}
function center() { v = 0; w = 0; setKnob(0, 0); $('readout').textContent = '已回中'; }

function padPos(e) {
  const r = pad.getBoundingClientRect();
  let x = (e.clientX - r.left) / r.width * 2 - 1;
  let y = -(e.clientY - r.top) / r.height * 2 + 1;
  const m = Math.hypot(x, y);
  if (m > 1) { x /= m; y /= m; }
  return [x, y];
}
pad.addEventListener('pointerdown', e => {
  dragging = true; dead = false; pad.setPointerCapture(e.pointerId);
  applyPad(...padPos(e));
});
pad.addEventListener('pointermove', e => { if (dragging && !dead) applyPad(...padPos(e)); });
pad.addEventListener('pointerup', () => { dragging = false; center(); sendCmd(true); });
pad.addEventListener('pointercancel', () => { dragging = false; center(); sendCmd(true); });
pad.addEventListener('lostpointercapture', () => { if (dragging) { dragging = false; center(); sendCmd(true); } });

/* 双滑块模式 */
const sv = $('sv'), sw = $('sw');
function sliderApply() {
  const a = sv.value / 100, b = sw.value / 100;
  v = a * MAXV; w = -b * MAXW;
  $('svv').textContent = sv.value;
  $('swv').textContent = sw.value;
  $('readout').textContent = `前进 ${v.toFixed(2)} m/s   转向 ${w.toFixed(2)} rad/s`;
}
// 拖动双滑块必须清除 dead 锁存（否则切过标签页或点过急停后双滑块永久失效）
sv.addEventListener('input', () => { dead = false; sw.value = 0; sliderApply(); sendCmd(true); });
sw.addEventListener('input', () => { dead = false; sv.value = 0; sliderApply(); sendCmd(true); });
sv.addEventListener('pointerdown', () => { dead = false; });
sw.addEventListener('pointerdown', () => { dead = false; });
function modeKnob() {
  $('sliders').style.display = 'none';
  $('drive-pad').style.display = 'flex';
  $('m-knob').classList.add('on'); $('m-dpad').classList.remove('on');
  center();
}
function modeDpad() {
  $('drive-pad').style.display = 'none';
  $('sliders').style.display = 'flex';
  $('m-dpad').classList.add('on'); $('m-knob').classList.remove('on');
  sv.value = 0; sw.value = 0; sliderApply();
}
$('m-knob').onclick = modeKnob;
$('m-dpad').onclick = modeDpad;

/* 键盘 */
const KEYMAP = {
  w: [1, 0], s: [-1, 0], a: [0, 1], d: [0, -1],
  arrowup: [1, 0], arrowdown: [-1, 0], arrowleft: [0, 1], arrowright: [0, -1]
};
document.addEventListener('keydown', e => {
  const k = e.key.toLowerCase();
  if (k === ' ') { dead = true; v = 0; w = 0; center(); fetch('/estop', { method: 'POST' }); sendCmd(); return; }
  const m = KEYMAP[k];
  if (!m) return;
  e.preventDefault();
  dead = false;
  if (m[0] !== 0) { sv.value = m[0] * 100; sw.value = 0; }
  if (m[1] !== 0) { sw.value = m[1] * 100; sv.value = 0; }
  if ($('sliders').style.display !== 'flex') modeDpad();
  sliderApply();
});
document.addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if (!KEYMAP[k]) return;
  sv.value = 0; sw.value = 0; sliderApply();
});

/* 急停 */
$('stop').onclick = () => {
  dead = true; v = 0; w = 0; center();
  fetch('/estop', { method: 'POST' });
  sendCmd();
};

/* 页面在后台 → 主动停车并暂停轮询；切回前台时解除后台暂停（急停需等用户推杆解除） */
document.addEventListener('visibilitychange', () => {
  if (document.hidden) { dragging = false; dead = true; v = 0; w = 0; center(); sendCmd(true); }
  else { sendCmd(true); }
});

/* ---------------- 限幅 ---------------- */
$('lapply').onclick = () => {
  const a = parseFloat($('lv').value), b = parseFloat($('lw').value);
  if (a > 0) MAXV = a;
  if (b > 0) MAXW = b;
  $('lmsg').textContent = `已应用 ${MAXV.toFixed(2)} m/s / ${MAXW.toFixed(2)} rad/s（服务端还会再限一次）`;
};



/* ---------------- 实时曲线 ---------------- */
const CHART = {
  N: 180,                       // 采样点数：250ms 一个 → 45 秒
  alpha: 0.25,                  // 指数平滑系数，越小越平滑
  series: {
    line: { name: '视觉线', color: '#4fc3f7', get: s => s.vision && s.vision.line },
    vl:   { name: '轮速L', color: '#8fd18f', get: s => s.v_l },
    vr:   { name: '轮速R', color: '#e0a030', get: s => s.v_r },
    dist: { name: '距离',  color: '#c792ea', get: s => s.vision && s.vision.dist },
    lift: { name: '升降',  color: '#ff8a65', get: s => s.lift && s.lift.pos },
  },
  data: {}, enabled: {},
};
for (const k in CHART.series) { CHART.data[k] = []; CHART.enabled[k] = false; }
document.querySelectorAll('[data-series]').forEach(cb => {
  const k = cb.dataset.series;
  CHART.enabled[k] = cb.checked;
  cb.onchange = () => { CHART.enabled[k] = cb.checked; drawChart(); };
});

const chartCv = $('chart'), chartCtx = chartCv.getContext('2d');

function pushSample(s) {
  for (const k in CHART.series) {
    const raw = CHART.series[k].get(s);
    const v = (typeof raw === 'number' && isFinite(raw)) ? raw : null;
    const arr = CHART.data[k];
    arr.push(v);
    if (arr.length > CHART.N) arr.shift();
  }
  drawChart();
}

function drawChart() {
  const dpr = window.devicePixelRatio || 1;
  const w = chartCv.clientWidth || 320;
  const h = chartCv.clientHeight || 200;
  if (chartCv.width !== Math.round(w * dpr) || chartCv.height !== Math.round(h * dpr)) {
    chartCv.width = Math.round(w * dpr);
    chartCv.height = Math.round(h * dpr);
  }
  const g = chartCtx;
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);

  // 网格
  g.strokeStyle = 'rgba(255,255,255,0.07)';
  g.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const y = (h - 1) * i / 4;
    g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke();
  }

  const keys = Object.keys(CHART.series).filter(k => CHART.enabled[k]);
  if (!keys.length) {
    g.fillStyle = '#777'; g.font = '12px system-ui';
    g.fillText('勾选上面的曲线', 10, 18);
    return;
  }

  let labelY = 16;
  for (const k of keys) {
    const meta = CHART.series[k];
    const arr = CHART.data[k];
    const vals = arr.filter(v => v !== null);
    if (vals.length < 2) continue;

    let lo = Math.min.apply(null, vals), hi = Math.max.apply(null, vals);
    if (hi - lo < 1e-6) { hi = lo + 1; }
    const pad = 8;
    const X = i => (i / (CHART.N - 1)) * w;
    const Y = v => h - pad - ((v - lo) / (hi - lo)) * (h - 2 * pad);

    // 指数平滑 + 二次贝塞尔连线（折线看起来不像锯齿）
    let ema = null, prev = null, started = false;
    g.strokeStyle = meta.color; g.lineWidth = 1.8; g.lineJoin = 'round';
    g.beginPath();
    for (let i = 0; i < arr.length; i++) {
      const raw = arr[i];
      if (raw === null) { ema = null; started = false; prev = null; continue; }
      ema = (ema === null) ? raw : ema + CHART.alpha * (raw - ema);
      const x = X(i), y = Y(ema);
      if (!started) { g.moveTo(x, y); started = true; }
      else {
        const mx = (prev.x + x) / 2, my = (prev.y + y) / 2;
        g.quadraticCurveTo(prev.x, prev.y, mx, my);
      }
      prev = { x: x, y: y };
    }
    if (prev) g.lineTo(prev.x, prev.y);
    g.stroke();

    // 数值标签：当前值 + 窗口范围
    const cur = vals[vals.length - 1];
    g.fillStyle = meta.color; g.font = '12px system-ui';
    g.fillText(meta.name + ' ' + cur.toFixed(1) + '  [' + lo.toFixed(0) + '~' + hi.toFixed(0) + ']', 8, labelY);
    labelY += 15;
  }
}
window.addEventListener('resize', drawChart);


/* ---------------- 循迹模块 60Hz 曲线 ---------------- */
const LF = {
  N: 300,                       // 300 点 @60Hz ≈ 5 秒
  mask: [],
  ok: false,
  last: { mask: 0, state: -1, err: 0, t: 0 },
};
const lfCv = $('lfchart'), lfCtx = lfCv.getContext('2d');
const LF_COLORS = ['#4fc3f7', '#8fd18f', '#e0a030', '#c792ea', '#ff8a65'];

function pushLF(d) {
  if (!d) return;
  LF.last = d;
  LF.mask.push(d.mask & 0x1f);
  if (LF.mask.length > LF.N) LF.mask.shift();
  LF.ok = true;
  const bits = [0, 1, 2, 3, 4].map(i => ((d.mask >> i) & 1) ? '●' : '○').join('');
  $('lfinfo').textContent = `线 ${bits}  状态 ${d.state}  err ${Number(d.err || 0).toFixed(2)}`;
  drawLF();
}
// 循迹曲线直接复用 /state 返回的 lf 字段，避免额外 12.5Hz /lf 轮询加重手机负载

function drawLF() {
  const dpr = window.devicePixelRatio || 1;
  const w = lfCv.clientWidth || 320;
  const h = lfCv.clientHeight || 150;
  if (lfCv.width !== Math.round(w * dpr) || lfCv.height !== Math.round(h * dpr)) {
    lfCv.width = Math.round(w * dpr);
    lfCv.height = Math.round(h * dpr);
  }
  const g = lfCtx;
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);

  const rows = 5, band = h / rows;
  g.font = '10px system-ui';
  g.textBaseline = 'middle';
  for (let i = 0; i < rows; i++) {
    const y0 = band * i;
    g.strokeStyle = 'rgba(255,255,255,0.06)';
    g.beginPath(); g.moveTo(0, y0); g.lineTo(w, y0); g.stroke();
    g.fillStyle = '#666';
    g.fillText(String(i + 1), 2, y0 + band / 2);
  }

  const n = LF.mask.length;
  if (n < 2) {
    g.fillStyle = '#777';
    g.fillText(LF.ok ? '等待数据…' : '无一 /lf 数据', 20, h / 2);
    return;
  }

  const x0 = 16, span = Math.max(1, w - x0 - 2);
  const X = i => x0 + (i / (LF.N - 1)) * span;
  for (let ch = 0; ch < rows; ch++) {
    const cy = band * ch + band / 2;
    const amp = Math.min(13, band * 0.30);
    g.strokeStyle = LF_COLORS[ch];
    g.lineWidth = 1.6;
    g.beginPath();
    let prevY = null;
    for (let i = 0; i < n; i++) {
      const bit = (LF.mask[i] >> ch) & 1;
      const y = bit ? cy - amp : cy + amp;
      const x = X(i);
      if (prevY === null) g.moveTo(x, y);
      else { g.lineTo(x, prevY); g.lineTo(x, y); }   // 阶梯线
      prevY = y;
    }
    g.stroke();
  }
}

/* ---------------- 状态轮询 ---------------- */
const MODE_CN = { 0: '空闲', 1: '循迹', 2: '手动', 3: '急停' };

let stateInFlight = false;
let gyroUpdating = false;
let lfRecUpdating = false;
async function pollState() {
  if (document.hidden || stateInFlight) return;
  stateInFlight = true;
  try {
    const resp = await fetchWithTimeout('/state', {}, 1500);
    const s = await resp.json();
    $('link').textContent = s.online ? '在线' : '离线';
    $('link').className = 'pill ' + (s.online ? 'ok' : 'bad');
    $('mode').textContent = '模式 ' + (MODE_CN[s.mode] || s.mode);
    $('mode').className = 'pill ' + (s.mode === 3 ? 'bad' : '');
    pushSample(s);
    if (s.lf) pushLF(s.lf);
    showFaults(s.faults);
    showVision(s.vision);
    showImu(s.imu, s.use_gyro);
    const lfrec = $('lfrec');
    if (lfrec && typeof s.lf_recover === 'boolean' && !lfRecUpdating) {
      lfrec.checked = s.lf_recover;
    }
    showMission(s.mission);
    showLift(s.lift);
  } catch (e) {
    $('link').textContent = '断连';
    $('link').className = 'pill bad';
  } finally {
    stateInFlight = false;
  }
}
setInterval(pollState, 120);
pollState();

function showVision(x) {
  const el = $('rvis');
  if (!x) { el.textContent = '视觉 —'; return; }
  if (x.age > 3) { el.textContent = '视觉 无画面' + (x.err ? (' · ' + x.err) : ''); el.className = 'muted bad'; return; }
  const line = (x.line === null || x.line === undefined) ? '—' : (x.line >= 0 ? '+' : '') + x.line.toFixed(2);
  el.textContent = `视觉 线 ${line}  块 ${x.blocks}  环 ${x.rings}`
    + (x.tags && x.tags.length ? `  tag ${x.tags.join(',')}` : '')
    + (x.qr ? `  码 ${x.qr}` : '')
    + (x.dist ? `  距 ${x.dist}mm` : '')
    + `  ${(x.age * 1000) | 0}ms`;
  el.className = 'muted';
}

function showImu(im, useGyro) {
  const el = $('imuLine');
  const cb = $('usegyro');
  if (cb && typeof useGyro === 'boolean' && !gyroUpdating) {
    cb.checked = useGyro;
  }
  const wantGyro = Boolean(useGyro);
  if (!im) {
    el.textContent = 'IMU —（转向：编码器）';
    el.className = 'muted';
    return;
  }
  if (im.age === null || im.age === undefined || im.age >= 1e6) {
    el.textContent = 'IMU 未收到数据（转向：编码器）';
    el.className = 'muted warn';
    return;
  }
  let modeTxt;
  if (!wantGyro) {
    modeTxt = '（转向：编码器）';
  } else if (im.ready) {
    modeTxt = '（转向：陀螺仪）';
  } else {
    modeTxt = '（陀螺仪不可用，退回编码器）';
  }
  el.textContent = `IMU 航向 ${im.yaw.toFixed(1)}°  年龄 ${im.age.toFixed(2)}s  零偏 ${im.bias_dps.toFixed(2)}°/s${modeTxt}`;
  el.className = 'muted ' + ((wantGyro && !im.ready) ? 'warn' : (im.ready ? 'ok' : 'warn'));
}

function showFaults(f) {
  const el = $('fault');
  if (!el) return;
  if (!f) { el.style.display = 'none'; return; }
  const tags = [];
  if (f.low_volt) tags.push('低电压');
  if (f.stall) tags.push('堵转');
  if (f.watchdog) tags.push('看门狗');
  if (f.encoder_err) tags.push('编码器异常');
  if (tags.length) {
    el.textContent = '⚠ ' + tags.join(' / ');
    el.style.display = '';
  } else {
    el.style.display = 'none';
  }
}

function showMission(m) {
  if (!m) return;
  missionActive = Boolean(m.active);
  $('mstate').textContent = m.active
    ? `运行中 ${m.t.toFixed(1)}s` : (m.name ? '已停止' : '未运行');
  if (m.note) $('mnote').textContent = m.note;
}

const LIFT_STATE_CN = { 0: '未设零', 1: '空闲', 2: '运行中', 3: '到位', 4: '故障' };
function showLift(l) {
  const el = $('liftstate');
  if (!l) { el.textContent = '—（等遥测）'; return; }
  el.textContent = `${LIFT_STATE_CN[l.state] || l.state}  位置 ${l.pos.toFixed(1)}mm  编码器 ${l.enc}`
    + (l.referenced ? '  已设零' : '  未设零')
    + (l.fault ? `  ⚠ ${l.fault_cn}` : '');
}

/* ---------------- 剧本 ---------------- */
const mmsg = $('mmsg');
document.querySelectorAll('[data-mission]').forEach(b => {
  b.onclick = async () => {
    mmsg.textContent = '启动中…';
    try {
      const r = await (await fetch('/mission?name=' + b.dataset.mission, { method: 'POST' })).json();
      mmsg.textContent = r.ok ? r.msg : ('启动失败：' + (r.msg || ''));
    } catch (e) { mmsg.textContent = '断连'; }
  };
});
$('mstop').onclick = async () => {
  try { await fetch('/mission/stop', { method: 'POST' }); mmsg.textContent = '已停止'; }
  catch (e) { mmsg.textContent = '断连'; }
};
$('mreload').onclick = async () => {
  try {
    const r = await (await fetch('/mission/reload', { method: 'POST' })).json();
    mmsg.textContent = r.ok ? ('已重新加载：' + (r.api || 'mission.py 编译通过'))
                            : ('加载失败：' + (r.error || r.api || ''));
  } catch (e) { mmsg.textContent = '断连'; }
};
$('qrclr').onclick = async () => {
  try {
    await fetch('/qr/clear', { method: 'POST' });
    mmsg.textContent = '二维码缓存已清除，可重新扫码';
  } catch (e) { mmsg.textContent = '断连'; }
};
$('bbdump').onclick = async () => {
  try {
    const r = await (await fetch('/blackbox/dump', { method: 'POST' })).json();
    mmsg.textContent = r.ok ? (`黑匣子已导出：logs/${r.file}（${r.count} 条）`) : '黑匣子暂无数据';
  } catch (e) { mmsg.textContent = '断连'; }
};
$('lfon').onclick = async () => {
  try {
    const r = await (await fetch('/lf/start', { method: 'POST' })).json();
    mmsg.textContent = r.ok
      ? (r.lf_recover ? '保护循迹已开启（脱线自动相机找线）' : '基础循迹已开启（下位机）')
      : ('开启失败：' + (r.msg || '未知错误'));
  } catch (e) { mmsg.textContent = '断连'; }
};
$('lfoff').onclick = async () => {
  try { await fetch('/lf/stop', { method: 'POST' }); mmsg.textContent = '循迹已停'; }
  catch (e) { mmsg.textContent = '断连'; }
};
if ($('lfrec')) {
  $('lfrec').onchange = async () => {
    lfRecUpdating = true;
    try {
      const on = $('lfrec').checked ? 1 : 0;
      const r = await (await fetch('/lf/recover?on=' + on, { method: 'POST' })).json();
      mmsg.textContent = r.ok
        ? (r.lf_recover ? '已开启：循迹脱线自动相机找线' : '已关闭：仅使用下位机循迹')
        : ('切换失败：' + (r.msg || '未知错误'));
    } catch (e) {
      mmsg.textContent = '断连';
    } finally {
      lfRecUpdating = false;
    }
  };
}

/* ---------------- 升降 ---------------- */
document.querySelectorAll('[data-lift]').forEach(b => {
  b.onclick = async () => {
    const act = b.dataset.lift;
    let url = '/lift?action=' + act;
    if (act === 'move') url += '&mm=' + (parseInt($('lmm').value, 10) || 0);
    try { await fetch(url, { method: 'POST' }); } catch (e) { }
  };
});
async function liftJog(pwm) {
  try { await fetch('/lift?action=jog&pwm=' + pwm, { method: 'POST' }); } catch (e) { }
}
$('ljog').oninput = () => { $('ljogv').textContent = $('ljog').value + '‰'; };
function bindHold(el, dir) {
  let t = 0;
  const start = e => {
    e.preventDefault();
    const pwm = dir * (parseInt($('ljog').value, 10) || 600);
    liftJog(pwm);
    t = setInterval(() => liftJog(pwm), 100);
  };
  const stop = () => { clearInterval(t); t = 0; liftJog(0); };
  el.addEventListener('pointerdown', start);
  el.addEventListener('pointerup', stop);
  el.addEventListener('pointerleave', stop);
  el.addEventListener('pointercancel', stop);
}
bindHold($('lup'), +1);
bindHold($('ldn'), -1);

/* ---------------- 录制（浏览器端，只有画面） ---------------- */
const recBtn = $('rec'), recMsg = $('recmsg');

// 摄像头画面预览开关：默认开；关闭时清掉 img.src 真正断开 /video 长连接，降低手机 CPU 与 Wi-Fi 负载
const camImg = $('cam'), camOffBox = $('camoff'), camOnEl = $('camon');
function setCamPreview(on) {
  if (!camImg) return;
  if (on) {
    if (camOffBox) camOffBox.style.display = 'none';
    camImg.style.display = 'block';
    camImg.src = '/video?r=' + Date.now();
  } else {
    if (recActive) recStop();
    camImg.removeAttribute('src');
    camImg.src = '';
    camImg.style.display = 'none';
    if (camOffBox) camOffBox.style.display = 'block';
  }
}
if (camOnEl) {
  camOnEl.onchange = () => setCamPreview(camOnEl.checked);
}

// 画环开关：只影响网页叠加，不影响检测和对准（服务端一个全局量）
const ringov = $('ringov');
if (ringov) {
  ringov.onchange = async () => {
    try { await fetch('/overlay?rings=' + (ringov.checked ? 1 : 0), {method: 'POST'}); }
    catch (e) {}
  };
}

// 陀螺仪转向开关：默认关（用编码器），勾选后服务端切到 gyro
const usegyro = $('usegyro');
if (usegyro) {
  usegyro.onchange = async () => {
    gyroUpdating = true;
    try {
      const resp = await fetch('/imu/gyro?on=' + (usegyro.checked ? 1 : 0), {method: 'POST'});
      if (resp.ok) {
        const d = await resp.json();
        usegyro.checked = Boolean(d.use_gyro);
      }
    } catch (e) {
    } finally {
      gyroUpdating = false;
    }
  };
}
let recActive = null, recChunks = [], recStartT = 0, recTimerId = 0, recRafId = 0;

function recPickType() {
  const cands = ['video/mp4;codecs=avc1.42E01E', 'video/mp4',
                 'video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'];
  for (const t of cands) { if (window.MediaRecorder && MediaRecorder.isTypeSupported(t)) return t; }
  return '';
}
function recStamp() {
  const d = new Date(), p = n => String(n).padStart(2, '0');
  return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
}
function recTick() {
  if (!recActive) return;
  recMsg.textContent = `录制中 ${((Date.now() - recStartT) / 1000).toFixed(1)}s（纯画面）`;
  recTimerId = setTimeout(recTick, 500);
}
function recStop() {
  if (!recActive) return;
  const r = recActive; recActive = null;
  clearTimeout(recTimerId);
  cancelAnimationFrame(recRafId); recRafId = 0;
  recBtn.textContent = '● 录制'; recBtn.classList.remove('on');
  recMsg.textContent = '保存中…';
  try { r.stop(); } catch (e) { recMsg.textContent = '停止失败：' + e; }
}
recBtn.onclick = () => {
  if (recActive) { recStop(); return; }
  if (!window.MediaRecorder) { recMsg.textContent = '这个浏览器不支持录制'; return; }
  const img = $('cam');
  const W = img.naturalWidth || img.width, H = img.naturalHeight || img.height;
  if (!W || !H) { recMsg.textContent = '还没有画面'; return; }
  const canvas = document.createElement('canvas');
  canvas.width = W; canvas.height = H;
  const ctx = canvas.getContext('2d');
  const draw = () => { try { ctx.drawImage(img, 0, 0, W, H); } catch (e) { } recRafId = requestAnimationFrame(draw); };
  draw();
  const type = recPickType();
  let rec;
  try {
    rec = new MediaRecorder(canvas.captureStream(25),
      { mimeType: type || undefined, videoBitsPerSecond: 4000000 });
  } catch (e) {
    cancelAnimationFrame(recRafId); recRafId = 0;
    recMsg.textContent = '录制启动失败：' + e; return;
  }
  const mime = rec.mimeType || type || 'video/webm';
  recChunks = [];
  rec.ondataavailable = e => { if (e.data && e.data.size) recChunks.push(e.data); };
  rec.onstop = () => {
    const blob = new Blob(recChunks, { type: mime });
    recChunks = [];
    const ext = mime.indexOf('mp4') >= 0 ? 'mp4' : 'webm';
    const name = 'robot_' + recStamp() + '.' + ext;
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = name;
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 10000);
    recMsg.textContent = `已保存到下载：${name}（${(blob.size / 1048576).toFixed(1)} MB）`;
    recMsg.className = 'muted ok';
  };
  rec.start(1000);
  recActive = rec; recStartT = Date.now();
  recBtn.textContent = '■ 停止录制'; recBtn.classList.add('on');
  recMsg.className = 'muted warn';
  recTick();
};

/* 初始模式 */
modeKnob();
</script>
</body></html>
"""


CALIB_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>标定</title>
<style>
 body{margin:0;padding:12px;background:#111;color:#ddd;font-family:system-ui,sans-serif;max-width:640px}
 h2{font-size:16px;color:#8fd18f;margin:16px 0 6px}
 .box{border:1px solid #333;border-radius:8px;padding:10px;margin-bottom:12px;background:#161616}
 .num{font-family:ui-monospace,monospace;font-size:20px;color:#4fc3f7;font-variant-numeric:tabular-nums}
 .row{display:flex;gap:8px;align-items:center;margin-top:8px;flex-wrap:wrap}
 input{background:#111;color:#ddd;border:1px solid #444;border-radius:6px;padding:8px;font-size:15px;width:110px}
 button{background:#222;color:#ddd;border:1px solid #444;border-radius:6px;padding:9px 14px;font-size:15px}
 button:active{background:#333}
 .hint{font-size:12px;color:#888;line-height:1.6}
 .ok{color:#4caf50}.warn{color:#e0a030}
</style></head><body>
<div class="box">
  <div>编码器实时值</div>
  <div class="num">L <span id="el">—</span>　R <span id="er">—</span></div>
  <div class="hint" id="lnk">未连接</div>
</div>

<h2>标定总览（这个页面上所有标定的当前状态）</h2>
<div class="box" id="ovBox"><div class="hint">读取中…</div></div>
<div class="hint" style="margin-top:-6px">"未标"不代表不能用，只代表用的是 <code>params.py</code> 里的默认值——
默认值是按模型/上一次实测推算的，换了轮子或改了相机支架就会偏。</div>

<h2>🎨 物料颜色标定（B 区，现采 HSV）</h2>
<div class="box">
  <div class="hint">把<b>绿 / 深蓝 / 浅蓝</b>物料放进画面中央虚线方框，点对应按钮。
  只统计框内 S≥70、V≥40 的像素，取 H/S/V 的 p2/p98 后自动留余量，
  写进 <code>host/color_calib.json</code>，<b>B 区卡片下一帧生效</b>（不用重启）。</div>
  <div style="position:relative;width:100%;max-width:420px;margin:10px auto 0">
    <img id="calCam" src="/video" alt="camera"
         style="width:100%;height:auto;display:block;border-radius:6px;background:#05070a">
    <!-- 中央框和 /calib/color 的 ROI 完全一致：left/top 30%，宽/高 40% -->
    <div style="position:absolute;left:30%;top:30%;width:40%;height:40%;
                border:2px dashed rgba(255,255,255,.8);border-radius:4px;
                background:rgba(79,195,247,.10);pointer-events:none"></div>
  </div>
  <div class="hint" id="calCamHint">相机画面加载中…（看不到画面时检查启动参数 --camera）</div>
  <div class="row">
    <button id="cal-g">绿色</button>
    <button id="cal-db">深蓝</button>
    <button id="cal-lb">浅蓝</button>
    <button id="cal-reset">恢复默认</button>
  </div>
  <div class="hint" id="colorOut" style="color:#4fc3f7;font-size:14px;margin-top:8px">—</div>
  <div class="hint" id="colorMsg"></div>
</div>

<h2>⓪ 相机标定（测距用，有 fx 就不用管下面这步）</h2>
<div class="box">
  <div class="hint">棋盘格标定给出像素焦距 <b>fx</b>，测距就是
  <b>Z = fx × 实物宽 / 像素宽</b>。和单点标定不同：换分辨率 fx 按比例缩放、
  换物料只改实物宽，都不用重标。</div>
  <div class="hint">标定在命令行跑一次（<b>不是点下面的按钮</b>）。它调的是
  <code>rm_cube_vision/tools/calib_board.py</code>，结果自动落到
  <code>host/calibration_result.npz</code>：<br>
  <code>python tools/calibrate_camera.py</code>　默认相机索引沿用启动器上次选的<br>
  <code>python tools/calibrate_camera.py --index 1</code>　指定相机<br>
  <code>python tools/calibrate_camera.py --images D:\\imgs</code>　用现成图片标定<br>
  标定完回这个页面点「重新读取」，上面的 fx 变了就是接上了（不用重启服务）。</div>
  <div class="num" id="camOut">—</div>
  <div class="hint" id="camHint"></div>
  <div class="hint">相机是<b>斜装</b>的，宽度公式算出来的是光轴斜距、不是地面距离（350mm 处只读 300），
  所以 B 区触发用的是下面的<b>地面标定</b>：把物料摆在 3 个距离各读一次底边行号，
  拟合出来的映射顺便把俯角、安装高度都吸收了。<br>
  <code>python tools/calib_floor.py</code>　三个距离默认 300/400/500mm</div>
  <div class="hint" id="floorOut">地面标定 —</div>
  <div class="row"><button id="camRe">重新读取</button></div>
</div>

<h2>① 标 TICKS_PER_METER（车自己直行）</h2>
<div class="box">
  <div class="hint">地面贴一条胶带做标记。点「前进」，<b>车自己走</b>（不用手推，打滑会算错），
  停下后用卷尺量<b>实际走了多少 mm</b>。</div>
  <div class="hint">影响：<b>走多远、转多少度</b>（原地左转的角度就是用它换算的）。
  换轮子、轮胎磨损明显、换了场地地面材质，都要重标。</div>
  <div class="hint" id="tpmNow"></div>
  <div class="row">
    <button id="go1">前进 2 秒</button>
    <button id="m0">记起点</button>
    <button id="m1">记终点</button>
  </div>
  <div class="row">实际走了 <input id="dist" type="number" value="400" step="5"> mm</div>
  <div class="num" id="tpmOut">—</div>
  <div class="hint" id="tpmHint"></div>
</div>

<h2>② 标 WHEEL_BASE（车自己转一圈）</h2>
<div class="box">
  <div class="hint">在车头正对的地面贴一条胶带。点「转一圈」，车自己转完停下，
  再点「记终点」。<b>看车头最后偏了多少</b>，填进去。</div>
  <div class="hint">影响：<b>原地转角</b>（转 90° 准不准）和推块圆弧的角度。
  改了轮距、换了底盘结构才需要重标。</div>
  <div class="hint" id="wbNow"></div>
  <div class="row">
    <button id="go2">原地转一圈</button>
    <button id="r0">记起点</button>
    <button id="r1">记终点</button>
  </div>
  <div class="row">实际转了 <input id="deg" type="number" value="360" step="1"> 度</div>
  <div class="num" id="wbOut">—</div>
  <div class="hint" id="wbHint"></div>
</div>

<h2>③ 标升降 counts_per_mm</h2>
<div class="box">
  <div class="hint">点动走一段（<b>不需要先标定</b>，点动是直接给占空比的），
  停下后用尺子量载物台实际升了多少 mm。</div>
  <div class="hint">影响：<b>升降抬到某个高度的准头</b>（铲物料抬 40mm、放下降到 0）。
  换丝杆、换升降电机后重标。</div>
  <div class="hint" id="liftNow"></div>
  <div class="hint" id="lst">升降 —</div>
  <div class="row">
    <button id="ljup">↑ 点动上升</button>
    <button id="ljdn">↓ 点动下降</button>
    <button id="ljstop">停</button>
  </div>
  <div class="row">
    占空比 <input id="lduty" type="number" value="600" step="50" min="100" max="1000"> ‰
  </div>
  <div class="row">
    <button id="l0">记起点</button>
    <button id="l1">记终点</button>
    <input id="lmm" type="number" value="30" step="1"> mm
  </div>
  <div class="num" id="cpmOut">—</div>
  <div class="hint" id="cpmHint"></div>
  <div class="row">
    行程上限 <input id="lmaxmm" type="number" value="70" step="1" min="10" max="100"> mm
    <button id="lapply">下发标定并设零</button>
  </div>
  <div class="hint" id="lapplyMsg"></div>
</div>

<h2>④ 保存</h2>
<div class="box">
  <div class="hint">写到 host/params.json，下次启动自动生效。</div>
  <div class="row"><button id="save">保存到 params.json</button><button id="halt">停车</button></div>
  <div class="hint" id="saveMsg"></div>
</div>

<script>
let cur={el:0,er:0}, m0=null, m1=null, r0=null, r1=null;
const $=id=>document.getElementById(id);
const TPM0=__TPM__, WB0=__WB__;

// ---- 标定总览 ---------------------------------------------------------
async function loadOverview(){
  try{
    const r = await (await fetch('/calib/overview')).json();
    const items = r.items || [];
    const val = it => Array.isArray(it.value)
        ? (it.value.join('~') + (it.unit ? (' ' + it.unit) : ''))
        : (it.value === null || it.value === undefined
            ? '—' : it.value + (it.unit ? (' ' + it.unit) : ''));
    $('ovBox').innerHTML = items.map(it=>{
      const mark = it.calibrated
        ? '<span class="ok">&#10004; 已标</span>' : '<span class="warn">&#9888; 未标</span>';
      return '<div style="margin:8px 0;padding-bottom:6px;border-bottom:1px solid #262626">'
        + mark + ' <b>' + it.key + '</b> = <span class="num" style="font-size:16px">' + val(it) + '</span>'
        + (it.source ? ' <span class="hint">' + it.source + '</span>' : '')
        + '<div class="hint">' + it.what + '　·　什么时候重标：' + it.when + '</div></div>';
    }).join('')
      + (r.undistort
          ? '<div class="hint ok">已开启去畸变：画面先拉直再检测（四角圆环/tag 才认得准）</div>'
          : '<div class="hint warn">未去畸变：四角畸变会让圆环被拉成椭圆、tag 角点变弯；标定完会自动开启</div>');
    const by = {};
    items.forEach(it => by[it.key] = it);
    if (by['TICKS_PER_METER']) $('tpmNow').textContent =
      '当前：TICKS_PER_METER = ' + by['TICKS_PER_METER'].value
      + '（' + by['TICKS_PER_METER'].source + '）';
    if (by['WHEEL_BASE']) $('wbNow').textContent =
      '当前：WHEEL_BASE = ' + by['WHEEL_BASE'].value + ' m（' + by['WHEEL_BASE'].source + '）';
    if (by['LIFT_COUNTS_PER_MM']) $('liftNow').textContent =
      '当前：' + by['LIFT_COUNTS_PER_MM'].value + ' counts/mm，行程上限 '
      + r.lift_max + ' mm（' + by['LIFT_COUNTS_PER_MM'].source + '）';
  }catch(e){ $('ovBox').innerHTML = '<div class="hint">读取失败：' + e + '</div>'; }
}
loadOverview();

async function tick(){
  try{
    const r=await (await fetch('/enc')).json();
    cur={el:r.enc_l,er:r.enc_r};
    $('el').textContent=r.enc_l; $('er').textContent=r.enc_r;
    $('lnk').textContent = r.online ? '在线' : '离线（等遥测）';
    $('lnk').className = r.online ? 'ok' : 'warn';
  }catch(e){ $('lnk').textContent='断连'; }
}
setInterval(tick,100); tick();

// 相机标定状态：进页面读一次，标定完点「重新读取」（服务端只 stat 文件，不用重启）
async function camStatus(){
  try{
    const r=await (await fetch('/calib/status')).json();
    // 颜色标定卡片：有相机就提示把物料放框里，没有就提示怎么开
    const hasCam = r.camera !== false;
    const calCam = $('calCam'), calHint = $('calCamHint');
    // 画面始终显示：没相机时 /video 给的是 "no camera" 占位图，
    // 下面再用文字说明怎么开相机；不把 <img> 藏掉，免得相机刚启动
    // 还没出第一帧时页面看起来像坏了。
    if(calCam) calCam.style.display = 'block';
    if(calHint){
      calHint.textContent = hasCam
        ? '把物料放进中央虚线框再点颜色按钮（框和采样 ROI 一致）'
        : '没有相机画面：启动时加 --camera 0 / uvc，或检查摄像头连接';
      calHint.className = hasCam ? 'hint' : 'hint warn';
    }
    if(r.ok){
      $('camOut').textContent='fx '+r.fx.toFixed(0)+'　'+r.width+'x'+r.height;
      let hint='重投影误差 '+(r.mean_error===null?'?':r.mean_error.toFixed(2))+' px　'
        +'文件 '+r.file.split(/[\\/]/).pop()+'　'+r.mtime;
      const b=r.floor_band;
      if(b) hint+='　地面可见 '+(b[1]===null?('>'+b[0]):(b[0]+'~'+b[1]))+'mm';
      $('camHint').textContent=hint;
    }else{
      $('camOut').textContent='未标定';
      $('camHint').textContent=r.error||'没有标定文件';
    }
    const f=r.floor||{};
    $('floorOut').textContent = f.ok
      ? '地面标定 '+f.points+' 点，残差 '+f.rms_mm+'mm，'+f.updated
      : '地面标定：'+(f.error||'未做（宽度公式会虚高/偏低 15%+）');
  }catch(e){ $('camHint').textContent='读取失败（服务端没起来？）'; }
}
$('camRe').onclick=()=>{ camStatus(); loadOverview(); };
camStatus();

async function move(v,w,ms){
  await fetch('/calib/move?v='+v+'&w='+w+'&ms='+ms,{method:'POST'});
}
$('halt').onclick=()=>move(0,0,0);
$('go1').onclick=()=>move(0.20,0,2000);       // 2 秒 × 0.2m/s ≈ 400mm
$('go2').onclick=()=>move(0,1.0,6300);        // 1.0 rad/s × 6.3s ≈ 一圈

$('m0').onclick=()=>{ m0={...cur}; $('tpmHint').textContent='起点已记，点「前进」让车走'; };
$('m1').onclick=()=>{
  m1={...cur};
  if(!m0){ $('tpmHint').textContent='先记起点'; return; }
  const cnt=(Math.abs(m1.el-m0.el)+Math.abs(m1.er-m0.er))/2;
  const mm=parseFloat($('dist').value)||400;
  const tpm=cnt/(mm/1000);
  $('tpmOut').textContent='TICKS_PER_METER = '+tpm.toFixed(0);
  $('tpmHint').textContent='编码器走了 '+cnt.toFixed(0)+'（左右平均），实际 '+mm+'mm';
  window._tpm=tpm;
};

$('r0').onclick=()=>{ r0={...cur}; $('wbHint').textContent='起点已记，点「转一圈」'; };
$('r1').onclick=()=>{
  r1={...cur};
  if(!r0){ $('wbHint').textContent='先记起点'; return; }
  const dr=r1.er-r0.er, dl=r1.el-r0.el;
  const tpm=window._tpm||TPM0;
  const deg=parseFloat($('deg').value)||360;
  const rad=deg*Math.PI/180;
  // 原地转 θ：左右轮反向各走 (WB/2)·θ 米，编码器差 |dr-dl| = WB·θ·TPM
  //   ⇒ WB = |dr-dl| / (TPM · θ)
  // 旧公式先把差除以 2 再除 θ，算出来正好是 WB/2，表现就是 turn_left /
  // push_arc 填 180° 只转 90°（角度全变成实际值的 2 倍）。
  const wb=Math.abs(dr-dl)/(tpm*rad);
  $('wbOut').textContent='WHEEL_BASE = '+wb.toFixed(4)+' m';
  $('wbHint').textContent='差速 '+Math.abs(dr-dl).toFixed(0)+' 计数，每轮走 '
    +(Math.abs(dr-dl)/2/tpm).toFixed(3)+'m，实转 '+deg+'° ⇒ WB='+wb.toFixed(3)+'m';
  window._wb=wb;
};

$('save').onclick=async()=>{
  const q=new URLSearchParams();
  if(window._tpm) q.set('tpm', window._tpm.toFixed(1));
  if(window._wb) q.set('wb', window._wb.toFixed(4));
  if(![...q].length){ $('saveMsg').textContent='还没有可保存的值'; return; }
  const r=await (await fetch('/calib/save?'+q,{method:'POST'})).json();
  $('saveMsg').textContent = r.ok ? ('已写入 '+r.path) : ('失败：'+r.msg);
  $('saveMsg').className = r.ok ? 'ok' : 'warn';
};

// ---- 升降标定 ----------------------------------------------------------
let l0enc=null, ljTimer=null;

function liftText(l){
  if(!l){ return '升降 —'; }
  return '升降 '+l.state_cn+'  位置 '+l.pos.toFixed(1)+'mm  编码器 '+l.enc
       + (l.referenced?'  已设零':'  未设零')
       + (l.fault ? ('  ⚠ '+l.fault_cn) : '');
}
async function liftTick(){
  try{
    const s=await (await fetch('/state')).json();
    if(s.lift){ $('lst').textContent=liftText(s.lift); window._lenc=s.lift.enc; }
  }catch(e){}
}
setInterval(liftTick,300); liftTick();

async function jog(pwm){ await fetch('/lift?action=jog&pwm='+pwm,{method:'POST'}); }
function hold(btn,sign){
  const start=()=>{ if(ljTimer) return;
    const duty=parseInt($('lduty').value,10)||600;
    jog(sign*duty); ljTimer=setInterval(()=>jog(sign*duty),100); };
  const stop=()=>{ if(ljTimer){ clearInterval(ljTimer); ljTimer=null; } jog(0); };
  btn.addEventListener('pointerdown',e=>{e.preventDefault();start();});
  ['pointerup','pointercancel','pointerleave'].forEach(k=>btn.addEventListener(k,stop));
}
hold($('ljup'),+1); hold($('ljdn'),-1);
$('ljstop').onclick=()=>{ if(ljTimer){clearInterval(ljTimer);ljTimer=null;} jog(0); };

$('l0').onclick=()=>{ l0enc=window._lenc; $('cpmHint').textContent='起点编码器 '+l0enc; };
$('l1').onclick=()=>{
  const e1=window._lenc, mm=parseFloat($('lmm').value)||30;
  if(l0enc===null){ $('cpmHint').textContent='先记起点'; return; }
  const d=Math.abs(e1-l0enc);
  if(!d){ $('cpmHint').textContent='编码器没动，检查点动和接线'; return; }
  const cpm=d/mm;
  $('cpmOut').textContent='COUNTS_PER_MM = '+cpm.toFixed(2);
  $('cpmHint').textContent='编码器走了 '+d+'，实际 '+mm+'mm';
  window._cpm=cpm;
};
$('lapply').onclick=async()=>{
  const cpm=window._cpm;
  const mx=parseFloat($('lmaxmm').value)||70;
  if(!cpm){ $('lapplyMsg').textContent='先量出 counts_per_mm'; return; }
  const post = async url => await (await fetch(url,{method:'POST'})).json();
  // 固件要求先 config 再 zero；失败时把原因和固件状态都写出来，别只显示"未标定"
  const r1 = await post('/lift?action=config&cpm='+cpm.toFixed(2)+'&max='+mx);
  if(!r1.ok){
    $('lapplyMsg').textContent='下发标定失败：'+(r1.msg||'');
    $('lapplyMsg').className='warn';
    return;
  }
  await new Promise(r=>setTimeout(r,400));
  const r2 = await post('/lift?action=zero');
  await post('/calib/save?cpm='+cpm.toFixed(2)+'&liftmax='+mx);
  const L = (r2 && r2.lift) || (r1 && r1.lift) || {};
  $('lapplyMsg').textContent = (r2.ok ? '已下发并存盘：' : '标零失败：')
    + cpm.toFixed(2) + ' counts/mm，行程 ' + mx + 'mm'
    + '；固件：' + (L.state_cn || '?')
    + '，参数' + (L.configured ? '已配置' : '未配置')
    + '，零点' + (L.referenced ? '已标' : '未标')
    + (L.result_cn && L.result_cn !== '接受' ? '，上一条指令被拒：' + L.result_cn : '');
  $('lapplyMsg').className = r2.ok ? 'ok' : 'warn';
};

// ---- 物料颜色标定（写 color_calib.json，B 区下一帧生效） -----------------
const COLOR_CN = {green:'绿色', darkblue:'深蓝', lightblue:'浅蓝'};

async function calColor(name){
  const out=$('colorOut'), msg=$('colorMsg');
  out.textContent='采集中…'; msg.textContent=''; msg.className='hint';
  try{
    const r=await (await fetch('/calib/color?name='+encodeURIComponent(name))).json();
    if(!r.ok){
      out.textContent='—';
      msg.textContent=r.msg||'采样失败';
      msg.className='hint warn';
      return;
    }
    const lo=r.lower||[], hi=r.upper||[], med=r.median||[];
    out.textContent=(COLOR_CN[name]||name)+'  H '+lo[0]+'~'+hi[0]
      +'　S '+lo[1]+'~'+hi[1]+'　V '+lo[2]+'~'+hi[2];
    msg.textContent='已保存，B 区卡片下一帧生效（中位 H/S/V = '+med.join('/')
      +'，像素 '+r.pixels+'）';
    msg.className='hint ok';
  }catch(e){
    out.textContent='—';
    msg.textContent='请求失败：'+e;
    msg.className='hint warn';
  }
}
$('cal-g').onclick=()=>calColor('green');
$('cal-db').onclick=()=>calColor('darkblue');
$('cal-lb').onclick=()=>calColor('lightblue');

$('cal-reset').onclick=async()=>{
  const out=$('colorOut'), msg=$('colorMsg');
  try{
    const r=await (await fetch('/calib/color/reset')).json();
    out.textContent='—';
    msg.textContent=r.ok?'已恢复默认 HSV 范围（已删 color_calib.json）':('恢复失败：'+(r.msg||''));
    msg.className='hint '+(r.ok?'ok':'warn');
  }catch(e){
    msg.textContent='请求失败：'+e;
    msg.className='hint warn';
  }
};

const calCam=$('calCam');
if(calCam) calCam.addEventListener('error',()=>{
  const h=$('calCamHint');
  if(h){ h.textContent='相机画面断了（检查 --camera / 摄像头连接）'; h.className='hint warn'; }
  window.setTimeout(()=>{ calCam.src='/video?r='+Date.now(); },2000);
});
</script></body></html>
"""


DEMO_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>中期考核 · 实时检测</title>
<style>
:root{
  --bg:#0e1114; --panel:#161b20; --panel2:#1b2128; --line:#2a323a;
  --text:#dfe6ee; --muted:#8a97a3; --accent:#3f9bfa;
  --ok:#3ddc84; --warn:#f0b429; --bad:#ff5c52; --radius:14px;
}
*{box-sizing:border-box}
html,body{margin:0;min-height:100%}
body{background:var(--bg);color:var(--text);
  font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
  padding:10px;max-width:1500px;margin:0 auto;padding-bottom:24px;
  display:flex;flex-direction:column;gap:10px}
header{display:flex;align-items:center;gap:8px;flex-wrap:wrap;
  background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
  padding:10px 14px;position:sticky;top:0;z-index:20}
header .t{font-size:16px;font-weight:700;letter-spacing:.5px}
header .sp{flex:1}
.pill{font-size:12px;padding:3px 9px;border-radius:999px;background:var(--panel2);
  color:var(--muted);border:1px solid var(--line);white-space:nowrap;
  font-variant-numeric:tabular-nums}
a.pill{text-decoration:none;cursor:pointer;font-size:13px;padding:5px 12px}
a.pill:hover{color:var(--text);border-color:#3b4753}
/* 严格检测开关：放在头部，评委一眼能看到现在用的是哪套规则 */
.switch{display:inline-flex;align-items:center;gap:7px;font-size:13px;
  color:var(--muted);background:var(--panel2);border:1px solid var(--line);
  border-radius:999px;padding:4px 11px;cursor:pointer;user-select:none;
  white-space:nowrap}
.switch input{width:15px;height:15px;margin:0;accent-color:var(--accent);
  cursor:pointer}
.switch.on{color:var(--text);border-color:#3b5a7a;background:#152433}
/* 检测开关条：视频下面一条，六项 + 全开/全关；关掉的项页面显示「未启用」 */
.detectbar{display:flex;align-items:center;gap:7px;flex-wrap:wrap;margin-top:8px;
  padding:7px 9px;background:var(--panel2);border:1px solid var(--line);
  border-radius:10px}
.detectbar .dt-title{font-size:12px;color:var(--muted);font-weight:650;
  margin-right:2px}
.detectbar .switch{padding:2px 8px;font-size:12px;gap:5px}
.detectbar .switch input{width:13px;height:13px}
.detectbar .dt-sp{flex:1}
.dt-btn{font:inherit;font-size:12px;color:var(--text);background:var(--panel);
  border:1px solid var(--line);border-radius:999px;padding:3px 10px;
  cursor:pointer;white-space:nowrap}
.dt-btn:hover{color:var(--text);border-color:#3b4753}
.pill.ok{color:#b9f5cf;border-color:#2c5b3c;background:#15261c}
.pill.bad{color:#ffc9c4;border-color:#5e2a26;background:#2a1716}
main{display:grid;gap:10px;grid-template-columns:1fr;align-items:start}
@media(min-width:980px){main{grid-template-columns:minmax(0,1.05fr) minmax(0,1fr)}}
.card{background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
  padding:12px;min-width:0}
/* 宽屏时视频跟着滚动停在顶部，评委看下面卡片时画面一直在 */
@media(min-width:980px){.card.video{position:sticky;top:74px}}
#cam{width:100%;aspect-ratio:16/9;object-fit:contain;background:#05070a;
  border-radius:10px;display:block}
/* 车道线画布：盖在视频上，只画画、不吃鼠标事件 */
.cambox{position:relative;line-height:0;border-radius:10px;overflow:hidden}
#lane-canvas{position:absolute;left:0;top:0;width:100%;height:100%;
  pointer-events:none}
.statusbar{display:flex;gap:16px;flex-wrap:wrap;align-items:baseline;margin-top:10px;
  font-size:13px;color:var(--muted)}
.statusbar b{color:var(--text);font-variant-numeric:tabular-nums;font-size:15px;
  font-weight:600}
.statusbar .err b{color:var(--warn);font-size:12px;font-weight:500;word-break:break-all}
.vismeta{margin-top:6px;font-size:12px;color:var(--muted);line-height:1.7;
  font-variant-numeric:tabular-nums}
.foot{margin-top:6px;font-size:12px;color:#5f6b76;font-variant-numeric:tabular-nums}
.grid{display:grid;grid-template-columns:1fr;gap:10px}
@media(min-width:820px){.grid{grid-template-columns:1fr 1fr}}
.grid > .wide{grid-column:1/-1}
.cardhead{display:flex;align-items:center;gap:8px;margin-bottom:8px;flex-wrap:wrap}
.cardhead h2{margin:0;font-size:13px;font-weight:650;letter-spacing:.4px}
.cardhead .score{font-size:11px;color:var(--muted);border:1px solid var(--line);
  border-radius:999px;padding:1px 7px}
.cardhead .sp{flex:1}
.badge{font-size:13px;font-weight:700;padding:4px 12px;border-radius:999px;
  border:1px solid var(--line);background:var(--panel2);color:var(--muted);
  white-space:nowrap;font-variant-numeric:tabular-nums}
.badge.ok{background:#153a25;border-color:#2f7a4c;color:#8cf2b4}
.badge.warn{background:#2f2713;border-color:#7a6320;color:#ffe1a3}
.badge.bad{background:#331a18;border-color:#7a3730;color:#ffc9c4}
.badge.idle{background:#1b2128;border-color:var(--line);color:var(--muted)}
.kv{display:flex;align-items:baseline;gap:8px;margin-top:7px;font-size:13px;color:var(--muted)}
.kv .k{flex:0 0 auto;min-width:72px}
.kv .v{margin-left:auto;color:var(--text);font-variant-numeric:tabular-nums;
  font-size:17px;font-weight:650;text-align:right}
.kv .v.small{font-size:13px;font-weight:500}
.kv .v.bad{color:var(--bad)}
.mono{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}
.rowline{display:grid;grid-template-columns:1fr 1fr;gap:4px 16px}
@media(max-width:520px){.rowline{grid-template-columns:1fr}}
.chips{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
.chip{flex:1 1 92px;min-width:92px;border:1px solid var(--line);border-radius:10px;
  padding:8px 10px;background:var(--panel2)}
.chip .cname{font-size:12px;color:var(--muted);display:flex;align-items:center;gap:6px}
.chip .dot{width:10px;height:10px;border-radius:50%;background:#3a444e;display:inline-block}
.chip.green .dot{background:#22c55e}
.chip.darkblue .dot{background:#1d4ed8}
.chip.lightblue .dot{background:#7dd3fc}
.chip .cstate{font-size:13px;font-weight:650;margin-top:4px;color:var(--muted)}
.chip.on{border-color:#2f7a4c}
.chip.on .cstate{color:#8cf2b4}
.chip .cnum{font-size:11px;color:var(--muted);margin-top:2px;
  font-variant-numeric:tabular-nums}
.bar{height:6px;border-radius:999px;background:#0b0f13;border:1px solid var(--line);
  overflow:hidden;margin-top:8px}
.bar > i{display:block;height:100%;width:0;background:var(--warn);
  transition:width .18s linear}
.bar.done > i{background:var(--ok)}
.timer{font-size:12px;color:var(--muted);font-variant-numeric:tabular-nums;margin-top:6px}
table{width:100%;border-collapse:collapse;margin-top:4px;font-size:13px}
th,td{text-align:right;padding:6px 4px;border-bottom:1px solid var(--line);
  font-variant-numeric:tabular-nums}
th{font-size:11px;font-weight:600;color:var(--muted);letter-spacing:.3px}
th:first-child,td:first-child{text-align:left}
td.big{font-size:15px;font-weight:600}
td.miss{color:#6b7783}
</style></head>
<body>
<header>
  <span class="t">算法组中期考核 · 实时检测</span>
  <span id="clock" class="pill">—</span>
  <span class="sp"></span>
  <label class="switch on" id="camon-wrap"
         title="关闭后真正断开 /video 视频推流，大幅降低手机 CPU 负载，不影响检测数据">
    <input type="checkbox" id="camon" checked>视频预览
  </label>
  <label class="switch on" id="strict-wrap"
         title="严格检测：只显示能凑齐 1/2/3、证据够硬的圆环，以及宽度/置信度合格的双边线；切换不影响剧本">
    <input type="checkbox" id="strict" checked>严格检测
  </label>
  <span id="net" class="pill bad">离线</span>
  <a class="pill" href="/">← 返回遥控</a>
</header>

<main>
  <section class="card video">
    <div class="cambox" id="cambox">
      <img id="cam" src="/video" alt="camera">
      <canvas id="lane-canvas"></canvas>
    </div>
    <div id="camoff-bar" style="display:none;padding:24px 12px;text-align:center;color:var(--mut);font-size:13px;background:#0a0d12">
      视频预览已关闭（已断开 /video 推流以降低手机负载，下方检测数据仍实时更新）
    </div>
    <div class="detectbar" id="detect-bar">
      <span class="dt-title">检测开关</span>
      <label class="switch on" id="det-qr-wrap"
             title="二维码只在启动区扫一次，拿到就不再扫">
        <input type="checkbox" id="det-qr" checked>二维码 QR
      </label>
      <label class="switch" id="det-line-wrap"
             title="视觉循迹线；A~C 区靠下位机红外，一般不用开">
        <input type="checkbox" id="det-line">循迹 line
      </label>
      <label class="switch" id="det-tags-wrap" title="AprilTag 路标">
        <input type="checkbox" id="det-tags">Tag
      </label>
      <label class="switch" id="det-blocks-wrap" title="B 区三色物料">
        <input type="checkbox" id="det-blocks">B 物料
      </label>
      <label class="switch" id="det-rings-wrap" title="C 区圆环">
        <input type="checkbox" id="det-rings">C 圆环
      </label>
      <label class="switch" id="det-lanes-wrap" title="D 区双边车道线">
        <input type="checkbox" id="det-lanes">D 双边
      </label>
      <span class="dt-sp"></span>
      <button type="button" class="dt-btn" id="qr-clear">清二维码</button>
      <button type="button" class="dt-btn" id="det-all">全开</button>
      <button type="button" class="dt-btn" id="det-none">全关</button>
    </div>
    <div class="statusbar">
      <span>模式 <b id="st-mode">—</b></span>
      <span>视觉年龄 <b id="st-age">—</b></span>
      <span class="err">最后错误 <b id="st-err">无</b></span>
    </div>
    <div class="vismeta" id="vismeta">等待视觉数据…</div>
    <div class="foot" id="extra"></div>
  </section>

  <div class="grid">
    <section class="card">
      <div class="cardhead">
        <h2>① 启动区二维码</h2><span class="score">5 分</span>
        <span class="sp"></span><span id="qr-badge" class="badge idle">等待</span>
      </div>
      <div class="kv"><span class="k">原始字符串</span>
        <span class="v small mono" id="qr-raw">—</span></div>
      <div class="kv"><span class="k">解析颜色</span>
        <span class="v small" id="qr-colors">—</span></div>
      <div class="kv"><span class="k">放置圆环</span>
        <span class="v small mono" id="qr-rings">—</span></div>
      <div class="timer">连续稳定 <b id="qr-timer">0.0 / 5.0 s</b></div>
      <div class="bar" id="qr-bar"><i></i></div>
    </section>

    <section class="card">
      <div class="cardhead">
        <h2>② D 区双边车道线</h2><span class="score">5 分</span>
        <span class="sp"></span><span id="lane-badge" class="badge bad">未检测</span>
      </div>
      <div class="rowline">
        <div class="kv"><span class="k">左线</span><span class="v" id="lane-left">—</span></div>
        <div class="kv"><span class="k">右线</span><span class="v" id="lane-right">—</span></div>
        <div class="kv"><span class="k">中心</span><span class="v" id="lane-center">—</span></div>
        <div class="kv"><span class="k">宽度</span><span class="v" id="lane-width">—</span></div>
        <div class="kv"><span class="k">置信度</span><span class="v" id="lane-conf">—</span></div>
        <div class="kv"><span class="k">行数</span><span class="v" id="lane-rows">—</span></div>
      </div>
      <div class="timer">连续稳定 <b id="lane-timer">0.0 / 1.0 s</b></div>
      <div class="bar" id="lane-bar"><i></i></div>
    </section>

    <section class="card wide">
      <div class="cardhead">
        <h2>③ B 区三色物料</h2><span class="score">10 分</span>
        <span class="sp"></span><span id="blk-badge" class="badge idle">0 / 3 种</span>
      </div>
      <div class="chips">
        <div class="chip green" data-color="green">
          <div class="cname"><i class="dot"></i>绿色</div>
          <div class="cstate">未看到</div><div class="cnum">数量 0 · offset —</div>
        </div>
        <div class="chip darkblue" data-color="darkblue">
          <div class="cname"><i class="dot"></i>深蓝色</div>
          <div class="cstate">未看到</div><div class="cnum">数量 0 · offset —</div>
        </div>
        <div class="chip lightblue" data-color="lightblue">
          <div class="cname"><i class="dot"></i>浅蓝色</div>
          <div class="cstate">未看到</div><div class="cnum">数量 0 · offset —</div>
        </div>
      </div>
      <div class="timer">三种齐全 <b id="blk-timer">0.0 / 1.0 s</b></div>
      <div class="bar" id="blk-bar"><i></i></div>
    </section>

    <section class="card wide">
      <div class="cardhead">
        <h2>④ C 区数字与圆心</h2><span class="score">15 分</span>
        <span class="sp"></span><span id="ring-badge" class="badge idle">0 / 3</span>
      </div>
      <table>
        <thead><tr><th>编号</th><th>cx</th><th>cy</th><th>radius</th><th>dist</th></tr></thead>
        <tbody id="ring-rows">
          <tr><td class="miss">#1 · 缺失</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>
          <tr><td class="miss">#2 · 缺失</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>
          <tr><td class="miss">#3 · 缺失</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>
        </tbody>
      </table>
      <div class="timer">三个数字稳定 <b id="ring-timer">0.0 / 1.0 s</b></div>
      <div class="bar" id="ring-bar"><i></i></div>
    </section>

    <section class="card wide">
      <div class="cardhead">
        <h2>⑤ 串口通讯</h2><span class="score">上限 15 分</span>
        <span class="sp"></span><span id="ser-badge" class="badge bad">离线</span>
      </div>
      <div class="rowline">
        <div class="kv"><span class="k">在线</span><span class="v small" id="ser-online">离线</span></div>
        <div class="kv"><span class="k">模式</span><span class="v small" id="ser-mode">—</span></div>
        <div class="kv"><span class="k">TX sent</span><span class="v" id="ser-sent">0</span></div>
        <div class="kv"><span class="k">RX frames</span><span class="v" id="ser-frames">0</span></div>
        <div class="kv"><span class="k">CRC errors</span><span class="v" id="ser-crc">0</span></div>
        <div class="kv"><span class="k">enc_l / enc_r</span><span class="v" id="ser-enc">0 / 0</span></div>
        <div class="kv"><span class="k">v_l / v_r</span><span class="v" id="ser-v">0.0 / 0.0</span></div>
        <div class="kv"><span class="k">tick</span><span class="v small" id="ser-tick">0 ms</span></div>
      </div>
      <div class="timer">RX 持续增长 <b id="ser-timer">0.0 / 1.0 s</b></div>
      <div class="bar" id="ser-bar"><i></i></div>
    </section>
  </div>
</main>

<script>
"use strict";
var MODE_CN = {0: "待机", 1: "循迹", 2: "手动", 3: "急停"};
var COLOR_CN = {green: "绿色", darkblue: "深蓝色", lightblue: "浅蓝色"};
var COLOR_ORDER = ["green", "darkblue", "lightblue"];
var QR_NEED = 5.0;
var HOLD_NEED = 1.0;
var POLL_MS = 200;

function $(id) { return document.getElementById(id); }
function clampNum(v, lo, hi) { return Math.min(hi, Math.max(lo, v)); }

function num(v, dflt) {
  if (v === null || v === undefined || v === "" || typeof v === "boolean") {
    return dflt === undefined ? 0 : dflt;
  }
  var x = Number(v);
  return isFinite(x) ? x : (dflt === undefined ? 0 : dflt);
}

function fixed(v, n) {
  if (v === null || v === undefined || v === "" || typeof v === "boolean") return "—";
  var x = Number(v);
  return isFinite(x) ? x.toFixed(n === undefined ? 2 : n) : "—";
}

function setText(id, text) {
  var el = $(id);
  if (el) el.textContent = text;
}

function setBadge(id, text, kind) {
  var el = $(id);
  if (!el) return;
  el.textContent = text;
  el.className = "badge " + kind;
}

function setBar(id, frac, done) {
  var el = $(id);
  if (!el) return;
  var fill = el.firstElementChild;
  if (fill) fill.style.width = (clampNum(frac, 0, 1) * 100).toFixed(1) + "%";
  el.classList.toggle("done", !!done);
}

function parseQr(text) {
  var m = /^(\d{3})\+(\d{3})$/.exec(String(text || "").trim());
  if (!m) return null;
  var cmap = {"1": "green", "2": "darkblue", "3": "lightblue"};
  var colors = m[1].split("").map(function (c) { return cmap[c]; });
  if (colors.some(function (c) { return !c; })) return null;
  // 放置环号：和后端 vision.qr.RING_ORDER = "reversed" 保持一致
  var rings = m[2].split("").map(function (c) { return parseInt(c, 10); }).reverse();
  return {colors: colors, rings: rings};
}

var T = {
  qr: {sec: 0, key: ""},
  lane: {sec: 0},
  blocks: {sec: 0},
  rings: {sec: 0},
  serial: {sec: 0, lastFrames: -1}
};
var lastTs = performance.now();
var lastLanes = null;
var lastLaneReady = true;
var lastFrameW = 0;
var lastFrameH = 0;

// 严格检测开关：默认开，初始化/轮询时以 /demo/data 的 strict 字段为准。
// 只影响本页显示和视频标注，后端的剧本数据不受影响。
var strictMode = true;
var strictEl = null;
var strictWrap = null;

function setStrict(on) {
  strictMode = !!on;
  if (strictEl) strictEl.checked = strictMode;
  if (strictWrap) strictWrap.classList.toggle("on", strictMode);
}

// 检测开关：初始状态从 /demo/data 的 detect 读，切换时先改后端再立刻 pollOnce。
// 关掉的项视觉线程根本不跑，结果一定是空的，页面不能显示成「未检测」。
var DET_FEATURES = ["line", "tags", "qr", "blocks", "rings", "lanes"];
var detectCfg = {line: false, tags: false, qr: true,
                 blocks: false, rings: false, lanes: false};

function setDetect(cfg) {
  DET_FEATURES.forEach(function (f) {
    var on = !!(cfg && cfg[f]);
    detectCfg[f] = on;
    var el = $("det-" + f);
    if (el) el.checked = on;
    var wrap = $("det-" + f + "-wrap");
    if (wrap) wrap.classList.toggle("on", on);
  });
}

async function onDetectChange(feature) {
  var el = $("det-" + feature);
  var on = !!(el && el.checked);
  detectCfg[feature] = on;
  var wrap = $("det-" + feature + "-wrap");
  if (wrap) wrap.classList.toggle("on", on);
  try {
    await fetch("/demo/detect?" + feature + "=" + (on ? "1" : "0"),
                {cache: "no-store"});
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
  try {
    await pollOnce();
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
}

async function onDetectAll(on) {
  var want = {};
  DET_FEATURES.forEach(function (f) { want[f] = on; });
  setDetect(want);                       // 先乐观更新，后端失败下一轮会纠正
  var q = DET_FEATURES.map(function (f) {
    return f + "=" + (on ? "1" : "0");
  }).join("&");
  try {
    await fetch("/demo/detect?" + q, {cache: "no-store"});
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
  try {
    await pollOnce();
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
}

// ---- 视频上的车道线画布 ----
// 共享视频上不画直线（主页面 / 也用这一路流），车道线在这里用检测内点描出来：
// 后端给的是「原始画面像素坐标」，按 video 的 naturalWidth/Height 和
// object-fit:contain 的实际显示区域换算，换分辨率/窗口大小都能对齐。
function drawLaneNote(ctx, text, color) {
  ctx.font = "bold 15px system-ui, -apple-system, 'Segoe UI', sans-serif";
  ctx.textBaseline = "middle";
  var tw = ctx.measureText(text).width;
  ctx.fillStyle = "rgba(8,12,16,0.62)";
  if (ctx.roundRect) {
    ctx.beginPath();
    ctx.roundRect(12, 12, tw + 22, 30, 9);
    ctx.fill();
  } else {
    ctx.fillRect(12, 12, tw + 22, 30);
  }
  ctx.fillStyle = color;
  ctx.fillText(text, 23, 28);
}

function drawLaneSide(ctx, pts, color, ox, oy, sx, sy) {
  var mapped = [];
  for (var i = 0; i < pts.length; i += 1) {
    var p = pts[i];
    if (!p || p.length < 2) continue;
    var x = Number(p[0]);
    var y = Number(p[1]);
    if (!isFinite(x) || !isFinite(y)) continue;
    mapped.push([ox + x * sx, oy + y * sy]);
  }
  if (!mapped.length) return;
  mapped.sort(function (a, b) { return a[1] - b[1]; });
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.lineJoin = "round";
  ctx.beginPath();
  ctx.moveTo(mapped[0][0], mapped[0][1]);
  for (var j = 1; j < mapped.length; j += 1) ctx.lineTo(mapped[j][0], mapped[j][1]);
  ctx.stroke();
  ctx.fillStyle = color;
  for (var k = 0; k < mapped.length; k += 1) {
    ctx.beginPath();
    ctx.arc(mapped[k][0], mapped[k][1], 2.4, 0, Math.PI * 2);
    ctx.fill();
  }
}

function drawLanes(lanes, ready) {
  if (!laneCanvas || !camEl) return;
  try {
    var ew = camEl.clientWidth;
    var eh = camEl.clientHeight;
    if (!ew || !eh) return;
    var dpr = window.devicePixelRatio || 1;
    var pxw = Math.max(1, Math.round(ew * dpr));
    var pxh = Math.max(1, Math.round(eh * dpr));
    if (laneCanvas.width !== pxw || laneCanvas.height !== pxh) {
      laneCanvas.width = pxw;
      laneCanvas.height = pxh;
    }
    var ctx = laneCanvas.getContext("2d");
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, ew, eh);

    var nw = camEl.naturalWidth || 0;
    var nh = camEl.naturalHeight || 0;
    var left = (lanes && Array.isArray(lanes.left_pts)) ? lanes.left_pts : [];
    var right = (lanes && Array.isArray(lanes.right_pts)) ? lanes.right_pts : [];
    if (!detectCfg.lanes) {
      // 检测项关着：画布上也写「未启用」，别让人误以为车道线丢了
      drawLaneNote(ctx, "未启用", "rgba(138,151,163,0.95)");
      return;
    }
    if (!nw || !nh || (!left.length && !right.length)) {
      drawLaneNote(ctx, ready === false ? "双边线未就绪" : "未检测",
        ready === false ? "rgba(138,151,163,0.95)" : "rgba(255,92,82,0.95)");
      return;
    }
    // object-fit:contain 会把视频按 naturalWidth/Height 居中缩放；
    // 但 left_pts/right_pts 是原始检测帧（v.w × v.h，如 1280×720）坐标，
    // 而 /video 流会缩到 640×360，不能直接用 naturalWidth 当分母，否则整条线会放大 2 倍跑偏。
    var imgScale = Math.min(ew / nw, eh / nh);
    var dispW = nw * imgScale;
    var dispH = nh * imgScale;
    var ox = (ew - dispW) / 2;
    var oy = (eh - dispH) / 2;
    var vw = (lastFrameW > 0) ? lastFrameW : nw;
    var vh = (lastFrameH > 0) ? lastFrameH : nh;
    var sx = dispW / vw;
    var sy = dispH / vh;
    drawLaneSide(ctx, left, "#3ddc84", ox, oy, sx, sy);
    drawLaneSide(ctx, right, "#7dd3fc", ox, oy, sx, sy);
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
}

function ringRow(n, r) {
  if (!r) {
    var label = n ? "#" + n + " · 缺失" : "#? · 缺失";
    return '<tr><td class="miss">' + label + '</td><td class="miss">—</td>'
      + '<td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>';
  }
  var tag = n ? "#" + n : "#?";
  var dist = (r.dist === null || r.dist === undefined) ? "—" : num(r.dist, 0) + " mm";
  return '<tr><td class="big">' + tag + '</td>'
    + '<td class="big">' + fixed(r.cx, 0) + '</td>'
    + '<td>' + fixed(r.cy, 0) + '</td>'
    + '<td>' + fixed(r.radius, 1) + '</td>'
    + '<td>' + dist + '</td></tr>';
}

// 检测项关着时 C 卡片的占位行：三行都写「未启用」，不写「缺失」
function ringRowNA(n) {
  return '<tr><td class="miss">#' + n + ' · 未启用</td><td class="miss">—</td>'
    + '<td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>';
}

function render(d, ok, now) {
  var dt = clampNum((now - lastTs) / 1000, 0, 1.0);
  lastTs = now;

  var has = !!(ok && d && typeof d === "object");
  var v = (has && d.vision && typeof d.vision === "object") ? d.vision : {};
  var s = (has && d.serial && typeof d.serial === "object") ? d.serial : {};
  var online = !!(has && d.online);

  var net = $("net");
  if (net) {
    net.textContent = ok ? (has ? (online ? "在线" : "离线") : "无数据") : "数据中断";
    net.className = "pill " + ((has && online) ? "ok" : "bad");
  }
  setText("clock", new Date().toLocaleTimeString("zh-CN", {hour12: false}));

  var mode = has ? num(d.mode, -1) : -1;
  setText("st-mode", mode >= 0 ? (MODE_CN[mode] || ("模式 " + mode)) : "—");
  var age = num(v.age, -1);
  setText("st-age", (age >= 0 && age < 1e8) ? fixed(age, 2) + " s" : "—");
  var err = String(v.err || (has && d.error) || "");
  setText("st-err", err || "无");

  var w = num(v.w, 0), h = num(v.h, 0);
  if (w > 0 && h > 0) {
    lastFrameW = w;
    lastFrameH = h;
  }
  var nBlocks = Array.isArray(v.blocks) ? v.blocks.length : 0;
  var nRings = Array.isArray(v.rings) ? v.rings.length : 0;
  setText("vismeta", "画面 " + ((w && h) ? w + " × " + h : "—")
    + " · 线 offset " + fixed(v.line, 3)
    + " · conf " + fixed(v.conf, 2)
    + " · curve " + fixed(v.curve, 2)
    + " · 物料 " + nBlocks + " · 圆环 " + nRings);

  var m = (has && d.mission && typeof d.mission === "object") ? d.mission : {};
  var lift = (has && d.lift && typeof d.lift === "object") ? d.lift : null;
  setText("extra", "剧本 " + (m.active ? ((m.name || "运行中") + " " + fixed(m.t, 1) + "s") : "未运行")
    + (m.note ? "（" + m.note + "）" : "")
    + " · 升降 " + (lift ? ((lift.state_cn || "?") + " " + fixed(lift.pos, 1) + " mm") : "未上报"));

  // ---- ① 启动区二维码 ----
  var qrOn = !!detectCfg.qr;
  var qrRaw = String(v.qr || "");
  var qrTask = (v.qr_task && typeof v.qr_task === "object") ? v.qr_task : null;
  var qrParsed = qrTask || parseQr(qrRaw);
  var qColors = (qrParsed && Array.isArray(qrParsed.colors)) ? qrParsed.colors : [];
  var qRings = (qrParsed && Array.isArray(qrParsed.rings)) ? qrParsed.rings : [];
  var qrOk = !!(qrOn && qrRaw && qColors.length === 3 && qRings.length === 3);
  var qrSec = 0;
  if (qrOk) {
    if (T.qr.key !== qrRaw) { T.qr.key = qrRaw; T.qr.sec = 0; }
    T.qr.sec = T.qr.sec + dt;
    qrSec = T.qr.sec;
  } else {
    T.qr.key = "";
    T.qr.sec = 0;
  }
  setText("qr-raw", qrRaw || "—");
  setText("qr-colors", qColors.length
    ? qColors.map(function (c) { return COLOR_CN[c] || c; }).join(" → ")
    : (qrRaw ? "无法解析" : "—"));
  setText("qr-rings", qRings.length ? qRings.join(" → ") : (qrRaw ? "无法解析" : "—"));
  setText("qr-timer", qrOn ? Math.min(qrSec, QR_NEED).toFixed(1) + " / 5.0 s" : "—");
  setBar("qr-bar", qrOn ? qrSec / QR_NEED : 0, qrOn && qrSec >= QR_NEED);
  if (!qrOn) setBadge("qr-badge", "未启用", "idle");
  else if (qrSec >= QR_NEED) setBadge("qr-badge", "✓ 已锁定", "ok");
  else if (qrOk) setBadge("qr-badge", "识别中", "warn");
  else if (qrRaw) setBadge("qr-badge", "格式不对", "bad");
  else setBadge("qr-badge", "等待二维码", "idle");

  // ---- ② D 区双边车道线 ----
  var laneOn = !!detectCfg.lanes;
  var lanes = (v.lanes && typeof v.lanes === "object") ? v.lanes : null;
  var laneReady = v.lanes_ready !== false;
  var lLeft = lanes ? lanes.left : null;
  var lRight = lanes ? lanes.right : null;
  var hasL = lLeft !== null && lLeft !== undefined;
  var hasR = lRight !== null && lRight !== undefined;
  var dual = !!(lanes && hasL && hasR);
  var single = !!(lanes && !dual && (hasL || hasR));
  // 严格模式未通过过滤时整张卡片按「没有车道线」处理：数值清空、画布也不描，
  // 避免上一帧/异常字段残留成「单边」误导评委。
  var laneShown = (!laneOn || (strictMode && !dual)) ? null : lanes;
  T.lane.sec = (laneOn && dual) ? T.lane.sec + dt : 0;
  var laneSec = T.lane.sec;
  setText("lane-left", (laneShown && hasL) ? fixed(lLeft, 3) : "—");
  setText("lane-right", (laneShown && hasR) ? fixed(lRight, 3) : "—");
  setText("lane-center", laneShown ? fixed(laneShown.center, 3) : "—");
  setText("lane-width", laneShown ? fixed(laneShown.width, 3) : "—");
  setText("lane-conf", laneShown ? fixed(laneShown.confidence, 2) : "—");
  setText("lane-rows", (laneShown && laneShown.rows !== null
      && laneShown.rows !== undefined) ? String(laneShown.rows) : "—");
  setText("lane-timer", laneOn ? Math.min(laneSec, HOLD_NEED).toFixed(1) + " / 1.0 s" : "—");
  setBar("lane-bar", laneOn ? laneSec / HOLD_NEED : 0, laneOn && laneSec >= HOLD_NEED);
  if (!laneOn) setBadge("lane-badge", "未启用", "idle");
  else if (!laneReady) setBadge("lane-badge", "双边线未就绪", "idle");
  else if (strictMode) {
    // 严格模式：后端只放行证据够硬的双边线，没放行就是「未检测」，
    // 不再显示容易让人误判的「单边」。宽松模式保留旧的三态显示。
    setBadge("lane-badge", dual
      ? (laneSec >= HOLD_NEED ? "✓ 双边" : "双边")
      : "未检测", dual ? "ok" : "bad");
  }
  else if (dual) setBadge("lane-badge", laneSec >= HOLD_NEED ? "✓ 双边" : "双边", "ok");
  else if (single) setBadge("lane-badge", "单边", "warn");
  else setBadge("lane-badge", "未检测", "bad");
  lastLanes = laneShown;
  lastLaneReady = laneReady;
  drawLanes(laneShown, laneReady);

  // ---- ③ B 区三色物料 ----
  var blocks = Array.isArray(v.blocks) ? v.blocks : [];
  var byColor = {green: [], darkblue: [], lightblue: []};
  blocks.forEach(function (b) {
    if (b && byColor[b.color]) byColor[b.color].push(b);
  });
  var blkOn = !!detectCfg.blocks;
  var nColor = 0;
  COLOR_ORDER.forEach(function (color) {
    var list = byColor[color];
    if (!blkOn) {
      // 检测项关着：显示「未启用」，别伪装成「没看到物料」
      var offChip = document.querySelector('.chip[data-color="' + color + '"]');
      if (offChip) {
        offChip.classList.remove("on");
        var offSt = offChip.querySelector(".cstate");
        var offInfo = offChip.querySelector(".cnum");
        if (offSt) offSt.textContent = "未启用";
        if (offInfo) offInfo.textContent = "数量 — · offset —";
      }
      return;
    }
    if (list.length) nColor += 1;
    var chip = document.querySelector('.chip[data-color="' + color + '"]');
    if (!chip) return;
    chip.classList.toggle("on", list.length > 0);
    var st = chip.querySelector(".cstate");
    var info = chip.querySelector(".cnum");
    if (st) st.textContent = list.length ? ("已看到 ×" + list.length) : "未看到";
    if (info) {
      if (!list.length) {
        info.textContent = "数量 0 · offset —";
      } else {
        var near = list[0];
        list.forEach(function (b) {
          if (num(b.bottom, 0) > num(near.bottom, 0)) near = b;
        });
        info.textContent = "数量 " + list.length + " · offset " + fixed(near.offset, 2);
      }
    }
  });
  var allThree = nColor === 3;
  T.blocks.sec = (blkOn && allThree) ? T.blocks.sec + dt : 0;
  var blkSec = T.blocks.sec;
  setText("blk-timer", blkOn ? Math.min(blkSec, HOLD_NEED).toFixed(1) + " / 1.0 s" : "—");
  setBar("blk-bar", blkOn ? blkSec / HOLD_NEED : 0, blkOn && blkSec >= HOLD_NEED);
  if (!blkOn) setBadge("blk-badge", "未启用", "idle");
  else if (allThree && blkSec >= HOLD_NEED) setBadge("blk-badge", "✓ 三色齐全", "ok");
  else if (allThree) setBadge("blk-badge", "三色齐全 " + blkSec.toFixed(1) + "s", "warn");
  else setBadge("blk-badge", nColor + " / 3 种", "idle");

  // ---- ④ C 区数字与圆心 ----
  var rings = Array.isArray(v.rings) ? v.rings : [];
  var ringOn = !!detectCfg.rings;
  var found = {};
  var extras = [];
  if (ringOn) rings.forEach(function (r) {
    if (!r) return;
    var n = num(r.number, 0) | 0;
    if (n >= 1 && n <= 3) { if (!found[n]) found[n] = r; }
    else extras.push(r);
  });
  var nSeen = 0;
  var rows = [];
  var haveAll = true;
  [1, 2, 3].forEach(function (n) {
    if (!ringOn) {
      rows.push(ringRowNA(n));
      haveAll = false;
      return;
    }
    if (found[n]) nSeen += 1; else haveAll = false;
    rows.push(ringRow(n, found[n]));
  });
  // 严格模式只显示 1/2/3 三行，不出现 #?；宽松模式保留旧的可选行。
  if (!strictMode) {
    extras.slice(0, 3).forEach(function (r) { rows.push(ringRow(0, r)); });
  }
  var tbody = $("ring-rows");
  if (tbody) tbody.innerHTML = rows.join("");
  T.rings.sec = (ringOn && haveAll) ? T.rings.sec + dt : 0;
  var ringSec = T.rings.sec;
  setText("ring-timer", ringOn ? Math.min(ringSec, HOLD_NEED).toFixed(1) + " / 1.0 s" : "—");
  setBar("ring-bar", ringOn ? ringSec / HOLD_NEED : 0, ringOn && ringSec >= HOLD_NEED);
  if (!ringOn) setBadge("ring-badge", "未启用", "idle");
  else if (haveAll && ringSec >= HOLD_NEED) setBadge("ring-badge", "✓ 1/2/3 齐全", "ok");
  else if (haveAll) setBadge("ring-badge", "齐全 " + ringSec.toFixed(1) + "s", "warn");
  else setBadge("ring-badge", nSeen + " / 3", "idle");

  // ---- ⑤ 串口通讯 ----
  var sOnline = (s.online === undefined) ? online : !!s.online;
  var frames = num(s.frames, 0);
  if (sOnline) {
    if (T.serial.lastFrames < 0 || frames < T.serial.lastFrames) {
      T.serial.lastFrames = frames;
      T.serial.sec = 0;
    } else if (frames > T.serial.lastFrames) {
      T.serial.sec = T.serial.sec + dt;
      T.serial.lastFrames = frames;
    } else {
      T.serial.sec = Math.max(0, T.serial.sec - dt);
    }
  } else {
    T.serial.lastFrames = -1;
    T.serial.sec = 0;
  }
  var commOk = sOnline && T.serial.sec >= HOLD_NEED;
  setBadge("ser-badge", commOk ? "✓ 通讯正常" : (sOnline ? "在线 · 等数据" : "离线"),
    commOk ? "ok" : (sOnline ? "warn" : "bad"));
  setText("ser-online", sOnline ? "在线" : "离线");
  var sMode = num(s.mode, -1);
  setText("ser-mode", sMode >= 0 ? (MODE_CN[sMode] || ("模式 " + sMode)) : "—");
  setText("ser-sent", String(num(s.sent, 0)));
  setText("ser-frames", String(frames));
  var crc = num(s.crc_errors, 0);
  var crcEl = $("ser-crc");
  if (crcEl) {
    crcEl.textContent = String(crc);
    crcEl.className = "v" + (crc > 0 ? " bad" : "");
  }
  setText("ser-enc", num(s.enc_l, 0) + " / " + num(s.enc_r, 0));
  setText("ser-v", fixed(s.v_l, 1) + " / " + fixed(s.v_r, 1));
  setText("ser-tick", num(s.tick_ms, 0) + " ms");
  setText("ser-timer", Math.min(T.serial.sec, HOLD_NEED).toFixed(1) + " / 1.0 s");
  setBar("ser-bar", T.serial.sec / HOLD_NEED, commOk);
}

async function pollOnce() {
  var data = null;
  var good = false;
  try {
    var res = await fetch("/demo/data?t=" + Date.now(), {cache: "no-store"});
    if (!res.ok) throw new Error("HTTP " + res.status);
    data = await res.json();
    good = !!(data && typeof data === "object");
  } catch (e) {
    good = false;
    data = null;
  }
  // 服务端的 strict 是权威值：页面刷新、别人切换过都能对齐过来
  if (good && data && typeof data.strict === "boolean") {
    setStrict(data.strict);
  }
  // 检测开关同理：后端是权威值，别人切过 / 页面刷新后都能对齐
  if (good && data && data.detect && typeof data.detect === "object") {
    setDetect(data.detect);
  }
  try {
    render(data, good, performance.now());
  } catch (e) {
    // 渲染异常绝不能停掉轮询：页面保持最后一帧，不白屏
    if (window.console && console.error) console.error(e);
  }
}

async function poll() {
  await pollOnce();
  window.setTimeout(poll, POLL_MS);
}

// 勾选/取消「严格检测」：先改后端，再立刻拉一次数据，不用等下一轮 200ms
async function onStrictChange() {
  var on = !!(strictEl && strictEl.checked);
  setStrict(on);
  try {
    await fetch("/demo/strict?on=" + (on ? "1" : "0"), {cache: "no-store"});
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
  try {
    await pollOnce();
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
}

var camEl = $("cam");
var camBox = $("cambox");
var camOffBar = $("camoff-bar");
var camOnEl = $("camon");
var camOnWrap = $("camon-wrap");
var laneCanvas = $("lane-canvas");
var camPreviewOn = true;
var camRetryTimer = 0;

function setDemoCamPreview(on) {
  camPreviewOn = !!on;
  if (camOnEl) camOnEl.checked = camPreviewOn;
  if (camOnWrap) camOnWrap.classList.toggle("on", camPreviewOn);
  if (camRetryTimer) { window.clearTimeout(camRetryTimer); camRetryTimer = 0; }
  if (!camEl) return;
  if (camPreviewOn) {
    if (camOffBar) camOffBar.style.display = "none";
    if (camBox) camBox.style.display = "";
    camEl.src = "/video?r=" + Date.now();
  } else {
    camEl.removeAttribute("src");
    camEl.src = "";
    if (camBox) camBox.style.display = "none";
    if (camOffBar) camOffBar.style.display = "block";
  }
}

if (camOnEl) {
  camOnEl.addEventListener("change", function () { setDemoCamPreview(camOnEl.checked); });
}
if (camEl) {
  camEl.addEventListener("error", function () {
    if (!camPreviewOn) return;
    if (camRetryTimer) window.clearTimeout(camRetryTimer);
    camRetryTimer = window.setTimeout(function () {
      camRetryTimer = 0;
      if (camPreviewOn) camEl.src = "/video?r=" + Date.now();
    }, 2000);
  });
  // 视频第一帧到了才知道 naturalWidth/Height，这时按它重算一次画布
  camEl.addEventListener("load", function () { drawLanes(lastLanes, lastLaneReady); });
}
window.addEventListener("resize", function () { drawLanes(lastLanes, lastLaneReady); });

strictEl = $("strict");
strictWrap = $("strict-wrap");
if (strictEl) strictEl.addEventListener("change", onStrictChange);
setStrict(true);

DET_FEATURES.forEach(function (f) {
  var el = $("det-" + f);
  if (el) el.addEventListener("change", function () { onDetectChange(f); });
});
(function () {
  var all = $("det-all");
  var none = $("det-none");
  var qrClr = $("qr-clear");
  if (all) all.addEventListener("click", function () { onDetectAll(true); });
  if (none) none.addEventListener("click", function () { onDetectAll(false); });
  if (qrClr) qrClr.addEventListener("click", async function () {
    try { await fetch("/qr/clear", {method: "POST"}); } catch (e) {}
    try { await pollOnce(); } catch (e) {}
  });
})();

render(null, true, performance.now());
poll();
</script>
</body></html>
"""
