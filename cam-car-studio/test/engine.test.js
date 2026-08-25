/* 数值烟囱测试: node test/engine.test.js */
'use strict';
const E = require('../js/engine.js');

const prm = {
  bd_l: 360, bd_w: 280, cartype: 'flat',
  D: 130, i: 38, e: 22, B: 16, db: 160, rr: 3,
  dw_x: -105, dw_y: -72.05, dn_x: -105, dn_y: 110.8, rd_x: 0, rd_y: 20
};
const pts = [
  { x: 1300, y: 0 }, { x: 2500, y: 0 }, { x: 3800, y: 0 }, { x: 4500, y: 0 },
  { x: 4811, y: 41 }, { x: 5100, y: 161 }, { x: 5349, y: 352 }, { x: 5539, y: 600 },
  { x: 5659, y: 889 }, { x: 5700, y: 1200 }, { x: 5659, y: 1511 }, { x: 5539, y: 1800 },
  { x: 5349, y: 2049 }, { x: 5100, y: 2239 }, { x: 4811, y: 2359 },
  { x: 4500, y: 2400 }, { x: 3300, y: 2400 }, { x: 2000, y: 2400 }, { x: 1300, y: 2400 },
  { x: 989, y: 2359 }, { x: 700, y: 2239 }, { x: 452, y: 2049 }, { x: 261, y: 1800 },
  { x: 141, y: 1511 }, { x: 100, y: 1200 }, { x: 141, y: 889 }, { x: 261, y: 600 },
  { x: 452, y: 352 }, { x: 700, y: 161 }, { x: 989, y: 41 },
  { x: 1300, y: 0 }
];

let fail = 0;
function assert(c, msg) {
  if (!c) { fail++; console.error('  FAIL:', msg); } else console.log('  ok :', msg);
}

console.log('== 场景1: 默认体育场闭合回路 (插值·重采样·平滑) ==');
const R = E.analyze(prm, pts);
const st = R.stats;
console.log('   stats =', JSON.stringify(st, (k, v) => typeof v === 'number' ? +v.toFixed(3) : v));
assert(R.path.closed === true, '闭环识别: 末点回到发车点, 小车走完整圈');
assert(R.path.pts[R.path.n - 1].x === R.path.pts[0].x && R.path.pts[R.path.n - 1].y === R.path.pts[0].y,
  '路径末点闭合到首点 (发车点)');
assert(isFinite(st.length) && st.length > 3000 && st.length < 20000,
  '路径总长合理 (' + st.length.toFixed(0) + 'mm, 闭环周长 ≈13800)');
assert(R.delta.every(d => isFinite(d)), '前轮转角序列全部有限');
assert(st.deltaMaxDeg > 3 && st.deltaMaxDeg < 45, '最大转角在合理范围 (' + st.deltaMaxDeg.toFixed(2) + '°)');
// 首要约束: 经过打卡点有效范围 (自适应平滑的偏差预算 = devtol)
assert(E.CAM_DEV_TOL_MM === 30 && st.devTol === 30, '打卡容限默认 30mm');
assert(st.pathMaxDev <= st.devTol + 1e-9 && R.path.curvOk === true,
  '最大偏差 ' + st.pathMaxDev.toFixed(2) + 'mm ≤ 容限 30mm');
// 弯道够大: 平滑后最小转弯半径接近弯道理想半径 1200
assert(st.designR > 800, '最小转弯半径 ≥ 800mm (' + st.designR.toFixed(0) + 'mm; 理想 1200)');
assert(st.loops === 0, '无绕行大弯 (插值方案无 270° 绕行概念)');
// 压力角
assert(E.CAM_PA_MAX_DEG === 30 && st.paLim === 30 && st.paOk === true && st.paMax < 30,
  '最大压力角安全 (' + st.paMax.toFixed(1) + '° < 30°)');
// 传动比界限
const S = st.length, Dd = prm.D;
const thetaDeg = 2 * S / (Dd * prm.i) * 180 / Math.PI;
assert(Math.abs(st.camAngleDeg - thetaDeg) < 1e-6, '实际总转角 = 2S/(D·i) (' + st.camAngleDeg.toFixed(1) + '°)');
assert(Math.abs(R.iLo - S / (Math.PI * Dd)) < 1e-9, 'iLo = S/(πD) = ' + R.iLo.toFixed(2));
assert(Math.abs(R.iHi - R.iLo * 360 / 300) < 1e-9, 'iHi = iLo·360/300 = ' + R.iHi.toFixed(2));
assert(Math.abs(E.analyze(Object.assign({}, prm, { i: R.iLo }), pts).stats.camAngleDeg - 360) < 1e-6,
  'i=iLo → θ=360°');
assert(Math.abs(E.analyze(Object.assign({}, prm, { i: R.iHi }), pts).stats.camAngleDeg - 300) < 1e-6,
  'i=iHi → θ=300°');
assert(st.hMax > 1 && isFinite(st.hMin) && st.hMin <= 0, '推程 h 有效且含凹入段 (' + st.hMin.toFixed(2) + '~' + st.hMax.toFixed(2) + ')');
var hw1 = R.cam.hWrap, jump = 0;
for (var hb = 0; hb < hw1.length; hb++) jump = Math.max(jump, Math.abs(hw1[(hb+1)%hw1.length] - hw1[hb]));
assert(jump < 0.5, '廓线光顺 (' + jump.toFixed(2) + 'mm)');
const n = R.traj.front.length;
['front', 'reader', 'drive', 'driven'].forEach(k => {
  const t = R.traj[k];
  assert(t.length === n && t.every(p => isFinite(p.x) && isFinite(p.y)), '轨迹 ' + k + ' 有限且等长');
});
assert(isFinite(st.minTurn) && st.minTurn > 300, '四轨迹最小转弯半径 (' + st.minTurn.toFixed(0) + 'mm)');
let mono = true;
for (let i = 1; i < n - 1; i++) if (!(R.path.s[i] > R.path.s[i - 1])) mono = false;
assert(mono, '弧长表单调');
let maxPsiJump = 0;
for (let i = 1; i < n; i++) {
  let dj = Math.abs(R.path.psi[i] - R.path.psi[i - 1]);
  if (dj > Math.PI) dj = 2 * Math.PI - dj;
  maxPsiJump = Math.max(maxPsiJump, dj);
}
assert(maxPsiJump < 0.15, '切向角连续 (最大跳变 ' + maxPsiJump.toFixed(4) + 'rad)');

console.log('== 场景2: 解析算例 — L形直角 (探索点引导圆滑, 偏差预算内) ==');
// 90° 角: 插值规则放弃中点、探索外扩点, 平滑后在偏差预算内圆滑
const Lp = E.interpSmoothPath([{x:0,y:0},{x:1000,y:0},{x:1000,y:800}], {step:2});
assert(Lp.closed === false, '开路径');
assert(Lp.curvOk === true && Lp.maxDev <= 30, '打卡偏差在容限内 (' + Lp.maxDev.toFixed(1) + 'mm ≤ 30)');
assert(Lp.rUsed > 30, '直角被圆滑 (R=' + Lp.rUsed.toFixed(0) + 'mm; 偏差预算决定上限)');
assert(Lp.length > 1500 && Lp.length < 2200, '路径长 ' + Lp.length.toFixed(0) + 'mm (圆滑切角, 长度合理)');
// 容限收紧到 15mm: 平滑预算同步收紧, 偏差更小 (15~30mm 有效范围可调)
const L15 = E.interpSmoothPath([{x:0,y:0},{x:1000,y:0},{x:1000,y:800}], {step:2, tol:15});
assert(L15.maxDev <= 15 + 1e-9 && L15.curvOk, 'devtol=15: 偏差 ≤ 15mm (' + L15.maxDev.toFixed(1) + 'mm)');
assert(L15.rUsed > 10 && L15.rUsed < Lp.rUsed * 1.5,
  'devtol=15 弯道更紧 (R=' + L15.rUsed.toFixed(0) + 'mm < 30 档 ' + Lp.rUsed.toFixed(0) + 'mm)');

console.log('== 场景3: 正方形闭环 (四角探索点圆滑) ==');
const Sq = E.interpSmoothPath([{x:0,y:0},{x:2000,y:0},{x:2000,y:2000},{x:0,y:2000},{x:0,y:0}], {step:2, closed:true});
assert(Sq.closed === true, '闭环识别');
assert(Sq.curvOk && Sq.maxDev <= 30, '打卡偏差在容限内 (' + Sq.maxDev.toFixed(1) + 'mm)');
assert(Sq.rUsed > 30, '四角均被圆滑 (R=' + Sq.rUsed.toFixed(0) + 'mm)');
assert(Sq.length > 6000 && Sq.length < 12000, '路径长合理 (' + Sq.length.toFixed(0) + 'mm, 周长 8000 切角圆滑)');
const dStart = Math.hypot(Sq.pts[0].x, Sq.pts[0].y);
assert(dStart <= 30, '发车点落在打卡点有效范围内 (' + dStart.toFixed(1) + 'mm)');

console.log('== 场景4: 尖锐折返路径 (急弯如实报告压力角超限与调整建议) ==');
const pts2 = [{ x: 800, y: 0 }, { x: 1600, y: 600 }, { x: 2400, y: -400 }, { x: 3200, y: 500 }];
const R2 = E.analyze(prm, pts2);
assert([R2.stats.length, R2.stats.deltaMaxDeg, R2.stats.camRevs].every(isFinite), '统计量有限');
assert(R2.cam.profX.every(v => isFinite(v)), '廓线有限');
assert(R2.stats.designR > 25, '急弯被圆滑 (R=' + R2.stats.designR.toFixed(0) + 'mm)');
assert(R2.stats.pathMaxDev <= 30, '打卡偏差在容限内 (' + R2.stats.pathMaxDev.toFixed(1) + 'mm)');
assert(R2.stats.paOk === false && R2.stats.paMax > 30,
  '急弯半径小 → 压力角超限如实警告 (' + R2.stats.paMax.toFixed(1) + '° > 30°)');
assert((R2.stats.iReduceTo === null || R2.stats.iReduceTo >= R2.iLo - 1e-9) &&
  Number.isFinite(R2.stats.eReduceTo) && R2.stats.eReduceTo > 0 && R2.stats.eReduceTo < prm.e,
  '给出 e 调整建议 (' + R2.stats.eReduceTo.toFixed(1) + 'mm < ' + prm.e + ')');

console.log('== 场景5: 大传动比 (i=90 → 凸轮不足一圈) ==');
const R3 = E.analyze(Object.assign({}, prm, { i: 90 }), pts);
assert(R3.stats.camRevs < 1 && R3.stats.camAngleDeg < E.CAM_MIN_DEG, '凸轮不足 300°, 界面提示减小 i');

console.log('== 场景6: 滚子型 (廓线法向偏置 + 自交检测) ==');
const R4 = E.analyze(Object.assign({}, prm, { i: 36, cartype: 'roller' }), pts);
let dr4 = 0, cnt4 = 0;
for (let i = 0; i < 720; i += 24) {
  const rp = Math.hypot(R4.cam.pitchX[i], R4.cam.pitchY[i]);
  const rc = Math.hypot(R4.cam.profX[i], R4.cam.profY[i]);
  dr4 += rp - rc; cnt4++;
}
dr4 /= cnt4;
assert(dr4 > prm.rr - 0.5, '滚子型: 工作廓线内偏置 (等差 ' + dr4.toFixed(2) + ' ≈ 滚子 R' + prm.rr + ')');
assert(R4.cam.isRoller === true && R4.stats.selfInt >= 0, '滚子型自交检测 (' + R4.stats.selfInt + ' 处)');
assert(E.analyze(Object.assign({}, prm, { db: 60, rr: 16, cartype: 'roller' }), pts).stats.selfInt >= 1,
  'db=60/rr=16 触发自交警告');

console.log('== 场景7: 参数覆盖 (devtol / palim) ==');
const D15 = E.analyze(Object.assign({}, prm, { devtol: 15 }), pts);
assert(D15.stats.devTol === 15 && D15.stats.pathMaxDev <= 15 + 1e-9, 'devtol=15 生效 (' + D15.stats.pathMaxDev.toFixed(1) + 'mm ≤ 15)');
const V2 = E.analyze(Object.assign({}, prm, { palim: 5 }), pts);
assert(V2.stats.paLim === 5 && V2.stats.paOk === false, 'palim=5 生效 (' + V2.stats.paMax.toFixed(1) + '° > 5°)');
const V1 = E.analyze(Object.assign({}, prm, { db: 30, e: 60 }), pts);
assert(V1.stats.paOk === false && Number.isFinite(V1.stats.eReduceTo) && V1.stats.eReduceTo > 0 && V1.stats.eReduceTo < 60,
  '小基圆+大偏距触发超限并给出 e 建议 (' + V1.stats.eReduceTo.toFixed(1) + 'mm)');

console.log('== 场景8: 近折返 — 探索点引导圆滑, 输出有限 ==');
const FB = E.interpSmoothPath([{x:0,y:0},{x:1000,y:0},{x:999,y:0.5}], {step:2});
assert(FB.curvOk === true, '近折返在偏差预算内圆滑 (不再标记超差)');
assert(isFinite(FB.rUsed) && isFinite(FB.length), '超急弯时输出仍有限');
// 135° 折返且两侧边够长: 探索点圆滑, 弯道更缓
const UT = E.interpSmoothPath([{x:0,y:0},{x:1000,y:0},{x:800,y:200}], {step:2});
assert(UT.curvOk === true && UT.rUsed > 30, '135° 折返: 探索点圆滑 (R=' + UT.rUsed.toFixed(0) + 'mm)');

console.log(fail ? ('\n' + fail + ' 项失败') : '\n全部通过 ✔');
process.exit(fail ? 1 : 0);
