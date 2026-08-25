/* 数值烟囱测试 (最初版算法: 样条插值 + 固定步长重采样 + 阿克曼转向):
 *    node test/engine.test.js */
'use strict';
const E = require('../js/engine.js');

const prm = {
  bd_l: 360, bd_w: 280,
  D: 130, i: 38, e: 22, B: 16, db: 160, rr: 3,
  /* 不发车方向参数: 由算法自动取路径起点切线 (β₀=ψ₀, 起步零转角) */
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

console.log('== 场景0: 导出面 ==');
['TAU', 'DEG', 'wrapPi', 'smoothPolyline', 'splineSample', 'buildPath',
 'steeringAngles', 'tracePoint', 'buildCam', 'analyze'].forEach(k => {
  assert(typeof E[k] === 'function' || typeof E[k] === 'number', '导出 ' + k);
});

console.log('== 场景1: 默认体育场闭合回路 (样条插值 + 固定步长重采样 + 阿克曼) ==');
const R = E.analyze(prm, pts);
const st = R.stats;
console.log('   stats =', JSON.stringify(st, (k1, v) => typeof v === 'number' ? +v.toFixed(3) : v));
assert(R.path.closed === true, '闭环识别: 末点回到发车点, 小车走完整圈');
assert(R.path.pts[R.path.n - 1].x === R.path.pts[0].x && R.path.pts[R.path.n - 1].y === R.path.pts[0].y,
  '路径末点闭合到首点 (发车点)');
assert(isFinite(st.length) && st.length > 3000 && st.length < 20000,
  '路径总长合理 (' + st.length.toFixed(0) + 'mm, 闭环周长 ≈13900)');
// 固定步长重采样: s 严格等间距 (~2mm)
const ds0 = R.path.s[1] - R.path.s[0], ds1 = R.path.s[2] - R.path.s[1];
assert(Math.abs(ds0 - ds1) < 1e-9 && ds0 > 1.5 && ds0 < 2.5,
  '固定步长重采样 (步长 ' + ds0.toFixed(3) + 'mm, 等间距)');
assert(R.delta.every(d => isFinite(d)), '前轮转角序列全部有限');
assert(st.deltaMaxDeg > 2 && st.deltaMaxDeg < 20,
  '最大转角在合理范围 (' + st.deltaMaxDeg.toFixed(2) + '°, δ=arctan(L·κ), 赛道 R≈1200/L=105 → 理论 ≈5°)');
// 抖动回归: C2 样条 + 解析切线 + 环形索引修正后, δ 逐样本跳变应极小
let maxDd = 0;
for (let i = 1; i < R.delta.length; i++)
  maxDd = Math.max(maxDd, Math.abs(E.wrapPi(R.delta[i] - R.delta[i - 1])) * E.DEG);
assert(maxDd < 0.5, '无高频转向抖动 (Δδmax/样本 = ' + maxDd.toFixed(3) + '° ≪ 0.5°)');
// 轨迹平滑性: 20mm 跨度三点半径, 四轨迹最小半径 ≥ 300mm (无尖角/折叠)
function circR(A, B, C) {
  const a2 = Math.hypot(B.x - C.x, B.y - C.y), b2 = Math.hypot(A.x - C.x, A.y - C.y),
        c2 = Math.hypot(A.x - B.x, A.y - B.y);
  const den = Math.sqrt(2 * (a2 * a2 * b2 * b2 + b2 * b2 * c2 * c2 + c2 * c2 * a2 * a2) -
                        (Math.pow(a2, 4) + Math.pow(b2, 4) + Math.pow(c2, 4)));
  return den > 0 ? a2 * b2 * c2 / den : Infinity;
}
['front', 'reader', 'drive', 'driven'].forEach(k => {
  const t = R.traj[k];
  let rMin = Infinity;
  for (let i = 10; i + 10 < t.length; i++) rMin = Math.min(rMin, circR(t[i - 10], t[i], t[i + 10]));
  assert(rMin > 300, '轨迹 ' + k + ' 平滑 (20mm跨度最小半径 ' + rMin.toFixed(0) + 'mm ≥ 300)');
});
// 阿克曼几何: 直线段 δ 只余 C2 弧↔直线过渡微弯 (≤2°, R>3km级)
let straightD = 0, cnt = 0, straightMax = 0;
for (let i = 0; i < R.delta.length; i++) {
  if (R.path.s[i] > 200 && R.path.s[i] < 3100) {
    straightD += Math.abs(R.delta[i]); cnt++;
    straightMax = Math.max(straightMax, Math.abs(R.delta[i]));
  }
}
assert(straightD / cnt < 2 * Math.PI / 180,
  '底部直线段转角≈0 (平均 ' + (straightD / cnt * E.DEG).toFixed(2) + '°, 最大 ' + (straightMax * E.DEG).toFixed(2) + '° = C2 过渡微弯)');
// 整圈对齐: 默认 i=38, 总回转圈数 ≥0.5 → iSnapped, 凸轮恰转整数圈
assert(R.iSnapped === true, '整圈对齐触发 (revsRaw≈' + (st.length / (Math.PI * prm.D * prm.i)).toFixed(3) + ' ≥ 0.5)');
assert(Math.abs(st.camRevs - Math.round(st.camRevs)) < 1e-6,
  '凸轮恰回转整数圈 (' + st.camRevs.toFixed(4) + ' 圈)');
assert(Math.abs(R.iEff - st.length / (Math.PI * prm.D * Math.round(st.camRevs))) < 1e-6,
  'i_eff = S/(π·D·k) = ' + R.iEff.toFixed(2));
assert(st.hMax > 1 && isFinite(st.hMin) && st.hMin <= 0,
  '推程 h 有效且含凹入段 (' + st.hMin.toFixed(2) + '~' + st.hMax.toFixed(2) + ')');
assert(st.paMax > 0 && st.paMax < 30,
  '压力角在 30° 安全限内 (' + st.paMax.toFixed(1) + '°, 无过度急弯)');
const hw1 = R.cam.hWrap; let jump = 0;
for (let hb = 0; hb < hw1.length; hb++) jump = Math.max(jump, Math.abs(hw1[(hb + 1) % hw1.length] - hw1[hb]));
assert(jump < 2, '廓线光顺 (' + jump.toFixed(2) + 'mm)');
const n = R.traj.front.length;
['front', 'reader', 'drive', 'driven'].forEach(k => {
  const t = R.traj[k];
  assert(t.length === n && t.every(p => isFinite(p.x) && isFinite(p.y)), '轨迹 ' + k + ' 有限且等长');
});
assert(R.checkpoints.length === pts.length - 1, '输出打卡点 = 输入除去发车点 (' + R.checkpoints.length + ' 个)');
// 样条过点: 打卡点到前轮轨迹最近距离 ≈0
let maxDev = 0;
pts.forEach(p => {
  let best = Infinity;
  for (let i = 0; i + 1 < R.traj.front.length; i++) {
    const ax = R.traj.front[i], bx = R.traj.front[i + 1];
    const dx = bx.x - ax.x, dy = bx.y - ax.y, l2 = dx * dx + dy * dy;
    if (l2 < 1e-12) continue;
    const f = Math.max(0, Math.min(1, ((p.x - ax.x) * dx + (p.y - ax.y) * dy) / l2));
    const d = Math.hypot(p.x - (ax.x + dx * f), p.y - (ax.y + dy * f));
    if (d < best) best = d;
  }
  if (best > maxDev) maxDev = best;
});
assert(maxDev < 1, '样条通过全部打卡点 (最大偏差 ' + maxDev.toFixed(3) + 'mm ≈ 0)');
// β₀ = 路径起点切线 ψ₀ (算法自动决定发车方向, 起步零转角)
assert(Math.abs(E.wrapPi(R.beta[0] - R.path.psi[0])) < 1e-6,
  'β₀ = 路径起点切线 ψ₀ (' + (R.path.psi[0] * E.DEG).toFixed(2) + '°) 算法自动决定');
assert(Math.abs(R.delta[0] * E.DEG) < 3, '起步转角≈0 (δ₀=' + (R.delta[0] * E.DEG).toFixed(2) + '°)');
assert(Math.abs(E.wrapPi(R.beta[R.path.n - 1] - R.beta[0])) < 0.02 &&
       Math.abs(E.wrapPi(R.path.psi[R.path.n - 1] - R.path.psi[0])) < 0.02,
  '闭环接缝连续 (β/ψ 尾接首, 差 < 0.02rad)');

console.log('== 场景2: 纯圆弧解析算例 (阿克曼 δ = arctan(L·κ) 验证) ==');
// 圆 R=1200, 每 15° 一节点, 闭环; 显式发车方向 dir=(0,1) 沿 +Y (圆起点切向)
const RC = 1200, cpts = [];
for (let a = 0; a <= 360; a += 15) cpts.push({ x: RC * Math.cos(a * Math.PI / 180), y: RC * Math.sin(a * Math.PI / 180) });
const prmC = Object.assign({}, prm, { dir_x: 0, dir_y: 1, i: 200 });   // i=200 → revs<0.5 不整圈修正
const RC2 = E.analyze(prmC, cpts);
const Lc = Math.abs(prmC.dw_x), dIdeal = Math.atan(Lc / RC) * E.DEG;   // ≈5.00°
assert(RC2.iSnapped === false, 'i=200: 总圈数 < 0.5 → 不整圈修正, i_eff = 200');
assert(RC2.iEff === 200, 'i_eff 保持输入值');
assert(Math.abs(E.wrapPi(RC2.beta[0] - Math.atan2(prmC.dir_y, prmC.dir_x))) < 1e-6,
  'β₀ = atan2(dir_y,dir_x) ≈ 90°');
let dMaxC = 0;
for (let i = 0; i < RC2.delta.length; i++) dMaxC = Math.max(dMaxC, Math.abs(RC2.delta[i] * E.DEG));
assert(dMaxC > dIdeal * 0.7 && dMaxC < dIdeal * 2.2,
  '圆弧上 δ≈arctan(L/R) (' + dIdeal.toFixed(2) + '°, 实测峰值 ' + dMaxC.toFixed(2) + '°)');
// 车身航向 β = ψ − δ + 常量 (整条航向按发车方向平移了 db, 平移量逐点不变)
const mid = Math.floor(RC2.path.n / 2);
const d0c = E.wrapPi(RC2.path.psi[0] - RC2.beta[0] - RC2.delta[0]);
const dMc = E.wrapPi(RC2.path.psi[mid] - RC2.beta[mid] - RC2.delta[mid]);
assert(Math.abs(E.wrapPi(dMc - d0c)) < 1e-6,
  'ψ − β − δ 为常量 (航向整体平移, 任意两点差不变)');

console.log('== 场景3: 整圈对齐开关 (snapRevs) ==');
assert(E.analyze(prm, pts, { snapRevs: false }).iSnapped === false,
  'snapRevs=false → 不修正 i');
assert(E.analyze(prm, pts).iSnapped === true, '默认 SnapRevs=true → 整圈修正');
assert(Math.abs(E.analyze(prm, pts).iEff - E.analyze(prm, pts, { snapRevs: false }).iEff) > 1e-6,
  '修正后的 i_eff 与输入 i 不同');

console.log('== 场景4: 显式发车方向覆盖与轨迹刚体映射 ==');
const prmD = Object.assign({}, prm, { dir_x: 0, dir_y: 1 });   // 显式覆盖: β₀ = atan2(1,0) = 90°
const R4 = E.analyze(prmD, [{ x: 0, y: 0 }, { x: 1000, y: 0 }]);
const dAng = Math.atan2(prmD.dir_y, prmD.dir_x);
assert(Math.abs(E.wrapPi(R4.beta[0] - dAng)) < 1e-6, 'dir=(0,1) → β₀=90° (显式覆盖优先)');
// 读卡器 (0,20) 在体坐标 +Y (沿两轮连线) → 世界 = R(β₀)·(0,20) = (−20·sinβ₀, 20·cosβ₀)
const ex = -20 * Math.sin(dAng), ey = 20 * Math.cos(dAng);
assert(Math.abs(R4.traj.reader[0].x - ex) < 1e-6 && Math.abs(R4.traj.reader[0].y - ey) < 1e-6,
  '刚体映射: 体坐标 (0,20) 沿 β₀≈90° 映射为世界 (' + ex.toFixed(1) + ',' + ey.toFixed(1) + ')');

console.log('== 场景5: L形直角路径 (开路径, 样条过点) ==');
const Lp = E.buildPath([{ x: 0, y: 0 }, { x: 1000, y: 0 }, { x: 1000, y: 800 }], 2);
assert(Lp.closed === false, '开路径识别');
assert(Lp.length > 1500 && Lp.length < 2100, '路径长 ' + Lp.length.toFixed(0) + 'mm (样条略超折线)');
assert(Lp.s.every((v, i) => i === 0 || v > Lp.s[i - 1]), '弧长单调');
const Ls = E.steeringAngles(Lp, 105, 0);
assert(Ls.delta.every(d => isFinite(d)), '转角有限');
// 直角转弯方向: +X → +Y 为左转, κ>0, δ>0
let dSum = 0;
for (let i = 0; i < Ls.delta.length; i++) dSum += Ls.delta[i];
assert(dSum > 0, '左转全程 δ 积分 > 0 (' + (dSum * E.DEG).toFixed(1) + '°·mm)');
// 整段净转向 ≈ +90° (自然边界端部有摆角, 宽容差)
const dTurn = E.wrapPi(Ls.beta[Ls.beta.length - 1] - Ls.beta[0]);
assert(dTurn > 0.5 && dTurn < 2.8,
  '净转向 +X→+Y (' + (dTurn * E.DEG).toFixed(1) + '°)');

console.log('== 场景6: 凸轮廓线综合 (平推/滚子; 最初版 analyze 恒为平推) ==');
// 最初版分析入口: buildCam(theta,h,rb,rr) 不传从动形式 → 恒为平推型 (工作廓线=理论廓线)
const R6 = E.analyze(Object.assign({}, prm, { i: 36, cartype: 'roller' }), pts);
assert(R6.cam.isRoller === false, 'analyze 恒输出平推型 (最初版签名无 follower 参数, cartype 被忽略)');
let same6 = true;
for (let i = 0; i < R6.cam.profX.length; i++)
  if (R6.cam.profX[i] !== R6.cam.pitchX[i] || R6.cam.profY[i] !== R6.cam.pitchY[i]) same6 = false;
assert(same6, '平推型: 工作廓线 = 理论廓线本身');
// buildCam 直接调用仍支持滚子型: 半圈阶跃升程 → 凹曲率紧 → 内偏置自交
const N6 = 720, th6 = [], hh6 = [];
for (let i = 0; i < N6; i++) { th6.push(i / N6 * Math.PI * 2); hh6.push(i < N6 / 2 ? 12 : 0); }
const CM6 = E.buildCam(th6, hh6, 60, 16, 'roller');
assert(CM6.isRoller === true && CM6.selfInt >= 1,
  '滚子型: 内偏置自交检测 (' + CM6.selfInt + ' 处, Rc=' + CM6.rhoCurvMin.toFixed(1) + 'mm < 16)');
let dr6 = 0, cnt6 = 0;
for (let i = 0; i < CM6.pitchX.length; i += 24) {
  const rp = Math.hypot(CM6.pitchX[i], CM6.pitchY[i]);
  const rc = Math.hypot(CM6.profX[i], CM6.profY[i]);
  dr6 += rp - rc; cnt6++;
}
dr6 /= cnt6;
assert(dr6 > 15, '滚子型: 工作廓线内偏置 ~滚子半径 (等差 ' + dr6.toFixed(2) + ' ≈ 16)');

console.log('== 场景7: 退化输入鲁棒性 ==');
const RK = E.analyze(prm, [{ x: 100, y: 100 }]);
assert([RK.stats.length, RK.stats.deltaMaxDeg, RK.stats.camRevs].every(isFinite), '单点兜底输出有限');
const RK2 = E.analyze(prm, [{ x: 0, y: 0 }, { x: 1000, y: 0 }]);
assert(RK2.stats.segs > 100, '两点直线采样 (' + RK2.stats.segs + ' 段)');
const sp = E.splineSample([{ x: 0, y: 0 }, { x: 100, y: 0 }, { x: 200, y: 0 }], 2, false);
assert(sp.every(p => Math.abs(p.y) < 1e-9 && p.x >= -1e-9 && p.x <= 200 + 1e-9), '共线控制点样条不越界');
const pc = E.smoothPolyline([{ x: 0, y: 0 }, { x: 60, y: 0 }], 4);
assert(pc.length >= 13, 'smoothPolyline 兜底稠密化 (' + pc.length + ' 点)');

console.log(fail ? ('\n' + fail + ' 项失败') : '\n全部通过 ✔');
process.exit(fail ? 1 : 0);