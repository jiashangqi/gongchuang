/* ============================================================
 * 小车凸轮设计与运动分析软件 —— 计算内核 (无 DOM 依赖, 可被 Node 测试)
 *
 * 运动学模型:
 *   1. 插值·重采样·平滑路径: 打卡点序列构成控制多边形, 先在相邻两点间
 *      按规则插值 —— 插入连线中点后, 两侧夹角 (与外侧相邻点构成, 开放
 *      端点按 180° 计) 均 ≥150° 时插到中点 (保持直线、路径最短); 否则
 *      放弃中点, 在局部有界区域内探索新点使两侧夹角 (含新点自身夹角)
 *      尽可能大 (平滑优先, 路径长度次要)。随后沿控制折线等弧长重采样
 *      (~2mm), 最后在打卡偏差预算 (devtol) 内自适应高斯平滑 (曲率松弛):
 *      急弯被圆滑成大半径过渡, devtol 越大弯越缓、偏差越大 (15~30mm 可调)。
 *      第 1 个打卡点即发车点, 发车方向自动取路径起点切线 ψ₀
 *      (起步零转角); 末点回到发车点(≤5mm)按环形闭环处理。
 *   2. 自行车模型 ODE:  dβ/ds = sin(ψ-β)/L , δ = ψ - β
 *      ψ: 前轮运动方向(路径切向角), β: 车身航向角 = 主动轮/从动轮
 *      连线法向(小车直走方向), L: 轴距(主动轮纵向偏距), δ: 前轮转角
 *      注: 车体坐标系 X 轴沿直走方向, 前轮所在方向为 +X (向前);
 *   3. 平推型从动推程: h = tan(δ) · e   (e = 转向偏距)
 *   4. 凸轮角: θ = 2·s / (D·i)  rad
 *      (D 主动轮直径, i 总传动比 = 主动轮转 i 圈凸轮转 1 圈;
 *       凸轮总转角 θ_total = 360°·S/(πD·i) 约束于 [300°, 360°]
 *       → 传动比可行界限 i ∈ [S/(πD), S/(πD)·360/300],
 *         下界对应单圈(θ=360°), 上界对应廓线利用率(θ=300°))
 *   5. 凸轮廓线: 升程段按凸轮角分扇区取样本 -> 未覆盖扇区做 Hermite 回程过渡 ->
 *      环形高斯平滑 -> 理论廓线 ρ=rb+h -> 滚子半径法向内偏置得实际廓线
 * ============================================================ */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.CamEngine = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  var TAU = Math.PI * 2;
  var DEG = 180 / Math.PI;
  /* 凸轮总转角约束 (传动比可行界限的依据):
   * 下限 300° 保证廓线利用率, 上限 360° 对应单圈凸轮 */
  var CAM_MIN_DEG = 300;
  var CAM_MAX_DEG = 360;
  /* 凸轮最大压力角安全上限 (°): 超限时界面给出 i/e 调整建议,
   * 可通过参数 prm.palim 覆盖 */
  var CAM_PA_MAX_DEG = 30;
  /* 打卡点有效范围半径 (mm): 平滑路径必须经过每个打卡点该半径内。
   * 门限 "15~30mm" 即此参数的可调范围, 默认取上限 30mm
   * (容限越大平滑窗口越大、弯道越缓、偏差越大); 可通过参数
   * prm.devtol 收紧 (平滑的偏差预算 = 0.95·devtol)。 */
  var CAM_DEV_TOL_MM = 30;
  function wrapPi(a) {
    a = (a + Math.PI) % TAU;
    if (a < 0) a += TAU;
    return a - Math.PI;
  }

  function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }

  /* 环形高斯平滑 (抑制缠绕拼接毛刺, 权重平滑不引入新的折角) */
  function circGauss(arr, sigma) {
    var NB = arr.length, rad = Math.max(1, Math.ceil(sigma * 2.5));
    var ker = new Float64Array(2 * rad + 1), sum = 0, j, k;
    for (j = -rad; j <= rad; j++) {
      ker[j + rad] = Math.exp(-j * j / (2 * sigma * sigma));
      sum += ker[j + rad];
    }
    var out = new Float64Array(NB);
    for (k = 0; k < NB; k++) {
      var acc = 0;
      for (j = -rad; j <= rad; j++) acc += arr[(k + j + NB) % NB] * ker[j + rad];
      out[k] = acc / sum;
    }
    return out;
  }

  /* ---------- 折线线性插值 (仅两点/退化时使用), 近似等弧长步长 ---------- */
  function smoothPolyline(pts, step) {
    var out = [], n = pts.length, i, k;
    if (n < 2) return pts.map(function (p) { return { x: p.x, y: p.y }; });
    for (i = 0; i < n - 1; i++) {
      var p1 = pts[i], p2 = pts[i + 1];
      var len = Math.hypot(p2.x - p1.x, p2.y - p1.y);
      var steps = Math.max(12, Math.ceil(len / Math.max(step || 4, 0.5)));
      for (k = 0; k < steps; k++) {
        var t = k / steps;
        out.push({ x: p1.x + (p2.x - p1.x) * t, y: p1.y + (p2.y - p1.y) * t });
      }
    }
    out.push({ x: pts[n - 1].x, y: pts[n - 1].y });
    return out;
  }

  /* ---------- 等弧长重采样 ----------
   * 沿折线(可闭环)按固定步长取样本, 消除特征拼接处可能出现的极短弦,
   * 保证下游离散曲率/转角积分不受采样密度局部突变影响。
   * 切向角按绕回线性插值 (路径本身切向连续)。 */
  function resampleUniform(P, PW, step, closed) {
    var n = P.length, i;
    if (n < 2) return { pts: P.slice(), psi: PW.slice() };
    var M = closed ? n : n - 1;                       // 段数
    var segL = new Float64Array(M), total = 0;
    for (i = 0; i < M; i++) {
      var a = P[i], b = P[(i + 1) % n];
      var l = Math.hypot(b.x - a.x, b.y - a.y);
      segL[i] = l; total += l;
    }
    if (!(total > 1e-9)) return { pts: P.slice(), psi: PW.slice() };
    var N = Math.max(8, Math.round(total / step));
    var dsp = total / N;
    var outP = [], outW = [];
    var seg = 0, acc = 0, q2;
    for (q2 = 0; q2 < N; q2++) {
      var tgt = q2 * dsp;
      while (seg < M - 1 && acc + segL[seg] < tgt) { acc += segL[seg]; seg++; }
      var f = segL[seg] > 1e-12 ? (tgt - acc) / segL[seg] : 0;
      var jb = (seg + 1) % n;
      outP.push({ x: P[seg].x + (P[jb].x - P[seg].x) * f,
                  y: P[seg].y + (P[jb].y - P[seg].y) * f });
      outW.push(PW[seg] + wrapPi(PW[jb] - PW[seg]) * f);
    }
    if (!closed) {                                    // 开路径保留精确终点
      outP.push({ x: P[n - 1].x, y: P[n - 1].y });
      outW.push(PW[n - 1]);
    }
    return { pts: outP, psi: outW };
  }

  /* ============================================================
   * 路径方案: 插值 → 重采样 → 平滑
   *
   * ① 插值 (在相邻两点间插入新点, 用户规则):
   *    对每个原始相邻点对 (A,B), 先尝试连线中点 M0 —— 若插入后两侧
   *    夹角 (∠X-A-M0 与 ∠M0-B-Y, X/Y 为 A/B 外侧相邻点; 开放端点
   *    无外点时按 180° 计) 均 ≥ 150°, 就插到中点 (保持直线、路径最短);
   *    否则放弃中点, 在局部有界区域 (半径 ≤ 3·|AB|) 内探索新点:
   *    最大化 min(两侧夹角, 新点自身夹角) —— 使急弯区域最陡处也尽量
   *    平缓, 平滑后转弯半径最大 (平滑优先, 路径长度次要); 平局时先
   *    最大化夹角和, 再取离中点最近者。角规则只对原始点对执行一轮。
   * ② 重采样: 沿控制折线按固定步长 (~2mm) 等弧长重取样, 消除短弦,
   *    保证离散曲率/转角积分稳定。
   * ③ 平滑 (曲率松弛): 在打卡偏差预算 (≤0.95·devtol) 内逐档增大高斯
   *    窗口, 取最大档 —— 急弯被圆滑成大半径过渡, 平滑度与偏差的取舍
   *    由 devtol 决定 (15~30mm 可调)。
   * 质量指标: maxDev = 打卡点到最终路径的最近距离 (按 devtol 如实报告);
   * rUsed = 最小转弯半径 = 1/kMax。
   * ============================================================ */
  var INTERP_ANG_OK_DEG = 150;   // 插值夹角门限 (°), 180 = 直线
  var INTERP_MIN_EDGE = 2;       // 边长短于此值不插值 (mm)
  var INTERP_FAR = 3.0;          // 探索半径上限 (× 边长)
  var INTERP_MARGIN_DEG = 2;     // 探索点相对中点必须改善的最小角度 (°)

  /* 顶点处夹角: 顶点 (vx,vy), 前一顶点 (px,py), 后一顶点 (qx,qy) */
  function angleAtDeg(px, py, vx, vy, qx, qy) {
    var ux = px - vx, uy = py - vy, wx = qx - vx, wy = qy - vy;
    var lu = Math.hypot(ux, uy), lw = Math.hypot(wx, wy);
    if (lu < 1e-9 || lw < 1e-9) return 180;
    return Math.acos(clamp((ux * wx + uy * wy) / (lu * lw), -1, 1)) * DEG;
  }

  /* 规则 2 探索: 在 A—B 附近找使两侧夹角尽可能大的新点 */
  function explorePoint(X, A, B, Y, ab, M0) {
    var Rb = INTERP_FAR * ab;
    var best = null;
    function consider(x, y) {
      var dA = Math.hypot(x - A.x, y - A.y), dB = Math.hypot(x - B.x, y - B.y);
      if (dA < 0.2 * ab || dB < 0.2 * ab) return;              // 非退化
      if (Math.hypot(x - M0.x, y - M0.y) > Rb + 1e-6) return;  // 有界
      var aA = X ? angleAtDeg(X.x, X.y, A.x, A.y, x, y) : 180;
      var aB = Y ? angleAtDeg(x, y, B.x, B.y, Y.x, Y.y) : 180;
      var aM = angleAtDeg(A.x, A.y, x, y, B.x, B.y);   // 新点自身的夹角
      var mn = Math.min(aA, aB, aM), sm = aA + aB + aM;
      var d0 = Math.hypot(x - M0.x, y - M0.y);
      if (!best || mn > best.mn + 1e-9 ||
          (Math.abs(mn - best.mn) <= 1e-9 &&
           (sm > best.sm + 1e-9 ||
            (Math.abs(sm - best.sm) <= 1e-9 && d0 < best.d0 - 1e-9)))) {
        best = { x: x, y: y, mn: mn, sm: sm, d0: d0 };
      }
    }
    var u1 = X ? { x: A.x - X.x, y: A.y - X.y } : null;   // 入侧外延方向
    var u2 = Y ? { x: B.x - Y.x, y: B.y - Y.y } : null;   // 出侧外延方向
    if (u1) { var l1 = Math.hypot(u1.x, u1.y) || 1; u1.x /= l1; u1.y /= l1; }
    if (u2) { var l2 = Math.hypot(u2.x, u2.y) || 1; u2.x /= l2; u2.y /= l2; }
    var ts = [0.25, 0.5, 0.75, 1, 1.5, 2, 2.5], ti, k;
    if (u2) for (ti = 0; ti < ts.length; ti++)
      consider(B.x + u2.x * ts[ti] * ab, B.y + u2.y * ts[ti] * ab);
    if (u1) for (ti = 0; ti < ts.length; ti++)
      consider(A.x + u1.x * ts[ti] * ab, A.y + u1.y * ts[ti] * ab);
    if (u1 && u2) {                             // 两侧同时拉平到 180° 的交点
      var det = u1.x * u2.y - u1.y * u2.x;
      if (Math.abs(det) > 1e-9) {
        var dx0 = B.x - A.x, dy0 = B.y - A.y;
        var tt = (-dx0 * u2.y + u2.x * dy0) / det;
        var ss = (u1.x * dy0 - dx0 * u1.y) / det;
        if (tt >= 0 && ss >= 0) consider(A.x + u1.x * tt, A.y + u1.y * tt);
      }
    }
    var rr = [0.5, 1, 1.5, 2, 2.5];
    for (ti = 0; ti < rr.length; ti++)
      for (k = 0; k < 24; k++) {
        var ang = k / 24 * TAU, r = rr[ti] * ab;
        consider(M0.x + r * Math.cos(ang), M0.y + r * Math.sin(ang));
      }
    return best || { x: M0.x, y: M0.y, mn: -1, sm: -1, d0: 0 };
  }

  /* 规则插值: 第一轮按中点/探索规则处理原始点对, 之后各轮中点加密 */
  function interpDensify(V, closed) {
    var n0 = V.length, i, j;
    var ckIdx = [];                          // 打卡点在控制序列中的下标
    var out = [], M = closed ? n0 : n0 - 1;
    if (n0 < 2) return { pts: V.map(function (p) { return { x: p.x, y: p.y }; }), idx: [0] };
    out.push({ x: V[0].x, y: V[0].y }); ckIdx[0] = 0;
    for (i = 0; i < M; i++) {
      var A = V[i], B = V[(i + 1) % n0];
      var X = closed ? V[(i - 1 + n0) % n0] : (i > 0 ? V[i - 1] : null);
      var Y = closed ? V[(i + 2) % n0] : (i + 2 < n0 ? V[i + 2] : null);
      var ab = Math.hypot(B.x - A.x, B.y - A.y);
      if (ab >= INTERP_MIN_EDGE) {
        var M0 = { x: (A.x + B.x) / 2, y: (A.y + B.y) / 2 };
        var aA = X ? angleAtDeg(X.x, X.y, A.x, A.y, M0.x, M0.y) : 180;
        var aB = Y ? angleAtDeg(M0.x, M0.y, B.x, B.y, Y.x, Y.y) : 180;
        var m0 = Math.min(aA, aB);
        if (m0 >= INTERP_ANG_OK_DEG) {
          out.push(M0);                       // 规则 1: 中点 (保持直线, 路径最短)
        } else {
          var ex = explorePoint(X, A, B, Y, ab, M0);
          out.push(ex.mn > m0 + INTERP_MARGIN_DEG ? { x: ex.x, y: ex.y } : M0);
        }
      }
      if (!(closed && i === M - 1)) {
        out.push({ x: B.x, y: B.y });
        if (i + 1 < n0) ckIdx[i + 1] = out.length - 1;
      }
    }
    /* 注: 角规则只对原始点对执行一轮 (探索点若逐轮外扩会发散);
     * 不再做逐轮中点加密 —— 控制折线的形状由原始点对+插值点决定,
     * 重采样步长只影响输出密度。 */
    return { pts: out, idx: ckIdx };
  }

  /* 折线切向角 (相邻差分; 闭环按环形索引) */
  function tangentFrom(pts, closed) {
    var n = pts.length, w = new Array(n), i;
    for (i = 0; i < n; i++) {
      var ia = closed ? (i - 1 + n) % n : Math.max(0, i - 1);
      var ib = closed ? (i + 1) % n : Math.min(n - 1, i + 1);
      w[i] = Math.atan2(pts[ib].y - pts[ia].y, pts[ib].x - pts[ia].x);
    }
    return w;
  }

  /* 轻量高斯平滑抛光: 闭环环形, 开环端点固定 */
  function gaussPts(pts, sigma, closed) {
    var n = pts.length, i, j;
    var xs = new Float64Array(n), ys = new Float64Array(n);
    for (i = 0; i < n; i++) { xs[i] = pts[i].x; ys[i] = pts[i].y; }
    var out = new Array(n);
    if (closed) {
      var sx = circGauss(xs, sigma), sy = circGauss(ys, sigma);
      for (i = 0; i < n; i++) out[i] = { x: sx[i], y: sy[i] };
      return out;
    }
    var rad = Math.max(1, Math.ceil(sigma * 2.5));
    var ker = new Float64Array(2 * rad + 1), sum = 0;
    for (j = -rad; j <= rad; j++) { ker[j + rad] = Math.exp(-j * j / (2 * sigma * sigma)); sum += ker[j + rad]; }
    for (i = 0; i < n; i++) {
      if (i === 0 || i === n - 1) { out[i] = { x: pts[i].x, y: pts[i].y }; continue; }
      var ax = 0, ay = 0, ws = 0;
      for (j = -rad; j <= rad; j++) {
        var i2 = i + j;
        if (i2 <= 0 || i2 >= n - 1) continue;
        ax += xs[i2] * ker[j + rad]; ay += ys[i2] * ker[j + rad]; ws += ker[j + rad];
      }
      out[i] = { x: ax / ws, y: ay / ws };
    }
    return out;
  }

  /* 打卡点到候选路径的最近距离 (maxDev): 按弧长比例定位到打卡点附近的
   * 样本窗口 (±400 样本 ≈ ±800mm) 内求最近段距; rot 为闭环旋转偏移。 */
  function maxDevToCk(cand, V, ckFrac, closed, rot) {
    var n = cand.length, k, w2, maxDev = 0;
    var nSeg = closed ? n : n - 1;
    for (k = 0; k < V.length; k++) {
      var est = Math.round(ckFrac[k] * (nSeg - 1));
      if (rot) est = ((est - rot) % nSeg + nSeg) % nSeg;
      var bestD = Infinity;
      for (w2 = -400; w2 <= 400; w2++) {
        var ia2 = est + w2, ib2 = ia2 + 1;
        if (closed) {
          ia2 = ((ia2 % n) + n) % n; ib2 = ((ib2 % n) + n) % n;
        } else if (ia2 < 0 || ib2 > n - 1) {
          continue;
        }
        var ax = cand[ia2].x, ay = cand[ia2].y;
        var dx = cand[ib2].x - ax, dy = cand[ib2].y - ay;
        var l2s = dx * dx + dy * dy;
        if (l2s < 1e-12) continue;
        var f = clamp(((V[k].x - ax) * dx + (V[k].y - ay) * dy) / l2s, 0, 1);
        var d = Math.hypot(V[k].x - (ax + dx * f), V[k].y - (ay + dy * f));
        if (d < bestD) bestD = d;
      }
      if (bestD > maxDev) maxDev = bestD;
    }
    return maxDev;
  }

  /* ---------- 插值·重采样·平滑 路径主函数 ----------
   * 打卡点序列构成控制多边形: 规则插值 (中点优先/探索点) → 等弧长重采样
   * → 打卡偏差预算内自适应高斯平滑 (曲率松弛); 急弯由探索点引导圆滑。 */
  function interpSmoothPath(ctrlPts, opt) {
    opt = opt || {};
    var step = Math.max(0.5, Number(opt.step) || 2);
    var tol = Math.max(0.5, opt.tol !== undefined ? Number(opt.tol) : CAM_DEV_TOL_MM);
    var n0 = ctrlPts.length, q;

    var closed = typeof opt.closed === 'boolean' ? opt.closed :
      (n0 >= 4 && Math.hypot(ctrlPts[n0 - 1].x - ctrlPts[0].x,
                             ctrlPts[n0 - 1].y - ctrlPts[0].y) <= 5);

    /* 顶点表: 闭合时丢弃与首点重合的封闭末点; 去除零长重合顶点 */
    var V = [];
    for (q = 0; q < n0; q++) {
      var pq = ctrlPts[q];
      if (closed && V.length &&
          Math.hypot(pq.x - V[0].x, pq.y - V[0].y) <= 5) continue;   // 封闭重复点
      if (V.length &&
          Math.hypot(pq.x - V[V.length - 1].x, pq.y - V[V.length - 1].y) < 1e-9) continue;
      V.push({ x: pq.x, y: pq.y });
    }
    var m = V.length, i, k;
    if (m < 2 || (closed && m < 3)) {            // 退化: 稠密折线兜底
      var dp = smoothPolyline(ctrlPts, step);
      var dn = dp.length;
      var ds = new Float64Array(dn), dpsi = new Float64Array(dn);
      for (i = 1; i < dn; i++)
        ds[i] = ds[i - 1] + Math.hypot(dp[i].x - dp[i - 1].x, dp[i].y - dp[i - 1].y);
      for (i = 0; i < dn; i++) {
        var dia = Math.max(i - 1, 0), dib = Math.min(i + 1, dn - 1);
        dpsi[i] = Math.atan2(dp[dib].y - dp[dia].y, dp[dib].x - dp[dia].x);
      }
      return { pts: dp, s: ds, psi: dpsi, n: dn, length: ds[dn - 1] || 0,
               closed: false, maxDev: 0, rUsed: Infinity, kMax: 0,
               curvOk: true, mode: 'smooth', arcsCount: 0,
               loops: 0, loopR: Infinity };
    }

    /* ① 规则插值 (中点优先 / 夹角最大化探索) */
    var dens = interpDensify(V, closed);
    var ctrl = dens.pts, ckIdx = dens.idx;

    /* ② 等弧长重采样: 沿控制折线 (打卡点+插值点) 按固定步长取样 */
    var ctrlPsi = tangentFrom(ctrl, closed);
    var rsp = resampleUniform(ctrl, ctrlPsi, step, closed);
    var pts = rsp.pts, psi = rsp.psi;

    /* 各打卡点在控制折线上的弧长比例 (供 maxDev / 平滑预算定位) */
    var ckFrac = new Array(V.length);
    var cum = 0, i2;
    var cumAt = new Float64Array(ctrl.length);
    for (i2 = 1; i2 < ctrl.length; i2++) {
      cum += Math.hypot(ctrl[i2].x - ctrl[i2 - 1].x, ctrl[i2].y - ctrl[i2 - 1].y);
      cumAt[i2] = cum;
    }
    if (closed) cum += Math.hypot(ctrl[0].x - ctrl[ctrl.length - 1].x,
                                 ctrl[0].y - ctrl[ctrl.length - 1].y);
    for (k = 0; k < V.length; k++) ckFrac[k] = (cumAt[ckIdx[k]] || 0) / (cum || 1);

    /* ③ 自适应平滑抛光 (曲率松弛): 逐档增大高斯窗口, 在打卡偏差预算
     * (≤ 0.95·devtol) 内取最大档 —— 急弯被平滑成大半径圆滑过渡,
     * 平滑度与偏差的取舍由 devtol 决定 */
    var bestPts = pts;
    var sigmas = [10, 14, 18, 22, 26, 30, 36, 44, 54, 66, 82, 100, 122, 150, 185, 230, 285, 350, 430, 530];
    for (var si = 0; si < sigmas.length; si++) {
      var sp2 = gaussPts(pts, sigmas[si], closed);
      if (maxDevToCk(sp2, V, ckFrac, closed, 0) <= tol * 0.95) {
        bestPts = sp2;
      } else {
        break;
      }
    }
    pts = bestPts;
    psi = tangentFrom(pts, closed);
    rsp = resampleUniform(pts, psi, step, closed);
    pts = rsp.pts; psi = rsp.psi;

    /* 闭合环旋转到离发车点最近的采样处作为 s=0 (旋转后再补封闭样本) */
    var bIdx = 0, nNoDup = pts.length;
    if (closed && nNoDup > 2) {
      var bd = Infinity;
      for (k = 0; k < nNoDup; k++) {
        var ddx = pts[k].x - V[0].x, ddy = pts[k].y - V[0].y;
        var dd = ddx * ddx + ddy * ddy;
        if (dd < bd) { bd = dd; bIdx = k; }
      }
      if (bIdx > 0) {
        pts = pts.slice(bIdx).concat(pts.slice(0, bIdx));
        psi = psi.slice(bIdx).concat(psi.slice(0, bIdx));
      }
    }
    if (closed) {                                // 补封闭样本供绘图/积分
      pts.push({ x: pts[0].x, y: pts[0].y });
      psi.push(psi[0]);
    }
    var n = pts.length;
    var s = new Float64Array(n);
    for (i = 1; i < n; i++)
      s[i] = s[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);

    /* 离散曲率峰值 → 最小转弯半径 */
    var kMax = 0;
    for (i = 0; i < n; i++) {
      var ia = closed ? (i - 1 + n) % n : Math.max(0, i - 1);
      var ib = closed ? (i + 1) % n : Math.min(n - 1, i + 1);
      var v1x = pts[i].x - pts[ia].x, v1y = pts[i].y - pts[ia].y;
      var v2x = pts[ib].x - pts[i].x, v2y = pts[ib].y - pts[i].y;
      var l1 = Math.hypot(v1x, v1y), l2 = Math.hypot(v2x, v2y);
      if (l1 < 1e-9 || l2 < 1e-9) continue;
      var ang = Math.atan2(v2y, v2x) - Math.atan2(v1y, v1x);
      while (ang > Math.PI) ang -= TAU; while (ang < -Math.PI) ang += TAU;
      var kk = Math.abs(ang) / l1;
      if (kk > kMax) kMax = kk;
    }

    /* 打卡偏差: 打卡点到最终路径最近距离 (平滑预算决定, ≤ 0.95·devtol) */
    var maxDev = maxDevToCk(pts, V, ckFrac, closed,
      closed && bIdx > 0 ? bIdx : 0);

    var curvOk = maxDev <= tol * 1.01 + 1e-9;
    return { pts: pts, s: s, psi: psi, n: n, length: s[n - 1],
             closed: closed, maxDev: maxDev,
             rUsed: kMax > 1e-9 ? 1 / kMax : Infinity, kMax: kMax,
             curvOk: curvOk, mode: 'smooth', arcsCount: 0,
             loops: 0, loopR: Infinity };
  }

  /* ---------- 车身航向积分 (RK2) 与前轮转角 ----------
   * β: 车身航向角 = 主动轮/从动轮连线法向 (小车直走方向);
   * ψ: 前轮运动方向 (路径切向, 前轮所在方向即向前);
   * δ = ψ − β 前轮转角。初始航向 β₀ = ψ₀, 起步零转角。 */
  function steeringAngles(path, L, dirAng) {
    var n = path.n;
    var beta = new Float64Array(n), delta = new Float64Array(n);
    var d0 = Number.isFinite(dirAng) ? wrapPi(dirAng - path.psi[0]) : 0;
    beta[0] = wrapPi(path.psi[0] - d0);
    var i;
    for (i = 0; i + 1 < n; i++) {
      var h = path.s[i + 1] - path.s[i];
      delta[i] = clamp(wrapPi(path.psi[i] - beta[i]), -Math.PI / 3, Math.PI / 3);
      if (!(h > 0)) { beta[i + 1] = beta[i]; continue; }
      var pm = path.psi[i] + wrapPi(path.psi[i + 1] - path.psi[i]) / 2;
      var k1 = Math.sin(wrapPi(path.psi[i] - beta[i])) / L;
      var k2 = Math.sin(wrapPi(pm - (beta[i] + k1 * h * 0.5))) / L;
      beta[i + 1] = beta[i] + k2 * h;
    }
    delta[n - 1] = clamp(wrapPi(path.psi[n - 1] - beta[n - 1]), -Math.PI / 3, Math.PI / 3);
    return { beta: beta, delta: delta };
  }

  /* ---------- 体坐标刚体点 -> 世界轨迹 ---------- */
  function tracePoint(front, beta, off) {
    var n = front.length, out = new Array(n), i;
    for (i = 0; i < n; i++) {
      var b = beta[i], cb = Math.cos(b), sb = Math.sin(b);
      out[i] = {
        x: front[i].x + cb * off.x - sb * off.y,
        y: front[i].y + sb * off.x + cb * off.y
      };
    }
    return out;
  }

  /* ---------- 轨迹平滑性统计 (所有轮子/测点同检) ----------
   * 各轮轨迹 = 前轮路径的刚体等距映射, 光滑性继承前轮路径(C2 样条);
   * 但当弯道曲率半径小于刚体纵向/横向偏移量时, 偏移轨迹会出现
   * 尖角/震荡。返回最小转弯半径 rhoMin 与相邻曲率最大跳变 kink。 */
  function trackQuality(tx) {
    var n = tx.length, rhoMin = Infinity, kink = 0, prevK = null, i;
    for (i = 2; i < n; i++) {
      var ax = tx[i - 2].x, ay = tx[i - 2].y;
      var bx = tx[i - 1].x, by = tx[i - 1].y;
      var cx = tx[i].x, cy = tx[i].y;
      var v1x = bx - ax, v1y = by - ay, v2x = cx - bx, v2y = cy - by;
      var l1 = Math.hypot(v1x, v1y), l2 = Math.hypot(v2x, v2y);
      if (l1 < 1e-9 || l2 < 1e-9) continue;
      var ang = Math.atan2(v2y, v2x) - Math.atan2(v1y, v1x);
      while (ang > Math.PI) ang -= TAU; while (ang < -Math.PI) ang += TAU;
      var kk = Math.abs(ang) / l1;                       // 离散曲率 1/mm
      if (kk > 1e-6 && rhoMin > 1 / kk) rhoMin = 1 / kk;
      if (prevK !== null && Math.abs(kk - prevK) > kink) kink = Math.abs(kk - prevK);
      prevK = kk;
    }
    return { rhoMin: rhoMin, kink: kink };
  }

  function thMaxOf(theta) { return theta.length ? theta[theta.length - 1] : 0; }

  /* ---------- 凸轮廓线综合 ----------
   * theta/hRaw: 沿路径采样序列; rb 基圆半径; rr 滚子半径
   * follower: 'flat' 平推型 (默认, 工作廓线 = ρ=rb+h 本身, 无偏置无自交)
   *            'roller' 滚子型 (工作廓线 = 理论廓线法向内偏置 rr,
   *             理论廓线凹曲率半径 < rr 处将自交 → selfInt 警告)
   * h 允许为负: 基圆 = 直行(δ=0), 凸出(h>0) 一种转向, 凹入(h<0) 反向转向 */
  function buildCam(theta, hRaw, rb, rr, follower) {
    var isRoller = follower === 'roller';
    var n = theta.length, i, k;
    /* 自适应扇区数: 保证每个角度扇区在每一圈内有 ≥~2.5 个样本,
     * 避免多圈时因分箱过密出现空洞与插值失真 */
    var samplesPerRev = thMaxOf(theta) > 1e-9 ? theta.length / thMaxOf(theta) * TAU : 720;
    var NB = Math.max(180, Math.min(1440, Math.round(samplesPerRev / 2.5 / 60) * 60));
    var sum = new Float64Array(NB), cnt = new Int32Array(NB);
    var thMax = n ? theta[n - 1] : 0;
    var covered = thMax >= TAU * 0.999;

    for (i = 0; i < n; i++) {
      var a = ((theta[i] % TAU) + TAU) % TAU;
      var bi = Math.min(NB - 1, Math.floor(a / TAU * NB));
      sum[bi] += hRaw[i]; cnt[bi]++;
    }

    var hw = new Float64Array(NB);
    for (k = 0; k < NB; k++) hw[k] = cnt[k] > 0 ? sum[k] / cnt[k] : NaN;

    if (covered) {                       // 多圈缠绕: 环形散布小孔线性插值
      var seed = 0; while (isNaN(hw[seed])) seed++;
      for (k = 0; k < NB; k++) {
        var idx = (seed + k) % NB;
        if (!isNaN(hw[idx])) continue;
        var ia2 = idx, ib2 = idx;
        while (isNaN(hw[(ia2 - 1 + NB) % NB])) ia2 = (ia2 - 1 + NB) % NB;
        ia2 = (ia2 - 1 + NB) % NB;
        while (isNaN(hw[(ib2 + 1) % NB])) ib2 = (ib2 + 1) % NB;
        ib2 = (ib2 + 1) % NB;
        var gap = (ib2 - ia2 + NB) % NB;
        var off = (idx - ia2 + NB) % NB;
        hw[idx] = hw[ia2] + (hw[ib2] - hw[ia2]) * off / gap;
      }
    } else {                             // 不足一圈: 未覆盖扇区为升程首尾间的 Hermite 回程过渡段
      var firstBin = -1, lastBin = -1;
      for (k = 0; k < NB; k++) {
        if (!isNaN(hw[k])) { if (firstBin < 0) firstBin = k; lastBin = k; }
      }
      var gapLen = (firstBin - lastBin + NB) % NB;
      var vA = hw[lastBin], vB = hw[firstBin];
      if (gapLen < 1) {                       // 路径极短: 仅覆盖一个扇区 → 整圈常数
        for (var mz = 0; mz < NB; mz++) hw[mz] = vA;
      } else {
      /* 三次 Hermite 过渡, 匹配两端一阶导数 (C1 连续):
       * 余弦过渡两端切线恒为 0, 与升程端斜率不符会留下折角
       * → 转角/廓线出现尖点, 法向偏置后自交回折
       * 端点导数按弦斜率 c 钳制 (Fritsch–Carlson 式), 防止回程段过冲 */
      var cGap = (vB - vA) / gapLen;
      var dA = isNaN(hw[(lastBin - 1 + NB) % NB])
        ? cGap : clamp(hw[lastBin] - hw[(lastBin - 1 + NB) % NB], cGap - 3 * Math.abs(cGap), cGap + 3 * Math.abs(cGap));
      var dB = isNaN(hw[(firstBin + 1) % NB])
        ? cGap : clamp(hw[(firstBin + 1) % NB] - hw[firstBin], cGap - 3 * Math.abs(cGap), cGap + 3 * Math.abs(cGap));
      for (var m = 1; m < gapLen; m++) {
        var f = m / gapLen;
        var f2 = f * f, f3 = f2 * f;
        hw[(lastBin + m) % NB] =
          (2 * f3 - 3 * f2 + 1) * vA + (-2 * f3 + 3 * f2) * vB +
          (f3 - 2 * f2 + f) * dA * gapLen + (f3 - f2) * dB * gapLen;
      }
      }
    }

    /* 环形高斯平滑 (抑制缠绕拼接毛刺, σ≈1.1° 凸轮角) */
    hw = circGauss(hw, 2.4);

    /* 注意: 不做最小升程偏置 —— h 允许为负, 轮廓凹入基圆以内;
     * 基圆 = 直行(δ=0)对应半径; 凸出(h>0) → 一种转向, 凹入(h<0) → 反向转向 */

    /* 理论廓线 (滚子中心) 与实际廓线 (法向内偏置 rr) */
    var M = NB;
    var px = new Float64Array(M), py = new Float64Array(M);
    var cx = new Float64Array(M), cy = new Float64Array(M);
    var paMax = 0, rhoMin = Infinity, rhoMax = -Infinity;
    var dth = TAU / M;                   // 角度步长 rad
    for (k = 0; k < M; k++) {
      var th = k / M * TAU;
      var rho = rb + hw[k];
      px[k] = rho * Math.cos(th); py[k] = rho * Math.sin(th);
      if (rho < rhoMin) rhoMin = rho;
      if (rho > rhoMax) rhoMax = rho;
      var dh = (hw[(k + 1) % M] - hw[(k - 1 + M) % M]) / (2 * dth);   // dh/dθ  mm/rad
      paMax = Math.max(paMax, Math.atan2(Math.abs(dh), Math.max(rho, 1e-6)));
    }
    for (k = 0; k < M; k++) {
      var i0 = (k - 1 + M) % M, i1 = (k + 1) % M;
      var tx = px[i1] - px[i0], ty = py[i1] - py[i0];
      var nl = Math.hypot(tx, ty) || 1;
      cx[k] = px[k] - rr * (ty / nl);     // 外法向 N=(y',-x')/|T|, 内偏置
      cy[k] = py[k] + rr * (tx / nl);
    }
    /* ---------- 质量检测: 理论廓线最小曲率半径 与 实际廓线自交数 ---------- */
    function segCross(ax, ay, bx, by, cx, cy, dx, dy) {
      var o1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
      var o2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
      var o3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx);
      var o4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
      return o1 * o2 < 0 && o3 * o4 < 0;
    }
    var piX = px, piY = py;               // 理论廓线 (滚子中心迹线)
    var rhoCurvMin = Infinity;
    for (k = 7; k < M; k += 7) {
      var A1 = [piX[(k - 7 + M) % M], piY[(k - 7 + M) % M]];
      var B1 = [piX[k], piY[k]];
      var C1 = [piX[(k + 7) % M], piY[(k + 7) % M]];
      var a2 = (B1[0] - C1[0]) * (B1[0] - C1[0]) + (B1[1] - C1[1]) * (B1[1] - C1[1]);
      var b2 = (A1[0] - C1[0]) * (A1[0] - C1[0]) + (A1[1] - C1[1]) * (A1[1] - C1[1]);
      var c2 = (A1[0] - B1[0]) * (A1[0] - B1[0]) + (A1[1] - B1[1]) * (A1[1] - B1[1]);
      var den = Math.sqrt(2 * (a2 * b2 + b2 * c2 + c2 * a2) - (a2 * a2 + b2 * b2 + c2 * c2));
      var cr = den > 0 ? Math.sqrt(a2 * b2 * c2) / den : 0;
      if (cr < rhoCurvMin) rhoCurvMin = cr;
    }
    var selfInt = 0;
    for (k = 0; k < M; k++) {
      var ka = k, kb = (k + 1) % M;
      for (var kk = k + 2; kk < M; kk++) {
        var kc = kk, kd = (kk + 1) % M;
        if (kc === kb || kd === ka) continue;
        if (segCross(cx[ka], cy[ka], cx[kb], cy[kb], cx[kc], cy[kc], cx[kd], cy[kd])) selfInt++;
      }
    }
    /* 平推型: 工作廓线即 ρ(θ) 本身 (极坐标单值, 天然无自交);
     * 滚子型: 使用法向偏置结果并统计自交 */
    var profX, profY, selfInt = 0;
    if (isRoller) {
      profX = cx; profY = cy;
      for (k = 0; k < M; k++) {
        var ka = k, kb = (k + 1) % M;
        for (var kk = k + 2; kk < M; kk++) {
          var kc = kk, kd = (kk + 1) % M;
          if (kc === kb || kd === ka) continue;
          if (segCross(cx[ka], cy[ka], cx[kb], cy[kb], cx[kc], cy[kc], cx[kd], cy[kd])) selfInt++;
        }
      }
    } else {
      profX = Float64Array.from(px); profY = Float64Array.from(py);
    }
    return {
      hWrap: hw, pitchX: px, pitchY: py, profX: profX, profY: profY,
      paMax: paMax * DEG, rhoMin: rhoMin, rhoMax: rhoMax,
      rhoCurvMin: rhoCurvMin, selfInt: selfInt, isRoller: isRoller
    };
  }

  /* ============================ 总分析入口 ============================
   * prm: 参数表; checkpoints: 打卡点 [{x,y}], 第 1 个点即发车点
   *      (发车方向由算法自动确定 = 路径起点切线, 起步转角为零)
   * 路径统一采用「插值·重采样·平滑」算法 (规则插值 + 等弧长重采样 +
   * 打卡偏差预算内自适应高斯平滑), 偏差按 devtol 如实报告。
   * 传动比可行界限 (由主动轮直径 D、路径长 S 与凸轮总转角约束决定):
   *   凸轮总转角 θ_total = 360°·S/(πD·i) ∈ [CAM_MIN_DEG, CAM_MAX_DEG]
   *   → i ∈ [ S/(πD) , S/(πD)·360/300 ]
   *     下界 iLo 对应单圈凸轮(θ=360°), 上界 iHi 对应廓线利用率(θ=300°) */
  function analyze(prm, checkpoints) {
    var ctrl = [];
    (checkpoints || []).forEach(function (p) {
      if (Number.isFinite(p.x) && Number.isFinite(p.y)) ctrl.push({ x: p.x, y: p.y });
    });
    if (ctrl.length < 1) ctrl.push({ x: 0, y: 0 });                      // 兜底
    if (ctrl.length < 2) ctrl.push({ x: ctrl[0].x + 300, y: ctrl[0].y });

    /* 闭环检测: 末点回到首点(≤5mm)即按环形处理, 并去掉重复封闭点 */
    var closed = ctrl.length >= 4 &&
      Math.hypot(ctrl[ctrl.length - 1].x - ctrl[0].x,
                 ctrl[ctrl.length - 1].y - ctrl[0].y) <= 5;
    var ring = closed ? ctrl.slice(0, -1) : ctrl;
    var filt = [ring[0]];
    for (var i = 1; i < ring.length; i++) {
      var qw = filt[filt.length - 1];
      if (Math.hypot(ring[i].x - qw.x, ring[i].y - qw.y) > 1) filt.push(ring[i]);
    }
    if (closed && filt.length < 3) closed = false;                       // 退化环按开路径

    /* 插值·重采样·平滑路径 (规则插值 + 自适应高斯平滑,
     * 打卡偏差按 devtol 如实报告) */
    var devTol = clamp(Number(prm.devtol) || CAM_DEV_TOL_MM, 3, 200);
    var path = interpSmoothPath(filt, { step: 2, tol: devTol, closed: closed });
    var L = Math.max(30, Math.abs(Number(prm.dw_x) || 200));            // 轴距
    var sa = steeringAngles(path, L);   // 初始航向 β₀ = ψ₀ (路径起点切线, d0=0)
    var n = path.n, j;

    var e = Number(prm.e) || 0;
    var h = new Float64Array(n);
    for (j = 0; j < n; j++) h[j] = Math.tan(sa.delta[j]) * e;           // 平推型推程

    var D = Math.max(1, Number(prm.D) || 100);
    var ir = Math.max(1e-6, Number(prm.i) || 1);          // 传动比: 用户自由输入
    var turns = path.length / (Math.PI * D);              // 路径对应主动轮圈数
    var iLo = turns;                                      // 下界: θ=360° (单圈)
    var iHi = turns * (CAM_MAX_DEG / CAM_MIN_DEG);        // 上界: θ=300°
    var theta = new Float64Array(n);
    for (j = 0; j < n; j++) theta[j] = 2 * path.s[j] / (D * ir);        // 凸轮角 rad

    var cam = buildCam(theta, h,
      Math.max(2, (Number(prm.db) || 40) / 2),
      Math.max(0.5, Number(prm.rr) || 8),
      prm.cartype);

    /* 凸轮最大压力角安全校验: αmax ≤ paLim (默认 CAM_PA_MAX_DEG=30°)
     * 平推型 tanα = |dh/dθ| / (rb+h), 其中 |dh/dθ| = e·sec²δ·δ'(s)·(D·i/2):
     * 与 D·i 成正比(凸轮角对弧长的变化率)、与推程幅值 e 成正比。
     * 超限时按比例给出可操作的调整估算:
     *   iReduceTo: 仅减小传动比至该值(需 ≥ iLo 才可行)可使 αmax → paLim
     *   eReduceTo: 或按比例减小转向偏距 e (h ∝ e) */
    var paLim = clamp(Number(prm.palim) || CAM_PA_MAX_DEG, 5, 60);
    var paOk = cam.paMax <= paLim + 1e-9;
    var iReduceTo = null, eReduceTo = null;
    if (!paOk && cam.paMax > paLim) {
      var kPa = Math.tan(cam.paMax / DEG) / Math.tan(paLim / DEG);   // >1
      var iNeed = ir / kPa;
      iReduceTo = iNeed >= iLo - 1e-9 ? iNeed : null;   // < iLo 时仅靠 i 不可行
      eReduceTo = e / kPa;
    }

    function off(x, y) { return { x: Number(x) || 0, y: Number(y) || 0 }; }
    var traj = {
      front: path.pts,
      reader: tracePoint(path.pts, sa.beta, off(prm.rd_x, prm.rd_y)),
      drive: tracePoint(path.pts, sa.beta, off(prm.dw_x, prm.dw_y)),
      driven: tracePoint(path.pts, sa.beta, off(prm.dn_x, prm.dn_y))
    };

    var dMax = 0;
    for (j = 0; j < n; j++) dMax = Math.max(dMax, Math.abs(sa.delta[j]));
    var hMin = Infinity, hMax = -Infinity;
    for (j = 0; j < cam.hWrap.length; j++) {
      var hv = cam.hWrap[j];
      if (hv < hMin) hMin = hv;
      if (hv > hMax) hMax = hv;
    }

    /* 轨迹平滑性: 四个测点轨迹的最小转弯半径与曲率跳变 */
    var trajQ = {};
    ['front', 'reader', 'drive', 'driven'].forEach(function (k) {
      trajQ[k] = trackQuality(traj[k]);
    });
    var minTurn = Infinity;
    ['front', 'reader', 'drive', 'driven'].forEach(function (k) {
      if (trajQ[k].rhoMin < minTurn) minTurn = trajQ[k].rhoMin;
    });

    return {
      path: path, beta: sa.beta, delta: sa.delta, h: h, theta: theta,
      cam: cam, traj: traj, trajQ: trajQ,
      checkpoints: filt.slice(1),
      iEff: ir, iLo: iLo, iHi: iHi,
      stats: {
        length: path.length, segs: n,
        deltaMaxDeg: dMax * DEG,
        camRevs: (theta[n - 1]) / TAU,
        camAngleDeg: (theta[n - 1]) / TAU * 360,
        hMin: hMin, hMax: hMax,
        paMax: cam.paMax,
        rhoMin: cam.rhoMin, rhoMax: cam.rhoMax,
        rhoCurvMin: cam.rhoCurvMin, selfInt: cam.selfInt,
        minTurn: minTurn, trajQ: trajQ,
        pathMode: 'smooth',
        designR: path.rUsed, arcsCount: path.arcsCount,
        pathMaxDev: path.maxDev, pathCurvOk: path.curvOk,
        loops: path.loops, loopR: path.loopR,
        devTol: devTol,
        iLo: iLo, iHi: iHi,
        paLim: paLim, paOk: paOk,
        iReduceTo: iReduceTo, eReduceTo: eReduceTo
      }
    };
  }

  return {
    TAU: TAU, DEG: DEG, wrapPi: wrapPi,
    CAM_MIN_DEG: CAM_MIN_DEG, CAM_MAX_DEG: CAM_MAX_DEG,
    CAM_PA_MAX_DEG: CAM_PA_MAX_DEG, CAM_DEV_TOL_MM: CAM_DEV_TOL_MM,
    smoothPolyline: smoothPolyline, filletPath: interpSmoothPath,
    interpSmoothPath: interpSmoothPath,
    steeringAngles: steeringAngles,
    tracePoint: tracePoint, trackQuality: trackQuality,
    buildCam: buildCam, analyze: analyze
  };
});
