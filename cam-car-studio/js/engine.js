/* ============================================================
 * 小车凸轮设计与运动分析软件 —— 计算内核 (无 DOM 依赖, 可被 Node 测试)
 *
 * 运动学模型 (最初版算法方案, 已从 V1.4 插值·重采样·平滑 + 自行车
 * 模型 ODE 回退至此):
 *   1. 路径: 打卡点序列构成控制多边形, 三次 Catmull–Rom 样条插值
 *      (splineSample) 后按固定步长 (默认 2mm) 等弧长重采样 (buildPath):
 *      样条**严格通过全部打卡点**; 末点回到发车点 (≤5mm) 按环形闭环
 *      处理 (去掉重复封闭点, 样条首尾回绕)。
 *   2. 转向解算 (阿克曼转向几何): 计算路径切向角 ψ (切线) 与离散
 *      曲率 κ = dψ/ds (曲率), 直接求前轮转角 δ = arctan(L·κ),
 *      L = 轴距 (主动轮纵向偏距 |dw_x|); 车身航向角 β = ψ − δ,
 *      整条航向平移使 β₀ = 用户给定发车方向 dirAng = atan2(dir_y, dir_x)
 *      (默认 (1,0) = +X 直走)。
 *   3. 平推型从动推程: h = tan(δ) · e   (e = 转向偏距)
 *   4. 凸轮角: θ = 2·s / (D·i)  rad (D = 主动轮直径, i = 总传动比);
 *      「整圈对齐」(默认开启): 总回转圈数 ≥ 0.5 圈时, 自动把 i 修正为
 *      使凸轮恰好回转整数圈 k 的值  i = S/(π·D·k)  (iSnapped = true)。
 *   5. 凸轮廓线: 升程段按凸轮角分扇区取样本 -> 未覆盖扇区做 Hermite
 *      回程过渡 -> 环形高斯平滑 -> 理论廓线 ρ = rb + h -> 滚子型再
 *      按滚子半径法向内偏置得实际廓线 (平推型无偏置, 天然无自交)。
 * ============================================================ */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.CamEngine = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  var TAU = Math.PI * 2;
  var DEG = 180 / Math.PI;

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

  /* ---------- 三次 Catmull–Rom 样条采样 ----------
   * 对控制点序列 (可闭环) 做 Catmull–Rom 插值逼近; 每段按弦长细分
   * (细分粒度 ≈ step/4), 输出稠密折线。开放端点按端点重复处理
   * (P0=P1 / P3=P2)。样条曲线通过全部控制点 (打卡点)。 */
  function splineSample(ctrl, step, closed) {
    var n = ctrl.length, out = [];
    if (n < 2) return ctrl.map(function (p) { return { x: p.x, y: p.y }; });
    var subLen = Math.max((step || 2) / 4, 0.1);
    var M = closed ? n : n - 1;
    var i, k;
    for (i = 0; i < M; i++) {
      var P1 = ctrl[i], P2 = ctrl[(i + 1) % n];
      var P0 = ctrl[closed ? (i - 1 + n) % n : Math.max(0, i - 1)];
      var P3 = ctrl[closed ? (i + 2) % n : Math.min(n - 1, i + 2)];
      var chord = Math.hypot(P2.x - P1.x, P2.y - P1.y);
      var segs = Math.max(4, Math.min(64, Math.ceil(chord / subLen)));
      for (k = 0; k < segs; k++) {
        var t = k / segs, t2 = t * t, t3 = t2 * t;
        out.push({
          x: 0.5 * (2 * P1.x + (-P0.x + P2.x) * t +
                   (2 * P0.x - 5 * P1.x + 4 * P2.x - P3.x) * t2 +
                   (-P0.x + 3 * P1.x - 3 * P2.x + P3.x) * t3),
          y: 0.5 * (2 * P1.y + (-P0.y + P2.y) * t +
                   (2 * P0.y - 5 * P1.y + 4 * P2.y - P3.y) * t2 +
                   (-P0.y + 3 * P1.y - 3 * P2.y + P3.y) * t3)
        });
      }
    }
    out.push({ x: ctrl[closed ? 0 : n - 1].x, y: ctrl[closed ? 0 : n - 1].y });
    return out;
  }

  /* ---------- 固定步长等弧长重采样 ----------
   * 沿稠密折线 (可闭环) 按固定弧长步长取样, 输出 s 严格等间距的
   * 均匀点列; 闭环补精确封闭样本 (尾点 = 首点), 开路径尾点取终点。 */
  function resampleFixedStep(dense, step, closed) {
    var nD = dense.length, i;
    var M = closed ? nD : nD - 1;                 // 段数
    var segL = new Float64Array(M), total = 0;
    for (i = 0; i < M; i++) {
      var a = dense[i], b = dense[(i + 1) % nD];
      var l = Math.hypot(b.x - a.x, b.y - a.y);
      segL[i] = l; total += l;
    }
    if (!(total > 1e-9)) return { pts: dense.slice(), s: new Float64Array(nD) };
    var N = Math.max(8, Math.round(total / Math.max(step || 2, 0.5)));
    var dsp = total / N;
    var out = [], ss = new Float64Array(N + 1);
    var seg = 0, acc = 0, q;
    for (q = 0; q <= N; q++) {
      var tgt = q * dsp;
      while (seg < M - 1 && acc + segL[seg] < tgt) { acc += segL[seg]; seg++; }
      var f = segL[seg] > 1e-12 ? (tgt - acc) / segL[seg] : 0;
      var jb = (seg + 1) % nD;
      out.push({ x: dense[seg].x + (dense[jb].x - dense[seg].x) * f,
                 y: dense[seg].y + (dense[jb].y - dense[seg].y) * f });
      ss[q] = tgt;
    }
    if (closed) out[N] = { x: out[0].x, y: out[0].y };  // 精确闭环
    else out[N] = { x: dense[nD - 1].x, y: dense[nD - 1].y };
    return { pts: out, s: ss };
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

  /* ---------- 路径构建: 样条插值 + 固定步长重采样 ----------
   * buildPath(ctrl, step) -> { pts, s, psi, n, length, closed }
   * 样条通过全部控制点 (打卡点); 末点回到首点 (≤5mm) 视为环形闭环。
   * s: 弧长表 (固定步长, 严格等间距), psi: 切向角 (单位 rad)。 */
  function buildPath(ctrl, step) {
    var n0 = ctrl.length;
    var closed = n0 >= 3 &&
      Math.hypot(ctrl[n0 - 1].x - ctrl[0].x, ctrl[n0 - 1].y - ctrl[0].y) <= 5;
    var ring = closed ? ctrl.slice(0, n0 - 1) : ctrl.slice();
    var dense = splineSample(ring, step, closed);
    var rsp = resampleFixedStep(dense, step, closed);
    var pts = rsp.pts, s = rsp.s, n = pts.length;
    var psi = tangentFrom(pts, closed);
    return { pts: pts, s: s, psi: psi, n: n, length: s[n - 1], closed: closed };
  }

  /* ---------- 阿克曼转向几何 ----------
   * path: buildPath 输出; L: 轴距 (mm); dirAng: 发车方向 (rad)
   * 由路径离散曲率 κ = dψ/ds 直接求前轮转角 δ = arctan(L·κ)
   * (tanδ = L/R, R = 前轮轨迹转弯半径), 车身航向 β = ψ − δ,
   * 整条航向平移使 β₀ = dirAng (发车方向由用户给定, 起步零转角)。 */
  function steeringAngles(path, L, dirAng) {
    var n = path.n, closed = path.closed, i;
    var psi = path.psi, s = path.s;
    /* 固定步长重采样的弧长步 (闭环按样本序号差 × 步长求弧长,
     * 避免接缝处 s 线性表 (尾点=首点, s=L) 造成相邻弧长误判) */
    var h = closed && n > 1 ? s[1] - s[0] : 0;
    /* 离散曲率 κ = dψ/ds (mm⁻¹) */
    var kappa = new Float64Array(n);
    for (i = 0; i < n; i++) {
      var ia = closed ? (i - 1 + n) % n : Math.max(0, i - 1);
      var ib = closed ? (i + 1) % n : Math.min(n - 1, i + 1);
      var ds;
      if (closed) {
        var di = Math.abs(ib - ia), dn = Math.abs(di - n);
        ds = (di < dn ? di : dn) * h;          // 环形最短弧长
      } else {
        ds = s[ib] - s[ia];
      }
      kappa[i] = ds > 1e-9 ? wrapPi(psi[ib] - psi[ia]) / ds : 0;
    }
    var beta = new Float64Array(n), delta = new Float64Array(n);
    var d0 = Number.isFinite(dirAng) ? dirAng : 0;
    for (i = 0; i < n; i++) {
      delta[i] = Math.atan(L * kappa[i]);      // 阿克曼: tanδ = L·κ
      beta[i] = wrapPi(psi[i] - delta[i]);     // 前轮指向 = 航向 + 转角
    }
    var db = wrapPi(d0 - beta[0]);             // 对齐初始航向 β₀ = dirAng
    if (Math.abs(db) > 1e-12)
      for (i = 0; i < n; i++) beta[i] = wrapPi(beta[i] + db);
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
    /* 平推型: 工作廓线即 ρ(θ) 本身 (极坐标单值, 天然无自交);
     * 滚子型: 使用法向偏置结果并统计自交 */
    var profX, profY;
    if (isRoller) {
      profX = cx; profY = cy;
      var selfInt = 0;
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
      var selfInt = 0;
    }
    return {
      hWrap: hw, pitchX: px, pitchY: py, profX: profX, profY: profY,
      paMax: paMax * DEG, rhoMin: rhoMin, rhoMax: rhoMax,
      rhoCurvMin: rhoCurvMin, selfInt: selfInt, isRoller: isRoller
    };
  }

  /* ============================ 总分析入口 ============================
   * prm: 参数表 (dir_x/dir_y = 发车方向向量, 默认 (1,0) = +X 直走;
   *      dw_x = 轴距 L, D/i/e/db/rr 等);
   * checkpoints: 打卡点 [{x,y}], 第 1 个点即发车点;
   * opts: { snapRevs } —— 整圈对齐开关, 默认开启。
   * 路径 = 样条插值 + 固定步长重采样 (buildPath);
   * 转向 = 阿克曼几何 δ = arctan(L·κ); 推程 h = tanδ·e。 */
  function analyze(prm, checkpoints, opts) {
    opts = opts || {};
    var ctrl = [];
    (checkpoints || []).forEach(function (p) {
      if (Number.isFinite(p.x) && Number.isFinite(p.y)) ctrl.push({ x: p.x, y: p.y });
    });
    if (ctrl.length < 1) ctrl.push({ x: 0, y: 0 });                      // 兜底
    if (ctrl.length < 2) ctrl.push({ x: ctrl[0].x + 300, y: ctrl[0].y });

    /* 去重共线短点 (≤1mm); 末点回到发车点 (≤5mm) 的闭环识别在
     * buildPath 内完成 (去掉重复封闭点后样条首尾回绕) */
    var filt = [ctrl[0]];
    for (var i = 1; i < ctrl.length; i++) {
      var qw = filt[filt.length - 1];
      if (Math.hypot(ctrl[i].x - qw.x, ctrl[i].y - qw.y) > 1) filt.push(ctrl[i]);
    }
    if (filt.length < 2) filt.push({ x: filt[0].x + 300, y: filt[0].y });

    var path = buildPath(filt, 2);
    var L = Math.max(30, Math.abs(Number(prm.dw_x) || 200));            // 轴距
    var dirAng = Math.atan2(Number(prm.dir_y) || 0, Number(prm.dir_x) || 1);
    var sa = steeringAngles(path, L, dirAng);
    var n = path.n, j;
    var e = Number(prm.e) || 0;
    var h = new Float64Array(n);
    for (j = 0; j < n; j++) h[j] = Math.tan(sa.delta[j]) * e;           // 平推型推程
    var D = Math.max(1, Number(prm.D) || 100);
    var ir = Math.max(1e-6, Number(prm.i) || 1);
    var revsRaw = 2 * path.length / (D * ir) / TAU;                     // 总回转圈数
    var iSnapped = false;
    if (opts.snapRevs !== false && revsRaw >= 0.5) {                    // 整圈对齐
      var k = Math.max(1, Math.round(revsRaw));
      ir = path.length / (Math.PI * D * k);                             // 2S/(D·i)=2πk
      iSnapped = true;
    }
    var theta = new Float64Array(n);
    for (j = 0; j < n; j++) theta[j] = 2 * path.s[j] / (D * ir);        // 凸轮角 rad
    var cam = buildCam(theta, h,
      Math.max(2, (Number(prm.db) || 40) / 2),
      Math.max(0.5, Number(prm.rr) || 8));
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
    return {
      path: path, beta: sa.beta, delta: sa.delta, h: h, theta: theta,
      cam: cam, traj: traj,
      checkpoints: filt.slice(1),
      iEff: ir, iSnapped: iSnapped,
      stats: {
        length: path.length, segs: n,
        deltaMaxDeg: dMax * DEG,
        camRevs: (theta[n - 1]) / TAU,
        hMin: hMin, hMax: hMax,
        paMax: cam.paMax,
        rhoMin: cam.rhoMin, rhoMax: cam.rhoMax
      }
    };
  }
  return {
    TAU: TAU, DEG: DEG, wrapPi: wrapPi,
    smoothPolyline: smoothPolyline, splineSample: splineSample,
    buildPath: buildPath, steeringAngles: steeringAngles,
    tracePoint: tracePoint, buildCam: buildCam, analyze: analyze
  };
});