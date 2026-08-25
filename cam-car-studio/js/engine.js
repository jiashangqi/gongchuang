/* ============================================================
 * 小车凸轮设计与运动分析软件 —— 计算内核 (无 DOM 依赖, 可被 Node 测试)
 *
 * 运动学模型:
 *   1. 打卡点序列 -> C2 自然三次样条(弦长参数化) -> 参考路径 (前轮轨迹);
 *      第 1 个打卡点即发车点, 初始航向取路径起点切线 ψ₀ (起步零转角)
 *      (曲率连续, 避免折线样条节点处的曲率跳变传入转角/凸轮)
 *   2. 自行车模型 ODE:  dβ/ds = sin(ψ-β)/L , δ = ψ - β
 *      ψ: 前轮运动方向(路径切向角), β: 车身航向角 = 主动轮/从动轮
 *      连线法向(小车直走方向), L: 轴距(主动轮纵向偏距), δ: 前轮转角
 *      注: 车体坐标系 X 轴沿直走方向, 前轮所在方向为 +X (向前);
 *   3. 平推型从动推程: h = tan(δ) · e   (e = 转向偏距)
 *   4. 凸轮角: θ = 2·s / (D·i)  rad
 *      (D 主动轮直径, i 总传动比 = 主动轮转 i 圈凸轮转 1 圈, 均为可设计输入;
 *       等价关系: i = (路径长/主动轮周长) / (凸轮总转角/360°);
 *       按目标总转角 θmax 所需传动比 iReq 由 analyze 返回供界面参考)
 *   5. 凸轮廓线: 升程段按凸轮角分扇区取样本 -> 未覆盖扇区做余弦回程过渡 ->
 *      环形高斯平滑 -> 理论廓线 ρ=rb+h -> 滚子半径法向内偏置得实际廓线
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

  /* ---------- C2 自然三次样条采样 (弦长参数化, 曲率连续) ----------
   * 折线样条(/6 贝塞尔)仅有 C1 连续, 节点处曲率跳变会以折角形式
   * 传入转角曲线 δ(s) 与凸轮廓线; 自然样条保证二阶连续, 从源头消除尖角。 */
  function splineSample(pts, step, closed) {
    var n = pts.length, i, k;
    if (n < 3) return smoothPolyline(pts, step);

    /* 闭合回路: 控制环首尾延拓一圈邻居再解自然样条, 只采样原区间。
     * 否则自然边界条件 (M0=Mn=0) 会在闭合点附近制造假曲率,
     * 以折角形式污染 δ(s) 并在凸轮缠绕平均后形成凸包。 */
    var src = pts, seg0 = 0;
    if (closed && n >= 4) {
      /* 首尾重合时不能直接复制端点 (会产生零弦长 → 方程除零),
       * 改取环上真实的相邻点作两侧延拓 */
      src = [pts[n - 2]].concat(pts.slice(0), [pts[1]]);
      seg0 = 1;                                   // 跳过延拓段
    }
    var m = src.length;

    /* 弦长节点参数 */
    var t = new Float64Array(m);
    for (i = 1; i < m; i++) {
      t[i] = t[i - 1] + Math.hypot(src[i].x - src[i - 1].x, src[i].y - src[i - 1].y);
    }
    if (!(t[m - 1] > 0)) return smoothPolyline(pts, step);

    /* 追赶法解三对角方程求二阶导 M (自然边界 M0 = Mm−1 = 0) */
    function secondDeriv(val) {
      var M = new Float64Array(m);
      if (m === 3) {                       // 三点: 直接解一个方程
        var h0 = t[1] - t[0], h1 = t[2] - t[1];
        M[1] = 6 * ((val[2] - val[1]) / h1 - (val[1] - val[0]) / h0) / (h0 + h1);
        return M;
      }
      var a = new Float64Array(m), b = new Float64Array(m),
          c = new Float64Array(m), d = new Float64Array(m);
      for (i = 1; i < m - 1; i++) {
        a[i] = t[i] - t[i - 1];
        b[i] = 2 * (t[i + 1] - t[i - 1]);
        c[i] = t[i + 1] - t[i];
        d[i] = 6 * ((val[i + 1] - val[i]) / (t[i + 1] - t[i]) -
                    (val[i] - val[i - 1]) / (t[i] - t[i - 1]));
      }
      for (i = 2; i < m - 1; i++) {
        var mm = a[i] / b[i - 1];
        b[i] -= mm * c[i - 1];
        d[i] -= mm * d[i - 1];
      }
      M[m - 2] = d[m - 2] / b[m - 2];
      for (i = m - 3; i >= 1; i--) M[i] = (d[i] - c[i] * M[i + 1]) / b[i];
      return M;
    }
    var Mx = secondDeriv(Float64Array.from(src, function (p) { return p.x; }));
    var My = secondDeriv(Float64Array.from(src, function (p) { return p.y; }));

    /* 逐段近似等弧长采样:
     * S(u) = A·P₀ + B·P₁ + [(A³−A)·M₀ + (B³−B)·M₁]·h²/6,
     * A = (h−u)/h, B = u/h */
    var out = [];
    var segLast = closed ? m - 2 : m - 1;         // 闭合时跳过末尾延拓段
    for (var seg = seg0; seg < segLast; seg++) {
      var h = t[seg + 1] - t[seg];
      if (!(h > 0)) continue;
      var steps = Math.max(12, Math.ceil(h / Math.max(step || 4, 0.5)));
      for (k = 0; k < steps; k++) {
        var u = k / steps * h;
        var A = (h - u) / h, B = u / h;
        var ca = (A * A * A - A) * h * h / 6, cb = (B * B * B - B) * h * h / 6;
        out.push({
          x: A * src[seg].x + B * src[seg + 1].x + ca * Mx[seg] + cb * Mx[seg + 1],
          y: A * src[seg].y + B * src[seg + 1].y + ca * My[seg] + cb * My[seg + 1]
        });
      }
    }
    out.push({ x: pts[n - 1].x, y: pts[n - 1].y });
    return out;
  }

  /* ---------- 参考路径: 弧长表 s 与切向角 ψ ---------- */
  function buildPath(ctrlPts, step) {
    /* 闭合检测: 控制多边形首尾重合 (允许 ≤5mm 容差) */
    var a0 = ctrlPts[0], az = ctrlPts[ctrlPts.length - 1];
    var closed = ctrlPts.length >= 4 &&
                 Math.hypot(az.x - a0.x, az.y - a0.y) <= 5;
    var pts = splineSample(ctrlPts, step || 3, closed);
    var n = pts.length, i;
    var s = new Float64Array(n), psi = new Float64Array(n);
    for (i = 1; i < n; i++) {
      s[i] = s[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
    /* 闭合时首尾样本几乎重合 → 切向角按环形取中心差分, 消除端点假转角 */
    var wrap = closed && Math.hypot(pts[n - 1].x - pts[0].x, pts[n - 1].y - pts[0].y) < 8;
    for (i = 0; i < n; i++) {
      var ia = wrap ? (i - 1 + n) % n : Math.max(i - 1, 0);
      var ib = wrap ? (i + 1) % n : Math.min(i + 1, n - 1);
      psi[i] = Math.atan2(pts[ib].y - pts[ia].y, pts[ib].x - pts[ia].x);
    }
    return { pts: pts, s: s, psi: psi, n: n, length: s[n - 1],
             closed: wrap, openLen: s[n - 1] };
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
      /* 三次 Hermite 过渡, 匹配两端一阶导数 (C1 连续):
       * 余弦过渡两端切线恒为 0, 与升程端斜率不符会留下折角
       * → 转角/廓线出现尖点, 法向偏置后自交回折 */
      var dA = hw[lastBin] - hw[(lastBin - 1 + NB) % NB];      // 每 bin 导数
      var dB = hw[(firstBin + 1) % NB] - hw[firstBin];
      for (var m = 1; m < gapLen; m++) {
        var f = m / gapLen;
        var f2 = f * f, f3 = f2 * f;
        hw[(lastBin + m) % NB] =
          (2 * f3 - 3 * f2 + 1) * vA + (-2 * f3 + 3 * f2) * vB +
          (f3 - 2 * f2 + f) * dA * gapLen + (f3 - f2) * dB * gapLen;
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
   * 传动比 i 与 主动轮直径 D 均为用户自由输入:
   *   凸轮总转角 θ_total = 2S/(D·i) ⟺ i = (S/πD)/(θ_total/360°)
   * 按目标总转角 θmax(prm.cmax, °) 所需传动比 iReq 一并返回,
   * 供界面提示/一键填入 (凸轮总转角 < 360° ⟺ i > S/(πD)·360/θmax … 由 UI 校验)。 */
  function analyze(prm, checkpoints) {
    var ctrl = [];
    (checkpoints || []).forEach(function (p) {
      if (Number.isFinite(p.x) && Number.isFinite(p.y)) ctrl.push({ x: p.x, y: p.y });
    });
    if (ctrl.length < 1) ctrl.push({ x: 0, y: 0 });                      // 兜底
    if (ctrl.length < 2) ctrl.push({ x: ctrl[0].x + 300, y: ctrl[0].y });

    var filt = [ctrl[0]];
    for (var i = 1; i < ctrl.length; i++) {
      var q = filt[filt.length - 1];
      if (Math.hypot(ctrl[i].x - q.x, ctrl[i].y - q.y) > 1) filt.push(ctrl[i]);
    }

    var path = buildPath(filt, 2);
    var L = Math.max(30, Math.abs(Number(prm.dw_x) || 200));            // 轴距
    var sa = steeringAngles(path, L);   // 初始航向 β₀ = ψ₀ (路径起点切线, d0=0)
    var n = path.n, j;

    var e = Number(prm.e) || 0;
    var h = new Float64Array(n);
    for (j = 0; j < n; j++) h[j] = Math.tan(sa.delta[j]) * e;           // 平推型推程

    var D = Math.max(1, Number(prm.D) || 100);
    var ir = Math.max(1e-6, Number(prm.i) || 1);          // 传动比: 用户自由输入
    var cmaxDeg = Math.min(Math.max(Number(prm.cmax) || 300, 10), 359);
    var iReq = path.length / (Math.PI * D) / (cmaxDeg / 360);   // 按 θmax 目标所需传动比
    var theta = new Float64Array(n);
    for (j = 0; j < n; j++) theta[j] = 2 * path.s[j] / (D * ir);        // 凸轮角 rad

    var cam = buildCam(theta, h,
      Math.max(2, (Number(prm.db) || 40) / 2),
      Math.max(0.5, Number(prm.rr) || 8),
      prm.cartype);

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
      iEff: ir, iReq: iReq,
      stats: {
        length: path.length, segs: n,
        deltaMaxDeg: dMax * DEG,
        camRevs: (theta[n - 1]) / TAU,
        camAngleDeg: (theta[n - 1]) / TAU * 360,
        hMin: hMin, hMax: hMax,
        paMax: cam.paMax,
        rhoMin: cam.rhoMin, rhoMax: cam.rhoMax,
        rhoCurvMin: cam.rhoCurvMin, selfInt: cam.selfInt,
        minTurn: minTurn, trajQ: trajQ
      }
    };
  }

  return {
    TAU: TAU, DEG: DEG, wrapPi: wrapPi,
    smoothPolyline: smoothPolyline, splineSample: splineSample,
    buildPath: buildPath, steeringAngles: steeringAngles,
    tracePoint: tracePoint, trackQuality: trackQuality,
    buildCam: buildCam, analyze: analyze
  };
});
