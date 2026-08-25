/* ============================================================
 * 小车凸轮设计与运动分析软件 —— 计算内核 (无 DOM 依赖, 可被 Node 测试)
 *
 * 运动学模型:
 *   1. 打卡点序列 -> C2 自然三次样条(弦长参数化) -> 参考路径 (前轮轨迹);
 *      第 1 个打卡点即发车点, 初始航向取路径起点切线 ψ₀ (起步零转角)
 *      (曲率连续, 避免折线样条节点处的曲率跳变传入转角/凸轮);
 *      首尾恰为同一点时仍按开路径处理 (发车点→末点, 不做环形闭合)
 *   1b. 方案A 急弯外扩 (relaxCurvature): 最小转弯半径 < rmin 的弯道
 *      沿外侧法向迭代外扩直至曲率达标, 再做等弧长重采样 ——
 *      目标: 任意点曲率尽量小 (≤ 1/rmin) 的前提下路径最短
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
  /* 由已采样的点列构建路径对象 (开路径: 首尾不按环形取切向) */
  function finishPath(pts, closed) {
    var n = pts.length, i;
    var s = new Float64Array(n), psi = new Float64Array(n);
    for (i = 1; i < n; i++) {
      s[i] = s[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
    /* 切向角取中心差分; 仅真正闭合时按环形索引, 首尾同点但视作
     * 开路径 (发车点→末点) 时用线性差分即可 */
    var wrap = closed && Math.hypot(pts[n - 1].x - pts[0].x, pts[n - 1].y - pts[0].y) < 8;
    for (i = 0; i < n; i++) {
      var ia = wrap ? (i - 1 + n) % n : Math.max(i - 1, 0);
      var ib = wrap ? (i + 1) % n : Math.min(i + 1, n - 1);
      psi[i] = Math.atan2(pts[ib].y - pts[ia].y, pts[ib].x - pts[ia].x);
    }
    return { pts: pts, s: s, psi: psi, n: n, length: s[n - 1],
             closed: wrap, openLen: s[n - 1] };
  }

  function buildPath(ctrlPts, step, opts) {
    /* 闭合检测: 控制多边形首尾重合 (允许 ≤5mm 容差);
     * opts.forceOpen=true 时无条件按开路径 (首尾恰为同一点也算开) */
    var forceOpen = opts && opts.forceOpen;
    var a0 = ctrlPts[0], az = ctrlPts[ctrlPts.length - 1];
    var closed = !forceOpen && ctrlPts.length >= 4 &&
                 Math.hypot(az.x - a0.x, az.y - a0.y) <= 5;
    var pts = splineSample(ctrlPts, step || 3, closed);
    return finishPath(pts, closed);
  }

  /* ---------- 三点外接圆: 离散曲率半径与圆心 ----------
   * 返回 {rho, cx, cy}; 三点近共线时返回 null (视为直线) */
  function circCenter(a, b, c) {
    var ax = b.x - a.x, ay = b.y - a.y;
    var bx = c.x - a.x, by = c.y - a.y;
    var cross = ax * by - ay * bx;
    if (Math.abs(cross) < 1e-9) return null;
    var l1 = ax * ax + ay * ay;
    var l3 = bx * bx + by * by;
    var u = (by * l1 - ay * l3) / (2 * cross);
    var v = (ax * l3 - bx * l1) / (2 * cross);
    var rho = Math.hypot(u, v);
    if (rho < 1e-6) return null;
    return { rho: rho, cx: a.x + u, cy: a.y + v };
  }

  /* ---------- 方案A: 急弯外扩 (最小转弯半径约束) ----------
   * 把 ρ < rmin 的急弯段替换为"直-圆-直"结构:
   *   直线 1 (沿入弯切线, 长 L1) + 半径 rmin 圆弧 (圆心在弯道
   *   外侧, 扫过总转角 d) + 直线 2 (沿出弯切线, 长 L2)
   * 曲率严格 ≤ 1/rmin (圆弧段恰为 1/rmin, 直线段为 0), 且与
   * 两侧原路径 C1 连续。替换区两端 (A/B) 选取在曲率已安全
   * (ρ ≥ 1.3·rmin) 的位置, M 逐步放大直到几何可行 (L1,L2>0)。
   * 对所有超限簇迭代执行, 直到全部 ρ ≥ rmin 或达到轮数上限。
   * opts: span(宏观曲率窗口, 默认15点≈30mm) maxRound(默认10) */
  function relaxCurvature(pts, rmin, opts) {
    var n = pts.length;
    if (n < 10 || !(rmin > 0)) return pts;
    var span = (opts && opts.span) || 15;
    var maxRound = (opts && opts.maxRound) || 10;
    var work = pts.slice();

    function tangentAt(i) {
      var a2 = Math.max(0, i - 1), b2 = Math.min(work.length - 1, i + 1);
      return Math.atan2(work[b2].y - work[a2].y, work[b2].x - work[a2].x);
    }
    function rhoAt(i) {
      var w = span;
      var c2 = circCenter(work[i - w], work[i], work[i + w]);
      return c2 ? c2.rho : Infinity;
    }
    function findClusters() {
      var bad = new Array(work.length).fill(0);
      for (var i = span; i < work.length - span; i++) {
        if (rhoAt(i) < rmin) bad[i] = 1;
      }
      var segs = [], a2 = -1;
      for (i = 0; i <= work.length; i++) {
        if (bad[i] && a2 < 0) a2 = i;
        if ((!bad[i] || i === work.length) && a2 >= 0) {
          /* 只处理真实急弯簇: 长度 > 2·span (拼接处的伪微簇忽略) */
          if (i - a2 > span * 2) segs.push([a2, i - 1]);
          a2 = -1;
        }
      }
      /* 按最严重 (簇内最小 ρ) 排序 */
      segs.sort(function (s1, s2) {
        var m1 = Infinity, m2 = Infinity, j;
        for (j = Math.max(span, s1[0]); j <= Math.min(s1[1], work.length - span - 1); j++) {
          var c1 = circCenter(work[j - span], work[j], work[j + span]);
          if (c1 && c1.rho < m1) m1 = c1.rho;
        }
        for (j = Math.max(span, s2[0]); j <= Math.min(s2[1], work.length - span - 1); j++) {
          var c2 = circCenter(work[j - span], work[j], work[j + span]);
          if (c2 && c2.rho < m2) m2 = c2.rho;
        }
        return m1 - m2;
      });
      return segs;
    }
    /* 直-圆-直替换一个簇 [a..b], 返回新点列或 null */
    function filletOne(a2, b2) {
      var N = work.length;
      for (var M = 40; M <= 700; M += 20) {
        var ia = a2 - M, ib = b2 + M;
        if (ia < 3 || ib >= N - 3) break;
        if (!(rhoAt(ia) >= rmin * 1.3 && rhoAt(ib) >= rmin * 1.3)) continue;
        var A = work[ia], B = work[ib];
        var tA = tangentAt(ia), tB = tangentAt(ib);
        var d = tB - tA;
        while (d > Math.PI) d -= TAU; while (d < -Math.PI) d += TAU;
        if (Math.abs(d) < 0.01 || Math.abs(d) > Math.PI * 0.95) continue;
        var side = d > 0 ? 1 : -1;
        var ca = Math.cos(tA), sa = Math.sin(tA), cb = Math.cos(tB), sb = Math.sin(tB);
        var nAx = -sa * side, nAy = ca * side;
        var rnx = nAx * Math.cos(d) - nAy * Math.sin(d);
        var rny = nAx * Math.sin(d) + nAy * Math.cos(d);
        var ex = B.x - A.x - rmin * (nAx - rnx), ey = B.y - A.y - rmin * (nAy - rny);
        var det = ca * sb - sa * cb;
        if (Math.abs(det) < 1e-9) continue;
        var L1 = (ex * sb - ey * cb) / det, L2 = (ca * ey - sa * ex) / det;
        if (L1 < 2 || L2 < 2) continue;
        var C1 = { x: A.x + ca * L1, y: A.y + sa * L1 };
        var C2 = { x: B.x - cb * L2, y: B.y - sb * L2 };
        var Ox = C1.x + rmin * nAx, Oy = C1.y + rmin * nAy;
        var ang1 = Math.atan2(C1.y - Oy, C1.x - Ox), ang2 = Math.atan2(C2.y - Oy, C2.x - Ox);
        var da = ang2 - ang1;
        while (da > Math.PI) da -= TAU; while (da < -Math.PI) da += TAU;
        if (Math.sign(da) !== Math.sign(d) || Math.abs(da) < 0.01) continue;
        var head = [{ x: A.x, y: A.y }];
        var hlen = Math.hypot(C1.x - A.x, C1.y - A.y);
        var k;
        for (k = 1; k * 2 < hlen; k++) head.push({ x: A.x + ca * 2 * k, y: A.y + sa * 2 * k });
        head.push({ x: C1.x, y: C1.y });
        var cnt = Math.max(1, Math.ceil(Math.abs(da) * rmin / 2));
        var arc = [];
        for (k = 0; k < cnt; k++) {
          var ag = ang1 + da * k / cnt;
          arc.push({ x: Ox + rmin * Math.cos(ag), y: Oy + rmin * Math.sin(ag) });
        }
        arc.push({ x: C2.x, y: C2.y });
        var tail = [{ x: C2.x, y: C2.y }];
        var tlen = Math.hypot(B.x - C2.x, B.y - C2.y);
        for (k = 1; k * 2 < tlen; k++) tail.push({ x: C2.x + cb * 2 * k, y: C2.y + sb * 2 * k });
        tail.push({ x: B.x, y: B.y });
        return work.slice(0, ia).concat(head, arc.slice(1), tail.slice(1), work.slice(ib + 1));
      }
      return null;
    }

    /* 每一轮: 按严重度依次处理所有簇, 单个失败跳过继续, 
       * 处理成功后重扫簇 (索引变化) */
    for (var rnd = 0; rnd < maxRound; rnd++) {
      var segs = findClusters();
      if (!segs.length) break;
      var done = false;
      for (var si = 0; si < segs.length && !done; si++) {
        var out = filletOne(segs[si][0], segs[si][1]);
        if (out) { work = out; done = true; }
      }
      if (!done) break;   /* 本轮无任何簇可替换 → 停止 */
    }
    return work;
  }

  /* ---------- 等弧长重采样 (对稠密点列按固定步长取样本) ---------- */
  function resampleUniform(pts, step) {
    var n = pts.length;
    if (n < 3) return pts.map(function (p) { return { x: p.x, y: p.y }; });
    var seg = new Float64Array(n);
    var i;
    for (i = 1; i < n; i++) {
      seg[i] = seg[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
    var L = seg[n - 1], out = [], j = 0, s = 0;
    while (s < L - 1e-9) {
      while (j < n - 2 && seg[j + 1] < s) j++;
      var h = seg[j + 1] - seg[j];
      var t = h > 1e-9 ? (s - seg[j]) / h : 0;
      out.push({
        x: pts[j].x + (pts[j + 1].x - pts[j].x) * t,
        y: pts[j].y + (pts[j + 1].y - pts[j].y) * t
      });
      s += Math.max(step || 2, 0.5);
    }
    out.push({ x: pts[n - 1].x, y: pts[n - 1].y });
    return out;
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

    /* 路径构建 (开路径: 首尾恰为同一点也只按 发车点→末点 处理):
     *   1. C2 自然三次样条插值 (≈2mm 近似等弧长采样)
     *   2. 方案A 迭代外扩: 最小转弯半径 < rmin 的急弯沿外侧法向外扩,
     *      逐轮重算曲率直到全部达标 (ρ≥rmin 或迭代上限)
     *   3. 等弧长重采样, 保证下游 δ(s)/凸轮 θ=2s/(D·i) 的均匀弧长参数
     * rmin: prm.rmin (mm), 默认 150 —— 可视为"最大曲率界限"的倒数 */
    /* 路径算法选择 (prm.pathMode):
     *   'relax' (默认) — 插值 → 方案A急弯外扩 → 等弧长重采样
     *   'spline'       — 原算法: 插值后直接重采样, 不做外扩 */
    var rawPath = buildPath(filt, 2, { forceOpen: true });
    var useRelax = prm.pathMode !== 'spline' && prm.pathMode !== 'fillet';
    var rmin = Number(prm.rmin) > 10 ? Number(prm.rmin) : 150;
    var path;
    if (useRelax) {
      var relaxed = relaxCurvature(rawPath.pts, rmin, {});
      path = finishPath(resampleUniform(relaxed, 2), false);
    } else {
      path = resampleUniform(rawPath.pts, 2);
      path = finishPath(path, false);
    }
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

    /* 外扩后实际最小转弯半径 (路径点列) 与 打卡点对路径的偏差 */
    var pathRhoMin = Infinity;
    for (var pi = 8; pi < path.pts.length - 8; pi++) {
      var cc = circCenter(path.pts[pi - 8], path.pts[pi], path.pts[pi + 8]);
      if (cc && cc.rho < pathRhoMin) pathRhoMin = cc.rho;
    }
    var maxDev = 0;
    for (var ci = 0; ci < filt.length; ci++) {
      var bd = Infinity;
      for (var pj = 1; pj < path.pts.length; pj++) {
        var vx = path.pts[pj].x - path.pts[pj - 1].x;
        var vy = path.pts[pj].y - path.pts[pj - 1].y;
        var wx = filt[ci].x - path.pts[pj - 1].x;
        var wy = filt[ci].y - path.pts[pj - 1].y;
        var tl = Math.max(1e-9, vx * vx + vy * vy);
        var t = clamp((wx * vx + wy * vy) / tl, 0, 1);
        var dist = Math.hypot(wx - vx * t, wy - vy * t);
        if (dist < bd) bd = dist;
      }
      if (bd > maxDev) maxDev = bd;
    }

    return {
      path: path, beta: sa.beta, delta: sa.delta, h: h, theta: theta,
      cam: cam, traj: traj, trajQ: trajQ,
      checkpoints: filt.slice(1),
      iEff: ir, iReq: iReq,
      relax: { rmin: useRelax ? rmin : 0, pathRhoMin: pathRhoMin,
               achieved: !useRelax || pathRhoMin >= rmin - 0.5, maxCheckpointDev: maxDev,
               enabled: useRelax },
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
    buildPath: buildPath, finishPath: finishPath,
    circCenter: circCenter, relaxCurvature: relaxCurvature,
    resampleUniform: resampleUniform,
    steeringAngles: steeringAngles,
    tracePoint: tracePoint, trackQuality: trackQuality,
    buildCam: buildCam, analyze: analyze,
    relaxCurvature: relaxCurvature, resampleUniform: resampleUniform
  };
});
