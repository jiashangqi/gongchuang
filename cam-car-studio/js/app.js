/* ============================================================
 * 小车凸轮设计与运动分析软件 —— 界面逻辑与绘制
 * ============================================================ */
(function () {
  'use strict';
  var E = window.CamEngine;

  /* ---------------- 全局错误可见化 ---------------- */
  window.addEventListener('error', function (ev) {
    var box = document.getElementById('errbox');
    box.classList.remove('hidden');
    box.textContent = '运行错误: ' + ev.message + ' @' + (ev.lineno || '?');
  });

  function $(id) { return document.getElementById(id); }
  function fmt(v, d) {
    if (v === undefined || v === null || !isFinite(v)) return '—';
    return Number(v).toFixed(d === undefined ? 1 : d);
  }
  function debounce(fn, ms) {
    var t = null;
    return function () {
      clearTimeout(t);
      var args = arguments, self = this;
      t = setTimeout(function () { fn.apply(self, args); }, ms);
    };
  }

  /* ---------------- 默认数据 ---------------- */
  var DEFAULT_PARAMS = {
    bd_l: 360, bd_w: 280, cartype: 'flat',
    D: 130, i: 38, e: 22, B: 16, db: 160, rr: 3,
    dw_x: -105, dw_y: -72.05,
    dn_x: -105, dn_y: 110.8,
    rd_x: 0, rd_y: 20
  };
  var DEFAULT_POINTS = [
    // 闭合体育场回路: 直线 + 双 180° 圆帽 (节点每 15°, 切点处无假拐角)
    // 第 1 个点即发车点 (1300,0): 沿路径切线自动出发, 末点返回发车点构成闭环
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
  var PARAM_IDS = Object.keys(DEFAULT_PARAMS);

  var params = Object.assign({}, DEFAULT_PARAMS);
  var points = DEFAULT_POINTS.map(function (p) { return { x: p.x, y: p.y }; });
  var selIdx = -1;
  var R = null;                    // 分析结果
  var showGrid = true, showLegend = true;
  var zoomMode = 'fit';            // 'fit' | '1:1'
  var pathView = null;             // 记录中央视图变换供坐标读数

  /* ---------------- 参数读写 ---------------- */
  function readParams() {
    PARAM_IDS.forEach(function (k) {
      var el = $('p_' + k);
      if (!el) return;
      if (el.tagName === 'SELECT') { params[k] = el.value; return; }
      var v = parseFloat(el.value);
      if (isFinite(v)) params[k] = v;
    });
    return params;
  }
  function syncUI() {
    PARAM_IDS.forEach(function (k) {
      var el = $('p_' + k);
      if (el) el.value = params[k];
    });
  }

  /* ---------------- 打卡点表格 ---------------- */
  function rebuildPointTable() {
    var tb = $('ptBody');
    tb.innerHTML = '';
    points.forEach(function (p, idx) {
      var tr = document.createElement('tr');
      if (idx === selIdx) tr.className = 'sel';

      var td0 = document.createElement('td');
      td0.textContent = String(idx + 1);

      var td1 = document.createElement('td'), i1 = mkNumInput(p.x, 10);
      var td2 = document.createElement('td'), i2 = mkNumInput(p.y, 10);
      i1.addEventListener('input', function () {
        var v = parseFloat(i1.value); if (isFinite(v)) p.x = v; scheduleCalc();
      });
      i2.addEventListener('input', function () {
        var v = parseFloat(i2.value); if (isFinite(v)) p.y = v; scheduleCalc();
      });
      td1.appendChild(i1); td2.appendChild(i2);

      var td3 = document.createElement('td');
      var bd = document.createElement('button');
      bd.className = 'pdel'; bd.textContent = '✕'; bd.title = '删除该点';
      bd.addEventListener('click', function (ev) {
        ev.stopPropagation();
        points.splice(idx, 1);
        if (selIdx === idx) selIdx = -1;
        rebuildPointTable(); scheduleCalc();
      });
      td3.appendChild(bd);

      tr.addEventListener('click', function () {
        selIdx = (selIdx === idx ? -1 : idx);
        Array.prototype.forEach.call(tb.children, function (r) { r.classList.remove('sel'); });
        if (selIdx >= 0) tr.classList.add('sel');
        drawAll();
      });

      tr.appendChild(td0); tr.appendChild(td1); tr.appendChild(td2); tr.appendChild(td3);
      tb.appendChild(tr);
    });
    $('ptCount').textContent = points.length ? ('共 ' + points.length + ' 点') : '';
  }
  function mkNumInput(v, step) {
    var inp = document.createElement('input');
    inp.type = 'number'; inp.step = String(step); inp.value = String(v);
    return inp;
  }

  /* ============================ 绘制基础 ============================ */
  function prep(cv) {
    var r = cv.getBoundingClientRect();
    var dpr = window.devicePixelRatio || 1;
    var w = Math.max(50, Math.round(r.width)), h = Math.max(40, Math.round(r.height));
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
      cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
    }
    var ctx = cv.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx: ctx, w: w, h: h };
  }

  function niceStep(raw) {
    var p = Math.pow(10, Math.floor(Math.log10(Math.max(raw, 1e-9))));
    var r = raw / p;
    return (r < 1.5 ? 1 : r < 3.5 ? 2 : r < 7.5 ? 5 : 10) * p;
  }
  function trimNum(v, step) {
    var d = Math.max(0, Math.min(3, -Math.floor(Math.log10(step || 1))));
    var s = Number(v).toFixed(d);
    if (s.indexOf('.') >= 0) s = s.replace(/0+$/, '').replace(/\.$/, '');
    return s;
  }
  function setDash(ctx, dash) { ctx.setLineDash(dash || []); }

  /* ============================ 中央路径图 ============================ */
  var TRAJ_STYLE = [
    { key: 'front', label: '前轮轨迹', color: '#111111', width: 2.6, dash: [] },
    { key: 'reader', label: '读卡器轨迹', color: '#8e24aa', width: 2.0, dash: [] },
    { key: 'drive', label: '主动轮轨迹', color: '#e53935', width: 2.0, dash: [] },
    { key: 'driven', label: '从动轮轨迹', color: '#00897b', width: 2.0, dash: [] }
  ];

  function drawPath() {
    var cv = $('cvPath');
    var P = prep(cv), ctx = P.ctx, w = P.w, h = P.h;
    ctx.fillStyle = '#ffffff'; ctx.fillRect(0, 0, w, h);
    if (!R) return;

    /* --- 视野范围 --- */
    var minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
    function eat(t) {
      for (var i = 0; i < t.length; i++) {
        var x = t[i].x, y = t[i].y;
        if (x < minX) minX = x; if (x > maxX) maxX = x;
        if (y < minY) minY = y; if (y > maxY) maxY = y;
      }
    }
    eat(R.traj.front); eat(R.traj.reader); eat(R.traj.drive); eat(R.traj.driven);
    points.forEach(function (p) {
      if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
    });
    var padL = 46, padR = 16, padT = 34, padB = 42;
    var bw = Math.max(maxX - minX, 100), bh = Math.max(maxY - minY, 100);
    var cxw = (minX + maxX) / 2, cyw = (minY + maxY) / 2;

    var sc;
    if (zoomMode === '1:1') sc = 1;
    else sc = Math.min((w - padL - padR) / bw, (h - padT - padB) / bh);
    sc = Math.min(sc, 4);
    var ox = w / 2 - cxw * sc, oy = h / 2 + cyw * sc;
    pathView = { sc: sc, ox: ox, oy: oy };
    function X(x) { return ox + x * sc; }
    function Y(y) { return oy - y * sc; }

    /* --- 栅格 --- */
    var step = niceStep(85 / sc);
    ctx.lineWidth = 1;
    var gx0 = Math.floor(((0 - ox) / sc) / step) * step;
    var gx1 = ((w - ox) / sc);
    var gy1 = (oy / sc);
    var gy0 = ((h - oy) / sc);
    var xi, yi, sx, sy, isMajor;
    if (showGrid) {
      for (xi = gx0; xi <= gx1; xi += step) {
        sx = X(xi); if (sx < 0 || sx > w) continue;
        isMajor = Math.abs(xi / step / 5 - Math.round(xi / step / 5)) < 1e-6;
        ctx.strokeStyle = isMajor ? '#dedede' : '#f1f1f1';
        ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, h); ctx.stroke();
      }
      for (yi = gy0; yi <= gy1; yi += step) {
        sy = Y(yi); if (sy < 0 || sy > h) continue;
        isMajor = Math.abs(yi / step / 5 - Math.round(yi / step / 5)) < 1e-6;
        ctx.strokeStyle = isMajor ? '#dedede' : '#f1f1f1';
        ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(w, sy); ctx.stroke();
      }
      /* 刻度标注 */
      ctx.fillStyle = '#8b959e'; ctx.font = '10px Consolas, monospace';
      for (xi = gx0; xi <= gx1; xi += step) {
        sx = X(xi); if (sx < 0 || sx > w) continue;
        isMajor = Math.abs(xi / step / 5 - Math.round(xi / step / 5)) < 1e-6;
        if (isMajor) ctx.fillText(trimNum(xi, step), sx + 2, h - padB + 26);
      }
      ctx.textAlign = 'right';
      for (yi = gy0; yi <= gy1; yi += step) {
        sy = Y(yi); if (sy < 0 || sy > h) continue;
        isMajor = Math.abs(yi / step / 5 - Math.round(yi / step / 5)) < 1e-6;
        if (isMajor) ctx.fillText(trimNum(yi, step), padL - 6, sy + 3);
      }
      ctx.textAlign = 'left';
      ctx.fillStyle = '#98a2ab';
      ctx.fillText('X/mm', w - 44, h - padB + 26);
      ctx.save(); ctx.translate(12, padT + 4); ctx.rotate(-Math.PI / 2);
      ctx.fillText('Y/mm', 0, 0); ctx.restore();
    }
    /* 坐标轴 */
    ctx.strokeStyle = '#9aa4ad'; ctx.lineWidth = 1.3;
    if (X(0) > 0 && X(0) < w) { ctx.beginPath(); ctx.moveTo(X(0), 0); ctx.lineTo(X(0), h); ctx.stroke(); }
    if (Y(0) > 0 && Y(0) < h) { ctx.beginPath(); ctx.moveTo(0, Y(0)); ctx.lineTo(w, Y(0)); ctx.stroke(); }

    /* --- 发车姿态: 前轮/主动轮/从动轮/读卡器 用彩色圆点标出 --- */
    var f0 = R.traj.front[0];
    drawCarPose(0, true, X, Y, sc, ctx);

    /* 发车方向箭头: 算法自动确定 = 路径起点切线 ψ₀ */
    var dirA = R.path.psi[0];
    ctx.strokeStyle = '#2e7d32'; ctx.fillStyle = '#2e7d32'; ctx.lineWidth = 1.6; ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(X(f0.x), Y(f0.y));
    ctx.lineTo(X(f0.x) + 42 * Math.cos(dirA), Y(f0.y) - 42 * Math.sin(dirA));
    ctx.stroke();
    (function arrow(ax, ay, ang) {
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(ax - 9 * Math.cos(ang - .4), ay - 9 * Math.sin(ang - .4));
      ctx.lineTo(ax - 9 * Math.cos(ang + .4), ay - 9 * Math.sin(ang + .4));
      ctx.closePath(); ctx.fill();
    })(X(f0.x) + 42 * Math.cos(dirA), Y(f0.y) - 42 * Math.sin(dirA), dirA);
    ctx.fillStyle = '#2e7d32';
    ctx.font = '11px "Microsoft YaHei", sans-serif';
    ctx.fillText('发车点', X(f0.x) + 6, Y(f0.y) + 15);

    /* --- 轨迹曲线 (实线, 不同颜色; 白衬底提高交叠处可辨识度) --- */
    var CKEY = {};
    TRAJ_STYLE.forEach(function (st) { CKEY[st.key] = st.color; });
    /* 动画进度: 轨迹从发车点开始逐步生成 */
    var nf = R.traj.front.length;
    var visN = nf;
    if (anim) visN = Math.max(1, Math.min(nf, Math.round(anim.p * (nf - 1)) + 1));
    function strokeTrajN(t, vn) {
      ctx.beginPath();
      for (var i = 0; i < vn && i < t.length; i++) {
        var px2 = X(t[i].x), py2 = Y(t[i].y);
        if (i === 0) ctx.moveTo(px2, py2); else ctx.lineTo(px2, py2);
      }
      ctx.stroke();
    }
    ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    TRAJ_STYLE.forEach(function (st) {
      var t = R.traj[st.key];
      ctx.strokeStyle = 'rgba(255,255,255,.8)';
      ctx.lineWidth = st.width + 2.6; setDash(ctx, []);
      strokeTrajN(t, visN);
      ctx.strokeStyle = st.color; ctx.lineWidth = st.width; setDash(ctx, st.dash);
      strokeTrajN(t, visN);
    });
    setDash(ctx, []);

    /* 动画中未走路径: 淡灰引导线 (仅前轮设计路径) */
    if (anim && visN < nf) {
      var gt = R.traj.front, sti = Math.max(0, visN - 1);
      ctx.strokeStyle = 'rgba(120,128,136,.35)'; ctx.lineWidth = 1.1; setDash(ctx, []);
      ctx.beginPath();
      for (var gi = sti; gi < nf; gi++) {
        if (gi === sti) ctx.moveTo(X(gt[gi].x), Y(gt[gi].y));
        else ctx.lineTo(X(gt[gi].x), Y(gt[gi].y));
      }
      ctx.stroke();
    }

    /* 行进方向箭头 (沿已生成的前轮轨迹) */
    (function drawDirArrows() {
      var t = R.traj.front, n2 = t.length;
      var ln2 = anim ? Math.max(2, visN) : n2;
      [0.16, 0.42, 0.68, 0.9].forEach(function (f) {
        if (ln2 < 3) return;                     // 已走距离太短时不画箭头
        var i = Math.min(Math.max(1, Math.round(f * (ln2 - 1))), ln2 - 2);
        ctx.save();
        ctx.translate(X(t[i].x), Y(t[i].y));
        ctx.rotate(Math.atan2(-(t[i + 1].y - t[i - 1].y), t[i + 1].x - t[i - 1].x));
        ctx.beginPath();
        ctx.moveTo(7.5, 0); ctx.lineTo(-5, 5); ctx.lineTo(-5, -5);
        ctx.closePath();
        ctx.fillStyle = '#111'; ctx.fill();
        ctx.restore();
      });
    })();

    /* 车体刚位姿示意: 彩点与轨迹同色, 灰虚线展示各测点相对前轮的刚体位置 (动画中隐藏) */
    if (!anim) {
      [0.30, 0.62].forEach(function (f) {
        var i = Math.round(f * (R.traj.front.length - 1));
        var F = R.traj.front[i];
        ctx.strokeStyle = 'rgba(118,126,134,.6)'; ctx.lineWidth = 1;
        setDash(ctx, [3, 3]);
        ['reader', 'drive', 'driven'].forEach(function (key) {
          var q = R.traj[key][i];
          ctx.beginPath(); ctx.moveTo(X(F.x), Y(F.y)); ctx.lineTo(X(q.x), Y(q.y)); ctx.stroke();
        });
        setDash(ctx, []);
        TRAJ_STYLE.forEach(function (st) {
          var q = R.traj[st.key][i];
          ctx.beginPath(); ctx.arc(X(q.x), Y(q.y), 3.4, 0, Math.PI * 2);
          ctx.fillStyle = st.color; ctx.fill();
          ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.2; ctx.stroke();
        });
      });
    } else if (visN > 0) {
      drawCarPose(visN - 1, false, X, Y, sc, ctx);   /* 动画: 车体随轨迹行进 */
    }

    /* --- 打卡点 --- */
    ctx.font = '11px "Microsoft YaHei", sans-serif';
    points.forEach(function (p, i) {
      var sx2 = X(p.x), sy2 = Y(p.y);
      if (sx2 < -20 || sx2 > w + 20 || sy2 < -20 || sy2 > h + 20) return;
      ctx.beginPath(); ctx.arc(sx2, sy2, 6, 0, Math.PI * 2);
      ctx.fillStyle = '#fff'; ctx.fill();
      ctx.strokeStyle = '#e07b00'; ctx.lineWidth = 2; ctx.stroke();
      ctx.beginPath(); ctx.arc(sx2, sy2, 2.4, 0, Math.PI * 2);
      ctx.fillStyle = '#e07b00'; ctx.fill();
      if (i === selIdx) {
        ctx.beginPath(); ctx.arc(sx2, sy2, 11, 0, Math.PI * 2);
        ctx.strokeStyle = '#2a6ebb'; ctx.lineWidth = 1.5; ctx.stroke();
      }
      ctx.fillStyle = '#b35c00';
      ctx.fillText('P' + (i + 1), sx2 + 9, sy2 - 7);
    });

    /* --- 图例 (加大加粗, 附刚位姿说明) --- */
    if (showLegend) {
      var lh = 21, lgW = 176, lgH = lh * 4 + 27;
      var lx = w - padR - lgW - 4, ly = padT + 2;
      ctx.fillStyle = 'rgba(255,255,255,.96)';
      ctx.strokeStyle = '#c3cad1'; ctx.lineWidth = 1;
      ctx.fillRect(lx, ly, lgW, lgH);
      ctx.strokeRect(lx + .5, ly + .5, lgW, lgH);
      ctx.font = '600 12px "Microsoft YaHei", sans-serif';
      TRAJ_STYLE.forEach(function (st, i) {
        var yy = ly + 16 + i * lh;
        ctx.strokeStyle = st.color; ctx.lineWidth = Math.max(st.width, 2);
        setDash(ctx, st.dash); ctx.lineCap = 'butt';
        ctx.beginPath(); ctx.moveTo(lx + 10, yy); ctx.lineTo(lx + 54, yy); ctx.stroke();
        setDash(ctx, []); ctx.lineCap = 'round';
        ctx.fillStyle = '#222';
        ctx.fillText(st.label, lx + 62, yy + 4.5);
      });
      ctx.font = '10px "Microsoft YaHei", sans-serif';
      ctx.fillStyle = '#87919b';
      ctx.fillText('彩色圆点 = 车体刚位姿示意', lx + 12, ly + lgH - 8);
    }

    $('hudScale').textContent =
      '栅格 ' + trimNum(step, step) + ' mm · 比例 ' + sc.toFixed(2) + ' px/mm' +
      (zoomMode === '1:1' ? ' [1:1]' : '');
  }

  /* ---------- 车体姿态绘制: 前轮/主动轮/从动轮/读卡器 圆点标记 ---------- */
  function drawCarPose(idx, isStart, X, Y, sc2, ctx) {
    if (!R || !ctx) return;
    var f = R.traj.front[idx];
    if (!f) return;
    var b0 = R.beta[idx];
    ctx.save();
    ctx.translate(X(f.x), Y(f.y)); ctx.rotate(-b0);
    ctx.setLineDash([]);
    /* 底板: 以全部测点范围的几何中心定位, 自动包住 前轮/两轮/读卡器 并留边 */
    var xs = [0, params.dw_x, params.dn_x, params.rd_x];
    var minX = Math.min.apply(null, xs), maxX = Math.max.apply(null, xs);
    var maxAY = Math.max(Math.abs(params.dw_y), Math.abs(params.dn_y), Math.abs(params.rd_y));
    var cx = (minX + maxX) / 2;
    var hx = Math.max(params.bd_l / 2, (maxX - minX) / 2 + 30);   // 半长: 至少包住测点+30mm
    var hy = Math.max(params.bd_w / 2, maxAY + 30);              // 半宽
    ctx.fillStyle = 'rgba(42,107,187,.05)';
    ctx.strokeStyle = '#a9c3dd'; ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.rect((cx - hx) * sc2, -hy * sc2, hx * 2 * sc2, hy * 2 * sc2);
    ctx.fill(); ctx.stroke();
    /* 四个测点: 颜色与图例一致的实心圆点 + 白描边 */
    [
      { x: 0, y: 0, key: 'front' },
      { x: params.dw_x, y: params.dw_y, key: 'drive' },
      { x: params.dn_x, y: params.dn_y, key: 'driven' },
      { x: params.rd_x, y: params.rd_y, key: 'reader' }
    ].forEach(function (p) {
      var col = '#222';
      TRAJ_STYLE.forEach(function (st) { if (st.key === p.key) col = st.color; });
      ctx.beginPath();
      ctx.arc(p.x * sc2, p.y * sc2, isStart ? 5.2 : 4.2, 0, Math.PI * 2);
      ctx.fillStyle = col; ctx.fill();
      ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.6; ctx.stroke();
    });
    /* 车体方向标记: 灰线 = 两轮连线法向(直走方向, 车尾 -X 侧);
     * 红线箭头 = 前轮指向 ψ = 直走方向 β + 转向角 δ (前轮在 +X 即向前) */
    ctx.strokeStyle = 'rgba(100,116,136,.7)'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(-hx * 0.8 * sc2, 0); ctx.lineTo(0, 0); ctx.stroke();
    ctx.rotate(R.delta[idx]);                     // 体坐标 +X 旋转 δ → 前轮指向
    ctx.strokeStyle = '#d23430'; ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(hx * 0.8 * sc2, 0); ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(hx * 0.8 * sc2, 0); ctx.lineTo(hx * 0.8 * sc2 - 6, -3.4); ctx.lineTo(hx * 0.8 * sc2 - 6, 3.4);
    ctx.closePath(); ctx.fillStyle = '#d23430'; ctx.fill();
    ctx.restore();
    if (isStart) {
      ctx.fillStyle = '#2e7d32';
      ctx.font = '11px "Microsoft YaHei", sans-serif';
      ctx.fillText('发车点', X(f.x) + 6, Y(f.y) + 15);
    }
  }

  /* ============================ 直角坐标图通用 ============================ */
  function drawFrame(ctx, mg, w, h) {
    ctx.strokeStyle = '#b9bec4'; ctx.lineWidth = 1;
    ctx.strokeRect(mg.l + .5, mg.t + .5, w - mg.l - mg.r - 1, h - mg.t - mg.b - 1);
  }
  function axisTicks(min, max, target) {
    var span = max - min;
    if (!(span > 0)) return [];
    var stepv = niceStep(span / target);
    var out = [], v = Math.ceil(min / stepv) * stepv;
    for (; v <= max + 1e-9; v += stepv) out.push({ v: v, major: true, step: stepv });
    return out;
  }

  function drawAngleChart() {
    var cv = $('cvAngle'), P = prep(cv), ctx = P.ctx, w = P.w, h = P.h;
    ctx.fillStyle = '#fff'; ctx.fillRect(0, 0, w, h);
    if (!R) return;
    var mg = { l: 46, r: 14, t: 12, b: 36 };
    var iw = w - mg.l - mg.r, ih = h - mg.t - mg.b;
    if (iw < 60 || ih < 40) return;

    var n = R.delta.length;
    var sMax = R.stats.length;
    var dArr = new Float64Array(n);
    var dMaxAbs = 0;
    for (var i = 0; i < n; i++) {
      dArr[i] = R.delta[i] * E.DEG;
      if (Math.abs(dArr[i]) > dMaxAbs) dMaxAbs = Math.abs(dArr[i]);
    }
    var yMax = Math.max(niceStep(dMaxAbs * 1.15), 1);
    var xMax = sMax > 0 ? sMax : 1;

    function X(v) { return mg.l + v / xMax * iw; }
    function Y(v) { return mg.t + ih - (v + yMax) / (2 * yMax) * ih; }

    /* 网格 */
    ctx.lineWidth = 1;
    axisTicks(-yMax, yMax, 5).forEach(function (tk) {
      ctx.strokeStyle = Math.abs(tk.v) < 1e-9 ? '#9aa4ad' : '#ececec';
      ctx.beginPath(); ctx.moveTo(mg.l, Y(tk.v)); ctx.lineTo(mg.l + iw, Y(tk.v)); ctx.stroke();
    });
    axisTicks(0, xMax, 7).forEach(function (tk) {
      ctx.strokeStyle = tk.v < 1e-9 ? '#9aa4ad' : '#ececec';
      ctx.beginPath(); ctx.moveTo(X(tk.v), mg.t); ctx.lineTo(X(tk.v), mg.t + ih); ctx.stroke();
    });
    drawFrame(ctx, mg, w, h);

    /* 曲线 + 填充 */
    ctx.beginPath();
    for (i = 0; i < n; i++) {
      var xx = X(R.path.s[i]), yy = Y(dArr[i]);
      if (i === 0) ctx.moveTo(xx, yy); else ctx.lineTo(xx, yy);
    }
    ctx.strokeStyle = '#2a6ebb'; ctx.lineWidth = 1.8; ctx.lineJoin = 'round'; ctx.stroke();
    ctx.lineTo(X(xMax), Y(0)); ctx.lineTo(X(0), Y(0)); ctx.closePath();
    ctx.fillStyle = 'rgba(42,107,187,.08)'; ctx.fill();

    /* 峰值标注 */
    var im = 0;
    for (i = 1; i < n; i++) if (Math.abs(dArr[i]) > Math.abs(dArr[im])) im = i;
    ctx.beginPath(); ctx.arc(X(R.path.s[im]), Y(dArr[im]), 3, 0, Math.PI * 2);
    ctx.fillStyle = '#d23430'; ctx.fill();
    ctx.fillStyle = '#c0392b'; ctx.font = '10px Consolas, monospace';
    ctx.fillText('δmax=' + dArr[im].toFixed(1) + '°',
      Math.min(X(R.path.s[im]) + 6, w - mg.r - 74), Math.max(Y(dArr[im]) - 6, mg.t + 10));

    /* 刻度文字 */
    ctx.fillStyle = '#707a84'; ctx.font = '10px Consolas, monospace';
    ctx.textAlign = 'center';
    axisTicks(0, xMax, 7).forEach(function (tk) {
      ctx.fillText(trimNum(tk.v, tk.step), X(tk.v), h - mg.b + 14);
    });
    ctx.textAlign = 'right';
    axisTicks(-yMax, yMax, 5).forEach(function (tk) {
      ctx.fillText(trimNum(tk.v, tk.step), mg.l - 5, Y(tk.v) + 3);
    });
    ctx.textAlign = 'left';
    ctx.fillStyle = '#55606a'; ctx.font = '11px "Microsoft YaHei", sans-serif';
    ctx.textAlign = 'right'; ctx.fillText('路径/mm', w - mg.r, h - 6);
    ctx.save(); ctx.translate(12, mg.t + 4); ctx.rotate(-Math.PI / 2);
    ctx.fillText('转角/(°)', 0, 0); ctx.restore();
    ctx.textAlign = 'left';
  }

  /* ============================ 凸轮轮廓图 ============================ */
  function drawCamView() {
    var cv = $('cvCam'), P = prep(cv), ctx = P.ctx, w = P.w, h = P.h;
    ctx.fillStyle = '#fff'; ctx.fillRect(0, 0, w, h);
    if (!R) return;

    var cam = R.cam, rr = params.rr, rb = params.db / 2;
    var Rout = Math.max(cam.rhoMax + rr * 1.8, rb * 1.6);
    var sc = Math.min(w, h) / (Rout * 2 * 1.12);
    var ccx = w / 2, ccy = h / 2 + 4;
    function PX(x) { return ccx + x * sc; }
    function PY(y) { return ccy - y * sc; }
    var k;

    /* 动画同步: 凸轮扫过 θ = p × θ_total, 与小车轨迹进度一致 (θ=2s/(D·i))
     * 已扫过部分画实线工作廓线, 未扫过部分画淡灰引导线 */
    var M = cam.profX.length;
    var kEnd = Math.max(1, Math.round(R.stats.camAngleDeg / 360 * M) % M || M);
    var vis = anim ? Math.max(1, Math.round(anim.p * kEnd)) : M;
    var visited = anim ? vis : M;
    function strokeProf(limit, style, width, fill) {
      ctx.beginPath();
      for (var kk = 0; kk <= limit; kk++) {
        var i2 = kk % M;
        var xx = PX(cam.profX[i2]), yy = PY(cam.profY[i2]);
        if (kk === 0) ctx.moveTo(xx, yy); else ctx.lineTo(xx, yy);
      }
      if (fill && limit >= M - 1) { ctx.closePath(); ctx.fillStyle = fill; ctx.fill(); }
      ctx.strokeStyle = style; ctx.lineWidth = width; ctx.lineJoin = 'round'; ctx.stroke();
    }
    strokeProf(visited, '#17497e', 2, '#dde8f3');          // 已生成轮廓
    if (anim && vis <= kEnd) {                              // 未生成部分: 淡灰引导
      strokeProf(M - 1, 'rgba(23,73,126,.22)', 1.2, null);
    }

    /* 基圆 */
    ctx.beginPath(); ctx.arc(ccx, ccy, rb * sc, 0, Math.PI * 2);
    setDash(ctx, [9, 4, 2, 4]);
    ctx.strokeStyle = '#7a828a'; ctx.lineWidth = 1.1; ctx.stroke();
    setDash(ctx, []);

    /* 轴心十字线 */
    ctx.strokeStyle = '#5b6670'; ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(ccx - 9, ccy); ctx.lineTo(ccx + 9, ccy);
    ctx.moveTo(ccx, ccy - 9); ctx.lineTo(ccx, ccy + 9);
    ctx.stroke();
    ctx.beginPath(); ctx.arc(ccx, ccy, 2.2, 0, Math.PI * 2);
    ctx.fillStyle = '#17497e'; ctx.fill();

    /* 起始点 (θ=0, 发车位) 与终止点 (θ=θ_total) 标记 */
    function markStartEnd(px, py, tag, col) {
      ctx.beginPath(); ctx.arc(px, py, 5, 0, Math.PI * 2);
      ctx.fillStyle = col; ctx.fill();
      ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.6; ctx.stroke();
      ctx.fillStyle = col; ctx.font = '10px "Microsoft YaHei", sans-serif';
      ctx.fillText(tag, px + 7, py - 6);
    }
    markStartEnd(PX(cam.profX[0]), PY(cam.profY[0]), '起', '#2e7d32');
    var kT = kEnd % M;
    markStartEnd(PX(cam.profX[kT]), PY(cam.profY[kT]), '终', '#d23430');
    /* 起止径向参考线 (灰虚线) */
    ctx.strokeStyle = 'rgba(122,130,138,.55)'; ctx.lineWidth = 1; setDash(ctx, [4, 4]);
    ctx.beginPath(); ctx.moveTo(ccx, ccy); ctx.lineTo(PX(cam.profX[kT]), PY(cam.profY[kT])); ctx.stroke();
    setDash(ctx, []);

    var flatTxt = R.cam.isRoller
      ? '滚子型: 工作廓线 = 理论廓线内偏置 R' + fmt(params.rr, 1) + ' mm' +
        (R.stats.selfInt > 0
          ? '<br><b style="color:#c0392b">⚠ 廓线自交 ' + R.stats.selfInt + ' 处 (理论最小曲率 Rc=' +
            fmt(R.stats.rhoCurvMin, 1) + 'mm &lt; 滚子 ' + fmt(params.rr, 1) +
            'mm): 请减小滚子半径或增大基圆直径</b>'
          : '')
      : '平推型: 工作廓线 = ρ = rb+h (基圆=直行对应半径; 凸出→右转, 凹入→左转, e&gt;0)';
    /* 传动比可行界限: 凸轮总转角约束 300°~360° */
    var inBnd2 = R.iEff >= R.iLo - 1e-6 && R.iEff <= R.iHi + 1e-6;
    var bndTxt = inBnd2
      ? '<span style="color:#2e7d32">✓ 在界限内</span>'
      : (R.iEff < R.iLo
          ? '<b style="color:#c0392b">⚠ 偏小: 总转角 &gt;360°, 需 i ≥ ' + fmt(R.iLo, 2) + '</b>'
          : '<span style="color:#c0392b">⚠ 偏大: 总转角 &lt;300°, 可减至 ≤ ' + fmt(R.iHi, 2) + '</span>');
    var camInfoHtml =
      '基圆 Ø' + fmt(params.db, 0) + ' mm · 厚度 B' + fmt(params.B, 0) + ' mm<br>' +
      '推程 h ' + fmt(R.stats.hMin) + ' ~ +' + fmt(R.stats.hMax) + ' mm · 最大压力角 <b>' +
      fmt(R.stats.paMax) + '°</b>' +
      (R.stats.paOk
        ? ' <span style="color:#2e7d32">✓ 安全&lt;' + fmt(R.stats.paLim, 0) + '°</span>'
        : ' <b style="color:#c0392b">⚠ 超安全限 ' + fmt(R.stats.paLim, 0) + '°</b>') +
      '<br>凸轮总转角 <b>' + fmt(R.stats.camAngleDeg, 0) +
      '</b>° (约束 ' + E.CAM_MIN_DEG + '~' + E.CAM_MAX_DEG + '°)' +
      (inBnd2 ? '' : ' <b style="color:#c0392b">⚠ 超出约束</b>') +
      '<br>传动比 i = <b>' + fmt(R.iEff, 2) + '</b>' +
      ' · 可行区间 [' + fmt(R.iLo, 2) + ', ' + fmt(R.iHi, 2) + '] ' + bndTxt +
      '<br>平滑路径: 最小转弯半径 R' + (isFinite(R.stats.designR) ? fmt(R.stats.designR, 0) : '—') + ' mm' +
      ' · 打卡偏差 ' + fmt(R.path.maxDev, 1) + ' / ' + fmt(R.stats.devTol, 0) + ' mm 容限' +
      (R.path.maxDev <= R.stats.devTol + 1e-9
        ? ' <span style="color:#2e7d32">✓</span>'
        : ' <b style="color:#c0392b">⚠ 超容限</b>') +
      (!R.path.curvOk ? ' <b style="color:#c0392b">⚠ 打卡偏离超容限</b>' : '');
    if (!R.stats.paOk) {
      camInfoHtml += '<br><b style="color:#c0392b">⚠ 压力角调整建议: ' +
        (R.stats.iReduceTo != null
          ? '减小传动比 i 至 ≤ ' + fmt(R.stats.iReduceTo, 2)
          : '转向偏距 e 减至 ≤ ' + fmt(R.stats.eReduceTo, 1) + ' mm, 或增大基圆直径') +
        '</b>';
    }
    camInfoHtml += '<br>' + flatTxt;
    $('camInfo').innerHTML = camInfoHtml;
  }

  /* ============================ 结果面板/状态栏 ============================ */
  function updateResultUI() {
    if (!R) return;
    var st = R.stats;
    $('res_len').textContent = fmt(st.length, 0) + ' mm';
    $('res_dmax').textContent = fmt(st.deltaMaxDeg) + ' °';
    /* 凸轮总转角: 约束窗口 [300°, 360°] */
    var revEl = $('res_revs');
    var outHi = st.camAngleDeg > E.CAM_MAX_DEG + 0.5,
        outLo = st.camAngleDeg < E.CAM_MIN_DEG - 0.5;
    revEl.innerHTML = fmt(st.camAngleDeg, 0) + ' ° <span class="dim" style="color:#98a0a8;font-size:10px">(' +
      E.CAM_MIN_DEG + '~' + E.CAM_MAX_DEG + '°)</span>' +
      (outHi ? ' <span style="color:#c0392b" title="超过一圈, 需增大 i 或 D">⚠</span>'
             : (outLo ? ' <span style="color:#c0392b" title="低于 300°, 廓线利用率不足, 可减小 i 或 D">⚠</span>' : ''));
    /* 传动比可行界限: i ∈ [S/(πD), S/(πD)·360/300] (凸轮 300°~360°) */
    var inBnd = R.iEff >= R.iLo - 1e-6 && R.iEff <= R.iHi + 1e-6;
    $('res_ibnd').innerHTML = fmt(R.iLo, 2) + ' ~ ' + fmt(R.iHi, 2) +
      ' <span class="dim" style="color:#98a0a8;font-size:10px">(当前 i=' + fmt(R.iEff, 2) + ')</span>' +
      (inBnd
        ? ' <span style="color:#2e7d32">✓</span>'
        : ' <span style="color:#c0392b" title="' +
          (R.iEff < R.iLo ? 'i 偏小: 凸轮总转角将超过 360°' : 'i 偏大: 凸轮总转角不足 300°') +
          '">⚠</span>');
    $('res_h').textContent = fmt(st.hMin) + ' ~ +' + fmt(st.hMax) + ' mm';
    /* 最大压力角: 安全约束 αmax ≤ paLim (默认30°, 参数 palim 可覆盖) */
    var paEl = $('res_pa');
    if (paEl) {
      paEl.innerHTML = fmt(st.paMax) + ' ° <span class="dim" style="color:#98a0a8;font-size:10px">(安全<' +
        fmt(st.paLim, 0) + '°)</span>' +
        (st.paOk ? '' : ' <span style="color:#c0392b" title="超过安全压力角: 请按状态栏建议减小 i / e 或增大基圆直径">⚠</span>');
    }
    $('res_rho').textContent = 'Ø' + fmt(st.rhoMin * 2) + ' ~ Ø' + fmt(st.rhoMax * 2) + ' mm';
    /* 插值·重采样·平滑: 最小转弯半径 (1/最大离散曲率) */
    var frEl = $('res_fr');
    if (frEl) {
      frEl.textContent = isFinite(st.designR)
        ? 'R ' + fmt(st.designR, 0) + ' mm · 插值+平滑'
        : '— (全直线)';
    }
    /* 轨迹平滑性: 四测点轨迹最小转弯半径 */
    var thr = Math.max(120, 1.2 * Math.max(
      Math.abs(params.dw_x || 0), Math.abs(params.dw_y || 0),
      Math.abs(params.dn_x || 0), Math.abs(params.dn_y || 0),
      Math.abs(params.rd_x || 0), Math.abs(params.rd_y || 0)));
    var turnEl = $('res_turn');
    if (turnEl) {
      var risky = st.minTurn < thr;
      turnEl.innerHTML = fmt(st.minTurn, 0) + ' mm' +
        (risky ? ' <span style="color:#c0392b" title="弯道半径小于刚体偏移量, 内侧轮轨迹将出现尖角">⚠</span>' : '');
    }
    /* 圆角直弧: 打卡点最大偏差 vs 有效范围容限 (首要约束) */
    var devEl = $('res_dev');
    if (devEl) {
      var devOk = R.path.maxDev <= R.stats.devTol + 1e-9;
      devEl.innerHTML = fmt(R.path.maxDev, 1) + ' / ' + fmt(R.stats.devTol, 0) + ' mm' +
        '<span class="dim" style="color:#98a0a8;font-size:10px"> (容限)</span>' +
        (devOk
          ? ' <span style="color:#2e7d32">✓ 经过打卡点</span>'
          : ' <span style="color:#c0392b" title="偏离超过打卡点有效范围; 存在过陡折返, 或可调 devtol 参数">⚠ 超容限</span>');
    }
    $('stLen').textContent = '路径 ' + fmt(st.length, 0) + ' mm · ' + (points.length) + ' 个打卡点' +
      (st.minTurn < thr ? ' · Rmin ' + fmt(st.minTurn, 0) + 'mm ⚠过急' : '') +
      (!R.path.curvOk ? ' · ⚠打卡偏离超容限' : '');
    $('stCam').textContent = '凸轮总转角 ' + fmt(st.camAngleDeg, 0) + '° · αmax ' + fmt(st.paMax, 1) + '°';
  }

  /* ============================ 运动轨迹预览 ============================ */
  var anim = null;                       // { raf, t0, dur, p }
  function runAnimation() {
    if (anim) { stopAnimation(); $('stMsg').textContent = '预览已停止 — 显示全轨迹'; return; }
    if (!R) return;
    var dur = Math.max(3, Math.min(10, R.stats.length / 2400));   // 按时长与路径长度比例
    anim = { raf: 0, t0: performance.now(), dur: dur * 1000, p: 0 };
    setRunBtn(true);
    $('stMsg').textContent = '运动轨迹预览中… (再次点击停止)';
    (function tick(now) {
      if (!anim) return;
      anim.p = Math.min(1, (now - anim.t0) / anim.dur);
      drawPath();
      drawCamView();                        // 凸轮轮廓与小车轨迹同步生成
      if (anim.p < 1) anim.raf = requestAnimationFrame(tick);
      else { stopAnimation(); $('stMsg').textContent = '预览完成 — 全轨迹已生成'; }
    })(anim.t0);
  }
  function stopAnimation() {
    if (anim) cancelAnimationFrame(anim.raf);
    anim = null;
    setRunBtn(false);
    if (R) drawAll();
  }
  function setRunBtn(on) {
    var t = $('btnRunTxt');
    if (t) t.textContent = on ? '停止' : '运行轨迹';
  }

  /* ============================ 计算 ============================ */
  function computeAll(msg) {
    stopAnimation();
    readParams();
    R = E.analyze(params, points);
    updateResultUI();
    drawAll();
    var warn = '';
    if (Math.abs(Number(params.dw_x || 0) - Number(params.dn_x || 0)) > 1) {
      warn += ' ⚠ 主动轮/从动轮 x 坐标应相同 (两轮连线垂直于直走方向); ';
    }
    if (R.stats.camAngleDeg > E.CAM_MAX_DEG + 0.5) {
      warn += ' ⚠ 凸轮总转角 ' + fmt(R.stats.camAngleDeg, 0) + '° > 360°: 需 i ≥ ' +
        fmt(R.iLo, 2) + ' (或增大主动轮直径 D); ';
    } else if (R.stats.camAngleDeg < E.CAM_MIN_DEG - 0.5) {
      warn += ' ℹ 凸轮总转角 ' + fmt(R.stats.camAngleDeg, 0) + '° < 300°: 可减小 i 至 ≤ ' +
        fmt(R.iHi, 2) + ' 提高凸轮廓线利用率; ';
    }
    if (!R.path.curvOk) {
      warn += ' ⚠ 打卡点偏离超过有效范围容限; ';
    }
    if (!R.stats.paOk) {
      var paSugg = (R.stats.iReduceTo != null)
        ? '建议传动比 i 减至 ≤ ' + fmt(R.stats.iReduceTo, 2)
        : '仅靠减小 i 不可行: 建议转向偏距 e ≤ ' + fmt(R.stats.eReduceTo, 1) +
          ' mm 或增大基圆直径 d_b';
      warn += ' ⚠ 最大压力角 ' + fmt(R.stats.paMax, 1) + '° > 安全限 ' +
        fmt(R.stats.paLim, 0) + '°: ' + paSugg + '; ';
    }
    $('stMsg').textContent = (msg || ('计算完成 · ' + R.stats.segs + ' 个采样段' +
      ' · i = ' + fmt(R.iEff, 2))) + warn;
  }
  var scheduleCalc = debounce(function () { computeAll(); }, 180);

  function drawAll() {
    try { drawPath(); } catch (e) { console.error(e); }
    try { drawAngleChart(); } catch (e) { console.error(e); }
    try { drawCamView(); } catch (e) { console.error(e); }
  }

  /* ============================ CSV 路径导入 ============================ */
  function parseCSVPoints(text) {
    /* 兼容常见表格导出: 每行可取 序号,x,y / x,y / x,y,z…
     * 一律取该行最后两个数值作为 (x, y); 支持逗号/分号/制表/空格分隔,
     * # 开头的注释行与含表头(非数字)的行自动跳过。 */
    var pts = [];
    var lines = String(text).split(/\r?\n/);
    for (var i = 0; i < lines.length; i++) {
      var L = lines[i].trim();
      if (!L || L.charAt(0) === '#') continue;
      var nums = [];
      L.split(/[,;\t ]+/).forEach(function (tk) {
        var v = parseFloat(tk);
        if (isFinite(v)) nums.push(v);
      });
      if (nums.length >= 2) pts.push({ x: nums[nums.length - 2], y: nums[nums.length - 1] });
    }
    return pts;
  }
  function importCSV(file) {
    var fr = new FileReader();
    fr.onload = function () {
      try {
        var pts = parseCSVPoints(fr.result);
        if (pts.length < 2) throw new Error('有效坐标点不足 2 个 (每行格式: 序号,x,y 或 x,y)');
        points = pts; selIdx = -1;
        rebuildPointTable();
        computeAll('已从 CSV 导入 ' + pts.length + ' 个路径点');
      } catch (e) { alert('CSV 解析失败: ' + e.message); }
    };
    fr.readAsText(file);
  }

  /* ============================ 命令 ============================ */
  function download(blob, name) {
    var a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = name;
    document.body.appendChild(a); a.click();
    setTimeout(function () { URL.revokeObjectURL(a.href); a.remove(); }, 800);
  }
  function exportPNG() {
    ['cvPath|运动路径与轨迹', 'cvAngle|前轮转角曲线', 'cvCam|凸轮轮廓设计'].forEach(function (s, i) {
      var pair = s.split('|');
      setTimeout(function () {
        $(pair[0]).toBlob(function (b) { download(b, pair[1] + '.png'); });
      }, i * 350);
    });
    $('stMsg').textContent = '已导出三幅视图 PNG';
  }
  function saveProject() {
    var data = JSON.stringify({ app: 'cam-car-studio', version: 1, params: params, points: points }, null, 2);
    download(new Blob([data], { type: 'application/json' }), 'cam_project.json');
    $('apptitle').textContent = '小车凸轮设计与运动分析软件 V1.4 — [默认项目]';
    $('stMsg').textContent = '项目已保存 (JSON)';
  }
  function openProject(file) {
    var fr = new FileReader();
    fr.onload = function () {
      try {
        var d = JSON.parse(fr.result);
        if (d.params) { Object.keys(DEFAULT_PARAMS).forEach(function (k) { if (k in d.params) params[k] = d.params[k]; }); }
        if (Array.isArray(d.points)) points = d.points.map(function (p) { return { x: +p.x || 0, y: +p.y || 0 }; });
        syncUI(); rebuildPointTable(); computeAll('项目已载入');
      } catch (e) { alert('文件解析失败: ' + e.message); }
    };
    fr.readAsText(file);
  }
  function resetDefaults() {
    params = Object.assign({}, DEFAULT_PARAMS);
    points = DEFAULT_POINTS.map(function (p) { return { x: p.x, y: p.y }; });
    selIdx = -1; zoomMode = 'fit';
    syncUI(); rebuildPointTable(); computeAll('已恢复默认参数');
  }

  var CMDS = {
    'new': resetDefaults,
    'defaults': resetDefaults,
    'open': function () { $('fileOpen').click(); },
    'importcsv': function () { $('fileCsv').click(); },
    'save': saveProject,
    'exportpng': exportPNG,
    'run': function () { computeAll(); },
    'runanim': runAnimation,
    'addpoint': function () {
      var last = points[points.length - 1] || { x: 0, y: 0 };
      points.push({ x: last.x + 400, y: last.y });
      rebuildPointTable(); scheduleCalc();
    },
    'fit': function () { zoomMode = 'fit'; drawPath(); },
    'zoom1': function () { zoomMode = '1:1'; drawPath(); },
    'togglegrid': function () {
      showGrid = !showGrid;
      $('miGrid').textContent = (showGrid ? '✓' : '　') + ' 显示栅格';
      drawPath();
    },
    'togglelegend': function () {
      showLegend = !showLegend;
      $('miLegend').textContent = (showLegend ? '✓' : '　') + ' 显示图例';
      drawPath();
    },
    'about': function () { $('modalMask').classList.remove('hidden'); }
  };

  function bindMenusAndToolbar() {
    document.querySelectorAll('.menu > button').forEach(function (btn) {
      btn.addEventListener('click', function (ev) {
        ev.stopPropagation();
        var m = btn.parentElement, was = m.classList.contains('open');
        document.querySelectorAll('.menu.open').forEach(function (o) { o.classList.remove('open'); });
        if (!was) m.classList.add('open');
      });
    });
    document.addEventListener('click', function () {
      document.querySelectorAll('.menu.open').forEach(function (o) { o.classList.remove('open'); });
    });
    document.querySelectorAll('[data-cmd]').forEach(function (el) {
      el.addEventListener('click', function (ev) {
        ev.stopPropagation();
        var fn = CMDS[el.getAttribute('data-cmd')];
        if (fn) fn();
        document.querySelectorAll('.menu.open').forEach(function (o) { o.classList.remove('open'); });
      });
    });
    $('fileOpen').addEventListener('change', function () {
      if (this.files && this.files[0]) openProject(this.files[0]);
      this.value = '';
    });
    $('fileCsv').addEventListener('change', function () {
      if (this.files && this.files[0]) importCSV(this.files[0]);
      this.value = '';
    });
    $('btnAboutOk').addEventListener('click', function () { $('modalMask').classList.add('hidden'); });
    $('modalMask').addEventListener('click', function (ev) {
      if (ev.target === this) this.classList.add('hidden');
    });
    document.addEventListener('keydown', function (ev) {
      if (ev.key === 'F5') { ev.preventDefault(); computeAll(); }
      if (ev.key === 'Escape') $('modalMask').classList.add('hidden');
    });
  }

  /* ---------------- 其余事件绑定 ---------------- */
  function bindEvents() {
    /* 参数输入 → 自动重算 */
    document.querySelectorAll('#left input, #left select').forEach(function (inp) {
      inp.addEventListener('input', function () {
        if ($('chkAuto').checked) scheduleCalc();
      });
      if (inp.tagName === 'SELECT') {
        inp.addEventListener('change', function () {
          if ($('chkAuto').checked) scheduleCalc();
        });
      }
    });

    $('btnAddPt').addEventListener('click', function () { CMDS.addpoint(); });
    $('btnDelLast').addEventListener('click', function () {
      if (points.pop() !== undefined) { selIdx = -1; rebuildPointTable(); scheduleCalc(); }
    });
    $('btnClearPts').addEventListener('click', function () {
      points = []; selIdx = -1; rebuildPointTable(); scheduleCalc();
    });

    /* 中央视图鼠标坐标读数 */
    $('cvPath').addEventListener('mousemove', function (ev) {
      if (!pathView) return;
      var r = this.getBoundingClientRect();
      var mx = ev.clientX - r.left, my = ev.clientY - r.top;
      var wx = (mx - pathView.ox) / pathView.sc;
      var wy = (pathView.oy - my) / pathView.sc;
      $('stCoord').textContent = 'X = ' + fmt(wx, 0) + ', Y = ' + fmt(wy, 0) + ' mm';
    });
    $('cvPath').addEventListener('mouseleave', function () {
      $('stCoord').textContent = 'X = —, Y = —';
    });

    /* 尺寸变化重绘 */
    if (window.ResizeObserver) {
      var ro = new ResizeObserver(debounce(function () { drawAll(); }, 60));
      ro.observe($('center'));
      ro.observe($('dockAngle'));
      ro.observe($('dockCam'));
    }
  }

  /* ---------------- 启动 ---------------- */
  (function applyUrlOverrides() {          // 深链: ?p={"e":50} & ?pts=[{"x":..,"y":..}]
    try {
      var q = new URLSearchParams(location.search);
      if (q.get('p')) Object.assign(params, JSON.parse(q.get('p')));
      if (q.get('pts')) points = JSON.parse(q.get('pts')).map(function (p) { return { x: +p.x, y: +p.y }; });
      syncUI();
    } catch (e) { /* 忽略非法参数 */ }
  })();
  bindMenusAndToolbar();
  bindEvents();
  rebuildPointTable();
  computeAll('就绪 — 已完成初始计算');
})();
