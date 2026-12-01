(function () {
  'use strict';
  const $ = (s, el = document) => el.querySelector(s);
  const $$ = (s, el = document) => [...el.querySelectorAll(s)];
  const reduce = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x));
  const ease = t => (t = clamp(t), t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2);
  const lerp = (a, b, t) => a + (b - a) * t;

  // ------------------------------------------------------------ nav + reveal
  const nav = $('#nav');
  const onScroll = () => nav.classList.toggle('scrolled', window.scrollY > 8);
  window.addEventListener('scroll', onScroll, { passive: true });
  onScroll();
  const toggle = $('#nav-toggle'), links = $('#nav-links');
  toggle.addEventListener('click', () => toggle.setAttribute('aria-expanded', links.classList.toggle('open')));
  $$('#nav-links a').forEach(a => a.addEventListener('click', () => links.classList.remove('open')));
  if ('IntersectionObserver' in window && !reduce) {
    const io = new IntersectionObserver(es => es.forEach(e => { if (e.isIntersecting) { e.target.classList.add('in'); io.unobserve(e.target); } }), { rootMargin: '0px 0px -8% 0px' });
    $$('.reveal').forEach(el => io.observe(el));
  } else $$('.reveal').forEach(el => el.classList.add('in'));

  // ------------------------------------------------------------ GOOSELoc "where am I?" animation
  // The LiDAR sweep searches over the aerial tile while the position posterior sharpens,
  // then snaps onto the predicted pose. Data: one GOOSELoc test scene (RGB+LiDAR baseline output).
  const TILE = 1024, GSD = 0.2, R = TILE / 2;
  const loc = { ready: false };
  const cv = $('#loc'), ctx = cv.getContext('2d');
  const status = $('#loc-status'), cap = $('#loc-cap');

  function turbo(t) {
    t = clamp(t);
    const r = 0.13572138 + t * (4.6153926 + t * (-42.66032258 + t * (132.13108234 + t * (-152.94239396 + t * 59.28637943))));
    const g = 0.09140261 + t * (2.19418839 + t * (4.84296658 + t * (-14.18503333 + t * (4.27729857 + t * 2.82956604))));
    const b = 0.1066733 + t * (12.64194608 + t * (-60.58204836 + t * (110.36276771 + t * (-89.90310912 + t * 27.34824973))));
    return [r, g, b].map(v => Math.round(255 * clamp(v)));
  }
  const MAGMA = [[0, 0, 4], [81, 18, 124], [183, 55, 121], [252, 137, 97], [252, 253, 191]];
  function magma(t) {
    const x = clamp(t) * (MAGMA.length - 1), i = Math.min(MAGMA.length - 2, Math.floor(x)), f = x - i;
    return MAGMA[i].map((a, k) => Math.round(a + f * (MAGMA[i + 1][k] - a)));
  }

  async function loadLoc() {
    const base = 'assets/gooseloc/';
    const [scene, buf, aerial] = await Promise.all([
      fetch(base + 'scene.json').then(r => r.json()),
      fetch(base + 'lidar.bin').then(r => r.arrayBuffer()),
      new Promise((res, rej) => { const im = new Image(); im.onload = () => res(im); im.onerror = rej; im.src = base + 'aerial.webp'; }),
    ]);
    // LiDAR in a vehicle-centred, north-up canvas (rendered with the true heading)
    const n = buf.byteLength / 7, xyz = new Int16Array(buf, 0, n * 3);
    const zs = []; for (let i = 0; i < n; i++) zs.push(xyz[3 * i + 2] / 100);
    const sorted = zs.slice().sort((a, b) => a - b), zlo = sorted[Math.floor(.02 * n)], zhi = sorted[Math.floor(.98 * n)];
    const lc = document.createElement('canvas'); lc.width = lc.height = TILE;
    const lx = lc.getContext('2d');
    const th = scene.heading_deg * Math.PI / 180, s = Math.sin(th), c = Math.cos(th);
    for (let i = 0; i < n; i++) {
      const x = xyz[3 * i] / 100, y = xyz[3 * i + 1] / 100;
      const east = s * x - c * y, north = c * x + s * y;
      const [r, g, b] = turbo((zs[i] - zlo) / (zhi - zlo));
      lx.fillStyle = `rgb(${r},${g},${b})`;
      lx.fillRect(R + east / GSD - 1.3, R - north / GSD - 1.3, 2.6, 2.6);
    }
    // posterior heatmap
    const hb = atob(scene.pred.heatmap), gN = Math.round(Math.sqrt(hb.length));
    const hc = document.createElement('canvas'); hc.width = hc.height = gN;
    const hx = hc.getContext('2d'), img = hx.createImageData(gN, gN);
    let hmax = 1; for (let i = 0; i < hb.length; i++) hmax = Math.max(hmax, hb.charCodeAt(i));
    for (let i = 0; i < hb.length; i++) {
      const t = hb.charCodeAt(i) / hmax, [r, g, b] = magma(0.35 + 0.65 * t);
      img.data.set([r, g, b, Math.round(255 * clamp((t - 0.12) / 0.45))], 4 * i);
    }
    hx.putImageData(img, 0, 0);

    const p = scene.pred;
    const dth = (p.heading_deg - scene.heading_deg) * Math.PI / 180;
    const D = Math.PI / 180;
    Object.assign(loc, {
      ready: true, scene, aerial, lidar: lc, heat: hc,
      err: p.loc_err_m, herr: p.ori_err_deg,
      // search path of the LiDAR sweep: [time s, dx px, dy px, rotation rad] relative to the prediction
      keys: [[0.9, -200, 170, 48 * D], [2.0, 170, -130, -34 * D], [3.0, -80, -70, 16 * D], [4.0, 0, 0, dth]],
    });
  }

  function poseAt(t) {
    const k = loc.keys, P = loc.scene.pred;
    if (t <= k[0][0]) return [P.x + k[0][1], P.y + k[0][2], k[0][3]];
    for (let i = 1; i < k.length; i++) {
      if (t <= k[i][0]) {
        const u = ease((t - k[i - 1][0]) / (k[i][0] - k[i - 1][0]));
        return [P.x + lerp(k[i - 1][1], k[i][1], u), P.y + lerp(k[i - 1][2], k[i][2], u), lerp(k[i - 1][3], k[i][3], u)];
      }
    }
    const l = k[k.length - 1];
    return [P.x + l[1], P.y + l[2], l[3]];
  }

  function arrow(x, y, deg, len, color, w) {
    const a = deg * Math.PI / 180, ex = x + len * Math.sin(a), ey = y - len * Math.cos(a);
    ctx.strokeStyle = ctx.fillStyle = color; ctx.lineWidth = w;
    ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(ex, ey); ctx.stroke();
    const b = Math.atan2(ey - y, ex - x), h = 4.2 * w;
    ctx.beginPath();
    ctx.moveTo(ex + Math.cos(b) * h * .6, ey + Math.sin(b) * h * .6);
    ctx.lineTo(ex + Math.cos(b + 2.5) * h, ey + Math.sin(b + 2.5) * h);
    ctx.lineTo(ex + Math.cos(b - 2.5) * h, ey + Math.sin(b - 2.5) * h);
    ctx.closePath(); ctx.fill();
  }
  function star(x, y, r) {
    ctx.beginPath();
    for (let i = 0; i < 10; i++) { const rr = i % 2 ? r * .45 : r, a = -Math.PI / 2 + i * Math.PI / 5; ctx.lineTo(x + rr * Math.cos(a), y + rr * Math.sin(a)); }
    ctx.closePath(); ctx.fillStyle = '#ffc61a'; ctx.strokeStyle = '#1b1b1b'; ctx.lineWidth = 3; ctx.fill(); ctx.stroke();
  }

  let phaseShown = '';
  function setPhase(ph) {
    if (ph === phaseShown) return;
    phaseShown = ph;
    status.className = 's-status' + (ph === 'search' ? ' search' : ph === 'done' ? ' done' : '');
    if (ph === 'start') { status.textContent = 'GNSS unavailable'; cap.innerHTML = 'Where is the vehicle?<br>LiDAR + cameras vs. 20 cm orthophoto'; }
    if (ph === 'search') { status.textContent = 'matching ground to aerial…'; cap.innerHTML = 'Searching the aerial tile<br>posterior over position'; }
    if (ph === 'done') { status.textContent = `localized · ${loc.err.toFixed(1)} m · ${loc.herr.toFixed(0)}°`; cap.innerHTML = '<b>★ ground truth</b> · ○ prediction<br>RGB + LiDAR baseline'; }
  }

  function drawLoc(t) {
    if (!loc.ready) return;
    const S = loc.scene, P = S.pred;
    const lock = clamp((t - 4.0) / 0.6);
    // camera: slow zoom towards the vehicle once it is found
    const z = ease((t - 4.0) / 2.4), sc = 1 + 0.45 * z;
    const cx = lerp(R, P.x, z), cy = lerp(R, P.y, z);
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = '#0d0f12'; ctx.fillRect(0, 0, TILE, TILE);
    ctx.setTransform(sc, 0, 0, sc, R - cx * sc, R - cy * sc);

    ctx.drawImage(loc.aerial, 0, 0, TILE, TILE);
    ctx.fillStyle = `rgba(10,12,15,${lerp(0.5, 0.08, lock)})`;
    ctx.fillRect(0, 0, TILE, TILE);

    // LiDAR sweep at the current hypothesis
    const appear = clamp((t - 0.3) / 0.6);
    const [lx, ly, lr] = poseAt(t);
    if (appear > 0) {
      ctx.save();
      ctx.globalAlpha = appear * lerp(0.95, 0.8, lock);
      ctx.translate(lx, ly); ctx.rotate(lr);
      ctx.drawImage(loc.lidar, -R, -R);
      ctx.restore();
    }

    // posterior sharpens while searching (heatmap is in the frame of the rotated model input)
    const hp = clamp((t - 1.1) / 3.0);
    if (hp > 0) {
      ctx.save();
      ctx.globalAlpha = 0.8 * Math.min(1, hp * 1.6) * (1 - 0.45 * clamp((t - 5.0) / 1.5));
      if ('filter' in ctx) ctx.filter = `blur(${Math.round(lerp(28, 2, ease(hp)))}px)`;
      ctx.translate(R, R); ctx.rotate(S.rot * Math.PI / 180); ctx.translate(-R, -R);
      ctx.drawImage(loc.heat, 0, 0, TILE, TILE);
      ctx.restore();
    }

    // radar ring around the hypothesis while searching
    const ring = appear * (1 - lock);
    if (ring > 0) {
      ctx.save();
      ctx.translate(lx, ly);
      ctx.globalAlpha = ring;
      ctx.strokeStyle = '#ffc247'; ctx.lineWidth = 3; ctx.setLineDash([14, 12]);
      ctx.beginPath(); ctx.arc(0, 0, 300, 0, Math.PI * 2); ctx.stroke();
      ctx.setLineDash([]);
      const sweep = t * 2.6;
      const g = ctx.createConicGradient ? ctx.createConicGradient(sweep, 0, 0) : null;
      if (g) {
        g.addColorStop(0, 'rgba(255,194,71,0.32)'); g.addColorStop(0.12, 'rgba(255,194,71,0)'); g.addColorStop(1, 'rgba(255,194,71,0)');
        ctx.fillStyle = g; ctx.beginPath(); ctx.arc(0, 0, 300, 0, Math.PI * 2); ctx.fill();
      }
      const pulse = (t * 0.9) % 1;
      ctx.globalAlpha = ring * (1 - pulse);
      ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(0, 0, 40 + 260 * pulse, 0, Math.PI * 2); ctx.stroke();
      ctx.globalAlpha = ring;
      ctx.strokeStyle = '#fff'; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(-22, 0); ctx.lineTo(22, 0); ctx.moveTo(0, -22); ctx.lineTo(0, 22); ctx.stroke();
      ctx.restore();
    }

    // result: ground truth vs. prediction
    const res = clamp((t - 4.3) / 0.6);
    if (res > 0) {
      ctx.save();
      ctx.globalAlpha = res;
      ctx.strokeStyle = 'rgba(255,255,255,.9)'; ctx.lineWidth = 2; ctx.setLineDash([5, 5]);
      ctx.beginPath(); ctx.moveTo(S.gt[0], S.gt[1]); ctx.lineTo(P.x, P.y); ctx.stroke(); ctx.setLineDash([]);
      arrow(P.x, P.y, P.heading_deg, 64, '#ff4d5e', 5);
      ctx.beginPath(); ctx.arc(P.x, P.y, 14, 0, Math.PI * 2);
      ctx.lineWidth = 6; ctx.strokeStyle = '#1b1b1b'; ctx.stroke();
      ctx.lineWidth = 4; ctx.strokeStyle = '#ff4d5e'; ctx.stroke();
      arrow(S.gt[0], S.gt[1], S.heading_deg, 64, '#ffc61a', 5);
      star(S.gt[0], S.gt[1], 18);
      // lock-on brackets
      const b = lerp(90, 44, ease(res)), L = 16;
      ctx.strokeStyle = '#ffc247'; ctx.lineWidth = 3;
      [[-1, -1], [1, -1], [1, 1], [-1, 1]].forEach(([sx, sy]) => {
        ctx.beginPath();
        ctx.moveTo(P.x + sx * b, P.y + sy * (b - L)); ctx.lineTo(P.x + sx * b, P.y + sy * b); ctx.lineTo(P.x + sx * (b - L), P.y + sy * b);
        ctx.stroke();
      });
      ctx.restore();
    }

    // screen-space overlays: scale bar and north arrow
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    const bar = 50 / GSD * sc;
    ctx.fillStyle = 'rgba(13,15,18,.65)'; ctx.fillRect(28, 92, Math.min(bar, 400) + 32, 46);
    ctx.fillStyle = '#fff'; ctx.fillRect(44, 122, Math.min(bar, 400), 6);
    ctx.font = '600 20px "IBM Plex Mono", monospace'; ctx.textAlign = 'left';
    ctx.fillText('50 m', 44, 114);
    ctx.save(); ctx.translate(TILE - 60, 128);
    ctx.fillStyle = 'rgba(255,255,255,.92)'; ctx.beginPath(); ctx.arc(0, 0, 30, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#14303a'; ctx.beginPath(); ctx.moveTo(0, -20); ctx.lineTo(8, 6); ctx.lineTo(0, 1); ctx.lineTo(-8, 6); ctx.closePath(); ctx.fill();
    ctx.font = '600 15px "IBM Plex Sans", sans-serif'; ctx.textAlign = 'center'; ctx.fillText('N', 0, 22);
    ctx.restore();

    setPhase(t < 1.0 ? 'start' : t < 4.2 ? 'search' : 'done');
  }

  // ------------------------------------------------------------ hero showcase (auto-switching)
  const tabs = $$('.show-tab'), slides = [$('#slide-loc'), $('#slide-mine')];
  const DUR = [10500, 7333];   // Mining Challenge: one full turn of the 110-frame / 15 fps turntable
  const vid = $('#slide-mine video');
  let cur = 0, t0 = performance.now(), stageVisible = true;
  function go(i) {
    cur = i; t0 = performance.now();
    tabs.forEach((b, j) => { b.classList.toggle('on', j === i); b.setAttribute('aria-selected', j === i); $('i', b).style.width = '0'; });
    slides.forEach((s, j) => s.classList.toggle('on', j === i));
    if (i === 0) drawLoc(reduce ? 99 : 0);
    if (vid) { if (i === 1 && !reduce) { vid.currentTime = 0; vid.play().catch(() => {}); } else vid.pause(); }
  }
  tabs.forEach((b, i) => b.addEventListener('click', () => go(i)));
  if ('IntersectionObserver' in window) new IntersectionObserver(es => { stageVisible = es[0].isIntersecting; }).observe($('.show-stage'));

  function frame(now) {
    requestAnimationFrame(frame);
    if (!stageVisible) { t0 += 16; if (vid && !vid.paused) vid.pause(); return; }   // pause the timeline while off screen
    if (cur === 1 && vid && vid.paused && !reduce) vid.play().catch(() => {});
    const el = now - t0;
    if (!reduce) {
      $('i', tabs[cur]).style.width = Math.min(100, 100 * el / DUR[cur]) + '%';
      if (el > DUR[cur]) { go((cur + 1) % slides.length); return; }
    }
    if (cur === 0) drawLoc(reduce ? 99 : el / 1000);
  }
  loadLoc().then(() => { go(0); requestAnimationFrame(frame); }).catch(e => {
    console.error(e);
    status.textContent = location.protocol === 'file:' ? 'needs a web server' : 'could not load';
    go(1);
  });

  // ------------------------------------------------------------ topographic contour background
  const topo = $('#topo');
  if (topo) {
    let seed = 7;
    const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
    const G = 64, grid = new Float32Array(G * G);
    for (let i = 0; i < grid.length; i++) grid[i] = rnd();
    const sm = t => t * t * (3 - 2 * t);
    function vnoise(x, y) {
      const xi = Math.floor(x), yi = Math.floor(y), xf = sm(x - xi), yf = sm(y - yi);
      const g = (a, b) => grid[((b % G + G) % G) * G + ((a % G + G) % G)];
      const top = g(xi, yi) + (g(xi + 1, yi) - g(xi, yi)) * xf, bot = g(xi, yi + 1) + (g(xi + 1, yi + 1) - g(xi, yi + 1)) * xf;
      return top + (bot - top) * yf;
    }
    const field = (x, y) => vnoise(x, y) * .6 + vnoise(x * 2.1 + 5, y * 2.1 + 3) * .28 + vnoise(x * 4.3, y * 4.3) * .12;
    function draw() {
      const dpr = Math.min(window.devicePixelRatio || 1, 2), w = topo.clientWidth, h = topo.clientHeight;
      topo.width = w * dpr; topo.height = h * dpr;
      const c = topo.getContext('2d');
      c.setTransform(dpr, 0, 0, dpr, 0, 0);
      const step = 9, cols = Math.ceil(w / step) + 1, rows = Math.ceil(h / step) + 1, k = 1 / 260;
      const v = new Float32Array(cols * rows);
      for (let j = 0; j < rows; j++) for (let i = 0; i < cols; i++) v[j * cols + i] = field(i * step * k, j * step * k);
      for (let L = 1; L < 16; L++) {
        const iso = .18 + (L / 16) * .64, major = L % 4 === 0;
        c.strokeStyle = major ? 'rgba(176,62,37,0.20)' : 'rgba(122,96,70,0.13)';
        c.lineWidth = major ? 1.3 : .8;
        c.beginPath();
        for (let j = 0; j < rows - 1; j++) for (let i = 0; i < cols - 1; i++) {
          const a = v[j * cols + i], b = v[j * cols + i + 1], cc = v[(j + 1) * cols + i + 1], d = v[(j + 1) * cols + i];
          const idx = (a > iso) | ((b > iso) << 1) | ((cc > iso) << 2) | ((d > iso) << 3);
          if (idx === 0 || idx === 15) continue;
          const x = i * step, y = j * step, f = (p, q) => (iso - p) / (q - p);
          const T = [x + step * f(a, b), y], Rr = [x + step, y + step * f(b, cc)], B = [x + step * f(d, cc), y + step], Lp = [x, y + step * f(a, d)];
          const seg = (p, q) => { c.moveTo(p[0], p[1]); c.lineTo(q[0], q[1]); };
          switch (idx) {
            case 1: case 14: seg(Lp, T); break;
            case 2: case 13: seg(T, Rr); break;
            case 3: case 12: seg(Lp, Rr); break;
            case 4: case 11: seg(Rr, B); break;
            case 5: seg(Lp, T); seg(Rr, B); break;
            case 6: case 9: seg(T, B); break;
            case 7: case 8: seg(Lp, B); break;
            case 10: seg(T, Rr); seg(Lp, B); break;
          }
        }
        c.stroke();
      }
      const g = c.createLinearGradient(0, h * .55, 0, h);
      g.addColorStop(0, 'rgba(251,247,239,0)'); g.addColorStop(1, 'rgba(251,247,239,1)');
      c.fillStyle = g; c.fillRect(0, 0, w, h);
    }
    let rt;
    window.addEventListener('resize', () => { clearTimeout(rt); rt = setTimeout(draw, 150); });
    draw();
  }
})();
