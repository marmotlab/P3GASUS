(function () {
  "use strict";

  // Continuous-space SAGE, animated: every waypoint a robot moves into goes into a KD-tree, then each
  // action searches radius r around where it starts and links the earliest later waypoint of every
  // other robot. r, the tree, the searches and the edges are all computed from PATHS with the same
  // rules as SAGE in continuousUtil.py (P3GASUS-graph-creation), so the picture matches the algorithm.

  const card = document.querySelector("[data-kd-viz]");
  if (!card || !window.VizPlayer) return;

  const space = card.querySelector(".kd-space");
  const tree = card.querySelector(".kd-tree");
  const stage = card.querySelector(".kd-stage");
  const captionTitle = card.querySelector(".viz-caption strong");
  const captionText = card.querySelector(".viz-caption span");

  const NS = "http://www.w3.org/2000/svg";
  const W = 600;
  const H = 420;
  const TW = 420;
  const TH = 420;
  const LEAF_SIZE = 2;
  const COLORS = ["#356EF4", "#9DFF1C", "#EC2BD2"];
  const HI = "#FFD400";
  const EDGE = "#c8c8c8";
  const MUTED = "#6b7280";

  // One waypoint per timestep for R1, R2 and R3, in a 600 x 420 space. The smallest same-time gap
  // (which becomes r) is a little shorter than one step, so every search only finds other robots.
  const PATHS = [
    [[44, 241], [145, 219], [248, 207], [351, 205], [454, 213], [556, 231]],
    [[368, 386], [376, 306], [397, 229], [431, 157], [479, 93], [539, 40]],
    [[144, 40], [167, 110], [192, 180], [217, 250], [245, 319], [276, 386]]
  ];
  const NAME_OFFSETS = [[0, -27], [30, 3], [-30, 3]];

  const R = PATHS.length;
  const T = PATHS[0].length - 1;
  const clamp01 = (v) => Math.max(0, Math.min(1, v));
  const ease = (p) => p * p * (3 - 2 * p);
  const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
  const waypoints = PATHS.map((path, robot) =>
    path.map(([x, y], time) => ({ robot, time, x, y, id: `R${robot + 1}:${time}` }))
  );

  // r: the smallest gap between two robots at the same timestep. Two waypoints closer than r must be
  // visited at different times, so their order has to be kept.
  let r = Infinity;
  for (let t = 0; t <= T; t++) {
    for (let a = 0; a < R; a++) {
      for (let b = a + 1; b < R; b++) r = Math.min(r, dist(waypoints[a][t], waypoints[b][t]));
    }
  }

  // ---- KD-tree over every waypoint a robot moves into (each action's goal) ----
  const goals = [];
  waypoints.forEach((wps) => wps.slice(1).forEach((w) => goals.push(w)));

  function build(points, rect, depth) {
    const node = { points, rect, depth };
    if (points.length <= LEAF_SIZE) {
      node.leaf = true;
      return node;
    }
    const spread = (k) => Math.max(...points.map((p) => p[k])) - Math.min(...points.map((p) => p[k]));
    const axis = spread("x") >= spread("y") ? "x" : "y";
    const sorted = points.slice().sort((p, q) => p[axis] - q[axis]);
    const mid = Math.floor(sorted.length / 2);
    const cut = (sorted[mid - 1][axis] + sorted[mid][axis]) / 2;
    const [x0, y0, x1, y1] = rect;
    node.axis = axis;
    node.cut = cut;
    node.left = build(sorted.slice(0, mid), axis === "x" ? [x0, y0, cut, y1] : [x0, y0, x1, cut], depth + 1);
    node.right = build(sorted.slice(mid), axis === "x" ? [cut, y0, x1, y1] : [x0, cut, x1, y1], depth + 1);
    return node;
  }

  const root = build(goals, [0, 0, W, H], 0);
  const nodes = [];
  for (const queue = [root]; queue.length; ) {
    const n = queue.shift();
    nodes.push(n);
    if (!n.leaf) queue.push(n.left, n.right);
  }
  const splits = nodes.filter((n) => !n.leaf);
  const leaves = [];
  (function walk(n) {
    if (n.leaf) leaves.push(n);
    else {
      walk(n.left);
      walk(n.right);
    }
  })(root);
  const depthMax = Math.max(...leaves.map((n) => n.depth));
  nodes.forEach((n) => {
    if (!n.leaf) n.left.parent = n.right.parent = n;
  });
  const leafOf = new Map();
  leaves.forEach((n) => n.points.forEach((p) => leafOf.set(p, n)));

  // ---- SAGE: sweep through time, search radius r around the start of every action ----
  const touches = (q, rect) => {
    const cx = Math.max(rect[0], Math.min(q.x, rect[2]));
    const cy = Math.max(rect[1], Math.min(q.y, rect[3]));
    return Math.hypot(q.x - cx, q.y - cy) <= r;
  };

  const queries = [];
  const edges = [];
  for (let a = 0; a < T; a++) {
    for (let i = 0; i < R; i++) {
      const q = waypoints[i][a];
      const visited = new Set();
      (function visit(n) {
        if (!touches(q, n.rect)) return;
        visited.add(n);
        if (!n.leaf) {
          visit(n.left);
          visit(n.right);
        }
      })(root);
      const searched = leaves.filter((n) => visited.has(n));
      // The search also returns the robot's own waypoints (at least the one it stands on, as the goal
      // of its previous action). SAGE skips those straight away, so they are left out of the picture.
      const candidates = searched
        .flatMap((n) => n.points)
        .filter((p) => p.robot !== i && dist(p, q) < r)
        .sort((p, s) => p.robot - s.robot || p.time - s.time);
      const linked = new Map();
      const decisions = candidates.map((c) => {
        if (linked.has(c.robot)) return { c, kind: "covered", by: linked.get(c.robot) };
        if (c.time > a) {
          linked.set(c.robot, c);
          const edge = { from: q, to: c };
          edges.push(edge);
          return { c, kind: "edge", edge };
        }
        return { c, kind: "earlier" };
      });
      queries.push({ q, visited, searched, candidates, decisions });
    }
  }

  // ---- Timeline (seconds) ----
  const timeline = [];
  let clock = 0;
  const add = (kind, dur, data) => {
    const seg = Object.assign({ kind, start: clock, dur }, data);
    timeline.push(seg);
    clock += dur;
    return seg;
  };

  // The first search and the first time each rule applies run slowly enough to read the caption.
  add("intro", 2.8);
  const buildStart = add("root", 1.4).start;
  const splitSegs = splits.map((node, k) => add("split", 0.7, { node, k }));
  add("built", 1.2);
  const searchStart = clock;
  const firstOfKind = {};
  queries.forEach((query, n) => {
    const first = n === 0;
    const empty = !query.candidates.length;
    add("circle", first ? 1.4 : empty ? 0.2 : 0.35, { query, first });
    add("visit", first ? 1.8 : empty ? 0.35 : 0.45, { query, first });
    add("check", first ? 0.8 : empty ? 0.25 : 0.3, { query });
    query.decisions.forEach((d) => {
      const fresh = !firstOfKind[d.kind];
      firstOfKind[d.kind] = true;
      d.seg = add("decide", fresh ? 2.3 : 0.75, { query, d });
      if (d.edge) d.edge.seg = d.seg;
    });
    if (!empty) add("rest", 0.2, { query });
  });
  add("done", 4);
  const DURATION = clock;
  const phaseStarts = [0, buildStart, searchStart];

  // ---- Drawing ----
  const el = (name, attrs, parent) => {
    const e = document.createElementNS(NS, name);
    Object.keys(attrs).forEach((k) => e.setAttribute(k, attrs[k]));
    if (parent) parent.appendChild(e);
    return e;
  };
  const set = (e, attrs) => Object.keys(attrs).forEach((k) => e.setAttribute(k, attrs[k]));
  const text = (parent, content, attrs) => {
    const t = el("text", attrs, parent);
    t.textContent = content;
    return t;
  };
  const marker = (defs, id, color) => {
    const m = el("marker", {
      id,
      viewBox: "0 0 10 10",
      refX: 6,
      refY: 5,
      markerWidth: 4,
      markerHeight: 4,
      orient: "auto-start-reverse",
      markerUnits: "strokeWidth"
    }, defs);
    el("path", { d: "M0 0.5 L9 5 L0 9.5 z", fill: color }, m);
  };

  // Space panel
  space.setAttribute("viewBox", `0 0 ${W} ${H}`);
  const defs = el("defs", {}, space);
  marker(defs, "kd-arrow", EDGE);
  marker(defs, "kd-arrow-hi", HI);

  const gCells = el("g", {}, space);
  const cellRects = new Map(
    leaves.map((n) => [n, el("rect", rectAttrs(n.rect, { fill: HI, "fill-opacity": 0 }), gCells)])
  );
  const focusRect = el("rect", { fill: "#fff", "fill-opacity": 0.07, stroke: "#fff", "stroke-width": 1.5, opacity: 0 }, gCells);

  const gSplits = el("g", {}, space);
  const splitLines = new Map(
    splits.map((n) => {
      const [x0, y0, x1, y1] = n.rect;
      const c = n.axis === "x" ? [n.cut, y0, n.cut, y1] : [x0, n.cut, x1, n.cut];
      const len = Math.hypot(c[2] - c[0], c[3] - c[1]);
      const line = el("line", {
        x1: c[0], y1: c[1], x2: c[2], y2: c[3],
        stroke: "#7d8da3", "stroke-width": 1.5, "stroke-dasharray": len, opacity: 0
      }, gSplits);
      line.len = len;
      return [n, line];
    })
  );

  const gPaths = el("g", { "stroke-linecap": "round" }, space);
  const pathSegs = waypoints.map((wps, i) =>
    wps.slice(1).map((w, k) => el("line", {
      x1: wps[k].x, y1: wps[k].y, x2: w.x, y2: w.y, stroke: COLORS[i], "stroke-opacity": 0.45
    }, gPaths))
  );

  const gEdges = el("g", { fill: "none", "stroke-linecap": "round" }, space);
  edges.forEach((e) => {
    e.path = el("path", { stroke: EDGE }, gEdges);
  });

  const gQuery = el("g", { opacity: 0 }, space);
  const qCircle = el("circle", { fill: HI, "fill-opacity": 0.08, stroke: HI, "stroke-width": 2, "stroke-dasharray": "6 5" }, gQuery);
  const qRadius = el("line", { stroke: HI, "stroke-width": 1.5 }, gQuery);
  const qLabel = text(gQuery, "r", { fill: HI, "font-style": "italic", "font-weight": 700, "text-anchor": "middle" });

  const gPoints = el("g", {}, space);
  const dots = waypoints.map((wps, i) =>
    wps.map((w) => {
      const g = el("g", {}, gPoints);
      const shape = w.time === 0 ? el("rect", { fill: COLORS[i] }, g) : el("circle", { cx: w.x, cy: w.y, fill: COLORS[i] }, g);
      const label = text(g, String(w.time), {
        x: w.x, y: w.y, dy: "0.35em", "text-anchor": "middle", fill: "#000", "font-weight": 700
      });
      return { w, g, shape, label };
    })
  );
  const names = waypoints.map((wps, i) => text(gPoints, `R${i + 1}`, { fill: "#fff", "font-weight": 700, "text-anchor": "middle", dy: "0.35em" }));

  const gRings = el("g", { fill: "none" }, space);
  const rings = new Map(goals.map((w) => [w, el("circle", { cx: w.x, cy: w.y, opacity: 0 }, gRings)]));
  const qRing = el("circle", { stroke: HI, opacity: 0 }, gRings);

  function rectAttrs(rect, extra) {
    return Object.assign({ x: rect[0], y: rect[1], width: rect[2] - rect[0], height: rect[3] - rect[1] }, extra);
  }

  // Tree panel
  tree.setAttribute("viewBox", `0 0 ${TW} ${TH}`);
  const tdefs = el("defs", {}, tree);
  marker(tdefs, "kd-arrow-chip", "#e5e7eb");
  text(tree, "KD-tree", { x: 18, y: 32, fill: "#fff", "font-size": 19, "font-weight": 700 });
  text(tree, "splits along x or y · up to 2 waypoints per leaf", { x: 18, y: 52, fill: "#9aa4b1", "font-size": 11.5 });

  const LEVEL0 = 90;
  const LEVEL_GAP = 50;
  const LEAF_Y = LEVEL0 + depthMax * LEVEL_GAP + 4;
  const spacing = (TW - 28) / leaves.length;
  leaves.forEach((n, k) => {
    n.tx = 14 + spacing * (k + 0.5);
  });
  (function place(n) {
    if (!n.leaf) {
      place(n.left);
      place(n.right);
      n.tx = (n.left.tx + n.right.tx) / 2;
    }
    n.ty = n.leaf ? LEAF_Y : LEVEL0 + n.depth * LEVEL_GAP;
  })(root);

  const gLinks = el("g", { stroke: "#4b5563", "stroke-width": 1.5 }, tree);
  const gNodes = el("g", {}, tree);
  nodes.forEach((n) => {
    if (n.parent) {
      n.link = el("line", { x1: n.parent.tx, y1: n.parent.ty + 13, x2: n.tx, y2: n.ty - (n.leaf ? 14 : 13) }, gLinks);
    }
    n.g = el("g", {}, gNodes);
    if (n.leaf) {
      n.box = el("rect", { x: n.tx - 22, y: n.ty - 14, width: 44, height: 28, rx: 6, fill: "#111", stroke: "#8a96a6", "stroke-width": 1.5 }, n.g);
      const pts = n.points.slice().sort((p, s) => p.robot - s.robot || p.time - s.time);
      pts.forEach((p, k) => {
        const x = n.tx + (pts.length === 1 ? 0 : k === 0 ? -10.5 : 10.5);
        el("circle", { cx: x, cy: n.ty, r: 8.5, fill: COLORS[p.robot] }, n.g);
        text(n.g, String(p.time), { x, y: n.ty, dy: "0.35em", "text-anchor": "middle", fill: "#000", "font-size": 10, "font-weight": 700 });
      });
    } else {
      n.box = el("circle", { cx: n.tx, cy: n.ty, r: 13, fill: "#111", stroke: "#8a96a6", "stroke-width": 1.5 }, n.g);
      n.label = text(n.g, n.axis, {
        x: n.tx, y: n.ty, dy: "0.35em", "text-anchor": "middle", fill: "#fff", "font-size": 13, "font-style": "italic", "font-weight": 700
      });
    }
  });

  const DEP_Y = LEAF_Y + 62;
  text(tree, "Dependencies", { x: 18, y: DEP_Y, fill: "#fff", "font-size": 16, "font-weight": 700 });
  const noneYet = text(tree, "none yet", { x: 18, y: DEP_Y + 30, fill: "#9aa4b1", "font-size": 13 });
  edges.forEach((e, k) => {
    const x = 18 + (k % 2) * 198;
    const y = DEP_Y + 16 + Math.floor(k / 2) * 34;
    e.chip = el("g", { opacity: 0 }, tree);
    [[e.from, x], [e.to, x + 92]].forEach(([w, cx]) => {
      el("rect", { x: cx, y, width: 54, height: 24, rx: 3, fill: COLORS[w.robot] }, e.chip);
      text(e.chip, w.id, { x: cx + 27, y: y + 12, dy: "0.35em", "text-anchor": "middle", fill: "#000", "font-size": 12, "font-weight": 700 });
    });
    el("line", { x1: x + 60, y1: y + 12, x2: x + 84, y2: y + 12, stroke: "#e5e7eb", "stroke-width": 2, "marker-end": "url(#kd-arrow-chip)" }, e.chip);
  });

  // ---- Size-dependent geometry: keep the waypoint numbers readable when the panel is narrow ----
  let K = 1;
  function curve(a, b, padA, padB) {
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy);
    const cx = (a.x + b.x) / 2 - (dy / len) * len * 0.3;
    const cy = (a.y + b.y) / 2 + (dx / len) * len * 0.3;
    const unit = (x, y) => {
      const l = Math.hypot(x, y);
      return [x / l, y / l];
    };
    const [ax, ay] = unit(cx - a.x, cy - a.y);
    const [bx, by] = unit(b.x - cx, b.y - cy);
    return `M${a.x + ax * padA} ${a.y + ay * padA} Q${cx} ${cy} ${b.x - bx * padB} ${b.y - by * padB}`;
  }

  function layout() {
    const width = space.getBoundingClientRect().width || W;
    K = Math.min(1.6, Math.max(1, 8 / (11 * (width / W))));
    const rad = 11 * K;
    dots.forEach((row) =>
      row.forEach(({ w, shape, label }) => {
        if (w.time === 0) set(shape, { x: w.x - rad, y: w.y - rad, width: 2 * rad, height: 2 * rad, rx: 2 * K });
        else set(shape, { r: rad });
        set(label, { "font-size": 11 * K });
      })
    );
    names.forEach((n, i) => {
      const w = waypoints[i][0];
      set(n, { x: w.x + NAME_OFFSETS[i][0] * K, y: w.y + NAME_OFFSETS[i][1] * K, "font-size": 14 * K });
    });
    rings.forEach((ring) => set(ring, { r: rad + 4.5 * K, "stroke-width": 2.2 * K }));
    set(qRing, { r: rad + 5 * K, "stroke-width": 3 * K });
    set(qLabel, { "font-size": 16 * K });
    pathSegs.forEach((row) => row.forEach((s) => set(s, { "stroke-width": 3 * K })));
    edges.forEach((e) => {
      set(e.path, { d: curve(e.from, e.to, rad + 3 * K, rad + 6 * K), "stroke-width": 2.5 * K });
      e.len = e.path.getTotalLength ? e.path.getTotalLength() : 100;
      set(e.path, { "stroke-dasharray": e.len });
    });
  }

  // ---- Rendering: a pure function of the timeline position t ----
  function segAt(t) {
    let found = timeline[0];
    for (const seg of timeline) {
      if (seg.start <= t) found = seg;
      else break;
    }
    return found;
  }

  const plural = (n, one, many) => `${n} ${n === 1 ? one : many}`;

  function caption(seg, query) {
    const q = query && query.q;
    switch (seg.kind) {
      case "intro":
        return ["Waypoints", "Each robot's path is one waypoint per timestep; R1:3 is robot 1 at timestep 3."];
      case "root":
        return ["Build", "Every waypoint a robot moves into goes into one KD-tree. Starting squares are never a destination, so they stay out."];
      case "split":
        return ["Build", `Split ${seg.k + 1} of ${splits.length}: cut this region in half at the median ${seg.node.axis}.`];
      case "built":
        return ["KD-tree ready", `${goals.length} waypoints in ${leaves.length} leaves, grouped by location.`];
      case "circle":
        return [`Search ${q.id}`, seg.first
          ? "SAGE sweeps through time. For each action, it looks for other robots' waypoints within r of where the action starts."
          : `Search within r of ${q.id}.`];
      case "visit":
        return [`Search ${q.id}`, `The circle touches ${query.searched.length} of ${leaves.length} leaves, so the tree skips the rest.`];
      case "check":
        return [`Search ${q.id}`, query.candidates.length
          ? `${plural(query.candidates.length, "waypoint", "waypoints")} of other robots within r.`
          : "No other robot within r."];
      case "decide": {
        const d = seg.d;
        const c = d.c;
        if (d.kind === "edge") {
          return [`Search ${q.id}`, `${c.id} comes later: add ${q.id} → ${c.id}, so R${c.robot + 1} waits until R${q.robot + 1} has moved on.`];
        }
        if (d.kind === "covered") {
          return [`Search ${q.id}`, `${c.id} is later too, but ${d.by.id} already links R${c.robot + 1}, and R${c.robot + 1}'s own order implies the rest. Skip.`];
        }
        return [`Search ${q.id}`, `${c.id} was here first, so this order is handled from R${c.robot + 1}'s side. Skip.`];
      }
      case "rest":
        return [`Search ${q.id}`, query.decisions.some((d) => d.kind === "edge") ? "Done with this action." : "No new dependency."];
      default:
        return ["Done", `${plural(edges.length, "dependency", "dependencies")}, identical to continuous ADG, found with ${queries.length} small searches instead of comparing every pair.`];
    }
  }

  function render(t) {
    const seg = segAt(t);
    const p = clamp01((t - seg.start) / seg.dur);
    const building = seg.kind === "root" || seg.kind === "split" || seg.kind === "built";
    const query = seg.query;
    const done = seg.kind === "done";

    // Which tree nodes the current search has evaluated, level by level.
    let reveal = -1;
    if (query) {
      if (seg.kind === "circle") reveal = -1;
      else if (seg.kind === "visit") reveal = p * (depthMax + 1);
      else reveal = depthMax + 1;
    }
    const evaluated = (n) => query && n.depth < reveal;

    // Waypoints and paths fade in one timestep at a time
    const appear = (k) => clamp01((t - (0.3 + k * 0.4)) / 0.3);
    names.forEach((n) => n.setAttribute("opacity", appear(0)));
    dots.forEach((row, i) =>
      row.forEach(({ w, g }, k) => {
        let o = appear(k);
        if (building && w.time === 0) o *= 0.3;
        if (query) {
          if (w === query.q) o = 1;
          else if (w.time === 0) o *= 0.3;
          else {
            let n = leafOf.get(w);
            while (n && !evaluated(n)) n = n.parent;
            if (n && !query.visited.has(n)) o *= 0.3;
          }
        }
        g.setAttribute("opacity", o);
        if (k > 0) pathSegs[i][k - 1].setAttribute("opacity", appear(k));
      })
    );

    // Build: split lines draw in, the region being split is outlined
    splits.forEach((n, k) => {
      const s = splitSegs[k];
      const line = splitLines.get(n);
      const q = clamp01((t - s.start) / (s.dur * 0.7));
      set(line, { opacity: t >= s.start ? 1 : 0, "stroke-dashoffset": line.len * (1 - ease(q)) });
    });
    if (seg.kind === "root") set(focusRect, rectAttrs(root.rect, { opacity: 1 - p * 0.5 }));
    else if (seg.kind === "split") set(focusRect, rectAttrs(seg.node.rect, { opacity: 1 }));
    else set(focusRect, { opacity: 0 });

    // Tree nodes appear as their parent is split
    nodes.forEach((n) => {
      const parentSeg = n.parent ? splitSegs[splits.indexOf(n.parent)] : null;
      const shown = n.parent ? t >= parentSeg.start + parentSeg.dur * 0.6 : t >= buildStart;
      let o = shown ? 1 : 0;
      let stroke = "#8a96a6";
      let width = 1.5;
      if (seg.kind === "split" && seg.node === n) {
        stroke = HI;
        width = 2.5;
      }
      if (query && evaluated(n)) {
        if (query.visited.has(n)) {
          stroke = HI;
          width = 2.5;
        } else o = 0.25;
      }
      if (query && n.parent && !evaluated(n)) {
        let up = n.parent;
        while (up && !evaluated(up)) up = up.parent;
        if (up && !query.visited.has(up)) o = 0.25;
      }
      set(n.g, { opacity: o });
      set(n.box, { stroke, "stroke-width": width });
      if (n.link) set(n.link, { opacity: o === 1 ? 1 : o, stroke: stroke === HI && n.parent && query ? HI : "#4b5563" });
      if (n.label) set(n.label, { opacity: t >= splitSegs[splits.indexOf(n)].start ? 1 : 0 });
    });

    // Search: cells the circle touches, the circle itself, candidates and decisions
    leaves.forEach((n) => {
      const cell = cellRects.get(n);
      set(cell, { "fill-opacity": query && evaluated(n) && query.visited.has(n) ? 0.13 : 0 });
    });
    if (query) {
      const q = query.q;
      const grow = seg.kind === "circle" ? ease(p) : 1;
      const rr = r * grow;
      set(gQuery, { opacity: 1 });
      set(qCircle, { cx: q.x, cy: q.y, r: Math.max(0.01, rr) });
      const ang = -Math.PI / 5;
      set(qRadius, { x1: q.x, y1: q.y, x2: q.x + Math.cos(ang) * rr, y2: q.y + Math.sin(ang) * rr, opacity: grow > 0.6 ? 1 : 0 });
      set(qLabel, { x: q.x + Math.cos(ang) * rr * 0.55 + 8 * K, y: q.y + Math.sin(ang) * rr * 0.55 - 6 * K, opacity: grow > 0.6 ? 1 : 0 });
      set(qRing, { cx: q.x, cy: q.y, opacity: 1 });
    } else {
      set(gQuery, { opacity: 0 });
      set(qRing, { opacity: 0 });
    }

    const showCandidates = query && (seg.kind === "check" || seg.kind === "decide" || seg.kind === "rest");
    rings.forEach((ring, w) => {
      let o = 0;
      let stroke = "#fff";
      let dash = "none";
      if (showCandidates && query.candidates.includes(w)) {
        o = 1;
        const d = query.decisions.find((x) => x.c === w);
        if (d && d.seg && t >= d.seg.start) {
          if (d.kind === "edge") stroke = HI;
          else {
            stroke = MUTED;
            dash = `${3 * K} ${3 * K}`;
          }
        }
      }
      set(ring, { opacity: o, stroke, "stroke-dasharray": dash });
    });

    // Dependencies: arrows in space and chips in the list
    let shownEdges = 0;
    edges.forEach((e) => {
      const s = e.seg;
      const on = t >= s.start;
      const drawn = clamp01((t - s.start) / 0.6);
      const fresh = t < s.start + s.dur && !done;
      set(e.path, {
        opacity: on ? 1 : 0,
        "stroke-dashoffset": e.len * (1 - ease(drawn)),
        stroke: fresh ? HI : EDGE,
        "marker-end": drawn >= 1 ? (fresh ? "url(#kd-arrow-hi)" : "url(#kd-arrow)") : "none"
      });
      const chipOn = t >= s.start + 0.3;
      set(e.chip, { opacity: chipOn ? 1 : 0 });
      if (chipOn) shownEdges++;
    });
    set(noneYet, { opacity: t >= buildStart && shownEdges === 0 ? 1 : 0 });

    // Caption
    const [title, body] = caption(seg, query);
    if (captionTitle.textContent !== title) captionTitle.textContent = title;
    if (captionText.textContent !== body) captionText.textContent = body;
  }

  // ---- Playback: shared controls (vizplayer.js) ----
  layout();
  const player = window.VizPlayer.create({
    card,
    stage,
    duration: DURATION,
    chapters: [
      { label: "Waypoints", start: phaseStarts[0] },
      { label: "Build KD-tree", start: phaseStarts[1] },
      { label: "Search & link", start: phaseStarts[2] }
    ],
    steps: timeline.map((seg) => seg.start),
    render
  });

  let pending = 0;
  const relayout = () => {
    cancelAnimationFrame(pending);
    pending = requestAnimationFrame(() => {
      layout();
      player.refresh();
    });
  };
  if ("ResizeObserver" in window) new ResizeObserver(relayout).observe(space);
  else window.addEventListener("resize", relayout);

  // Test hook: jump to a moment of the animation (used to check frames in a headless browser).
  card.kdSeek = player.seek;
  card.kdTimeline = { duration: DURATION, r, edges: edges.map((e) => `${e.from.id}->${e.to.id}`) };
})();
