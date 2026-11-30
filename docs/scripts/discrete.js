(function () {
  "use strict";

  // Discrete-space method animations (ADG, SAGE, MAGE, FORTED) on the running example. Each card shows
  // the grid world (except MAGE), the execution graph and the method's own bookkeeping, with a caption
  // for every step. Probes, cell lists, memory slots, searches and edges are all computed from PATHS
  // with the same rules as the methods, so each picture matches its algorithm. Playback controls come
  // from vizplayer.js.

  const cards = Array.from(document.querySelectorAll("[data-discrete-viz]"));
  if (!cards.length || !window.VizPlayer) return;

  const NS = "http://www.w3.org/2000/svg";
  const COLORS = ["#356EF4", "#9DFF1C", "#EC2BD2"];
  const HI = "#FFD400";
  const EDGE = "#c8c8c8";
  const CYAN = "#4bd8ff";
  const KEEP = "#33dd88";
  const DEL = "#ff5a52";
  const ORANGE = "#ff9f1c";
  const LINE = "#3a414b";
  const SOFT = "#9aa4b1";
  const MONO = 'SFMono-Regular, Consolas, "Liberation Mono", monospace';

  // ---- Running example: the cell [row, col] of R1, R2 and R3 at each timestep ----
  const PATHS = [
    [[2, 1], [2, 1], [1, 1], [0, 1]],
    [[1, 2], [1, 1], [1, 0], [1, 0]],
    [[3, 1], [3, 1], [2, 1], [1, 1]]
  ];
  const R = PATHS.length;
  const T = PATHS[0].length - 1; // actions per robot
  const keyOf = (cell) => cell.join(",");
  const cellLabel = (cell) => `[${cell[0]},${cell[1]}]`;
  const nodes = PATHS.map((path, robot) =>
    path.map((cell, time) => ({ robot, time, cell, key: keyOf(cell), id: `R${robot + 1}:${time}` }))
  );
  const node = (robot, time) => nodes[robot][time];
  const allNodes = nodes.flat();
  const byId = new Map(allNodes.map((n) => [n.id, n]));
  const edgeKey = (a, b) => `${a.id}>${b.id}`;
  const arrow = (a, b) => `${a.id} → ${b.id}`;
  const robotName = (i) => `R${i + 1}`;
  const listWords = (items) =>
    items.length <= 1 ? items.join("") : `${items.slice(0, -1).join(", ")} and ${items[items.length - 1]}`;
  const next = (n) => (n.time < T ? node(n.robot, n.time + 1) : null);

  // Cells in the order robots first reach them (the row order of the cell lists).
  const CELLS = [];
  for (let t = 0; t <= T; t++) {
    for (let i = 0; i < R; i++) {
      const n = node(i, t);
      if (!CELLS.some((c) => c.key === n.key)) CELLS.push({ key: n.key, cell: n.cell });
    }
  }
  // Every visit to each cell, in time order.
  const LISTS = new Map(CELLS.map((c) => [c.key, []]));
  for (let t = 0; t <= T; t++) for (let i = 0; i < R; i++) LISTS.get(node(i, t).key).push(node(i, t));

  // The dependency rule: the action leaving src's cell must finish before robot j's next arrival there.
  function laterVisit(src, j) {
    for (let b = src.time + 1; b <= T; b++) if (node(j, b).key === src.key) return node(j, b);
    return null;
  }
  const DEPS = [];
  for (let a = 0; a < T; a++) {
    for (let i = 0; i < R; i++) {
      for (let j = 0; j < R; j++) {
        if (j === i) continue;
        const to = laterVisit(node(i, a), j);
        if (to) DEPS.push({ from: node(i, a), to, key: edgeKey(node(i, a), to) });
      }
    }
  }
  const depsFrom = (n, edges) => DEPS.filter((d) => d.from === n && (!edges || edges.has(d.key)));

  // ADG's probes: each action is compared with the later actions of every other robot, in time order,
  // stopping at the first one that arrives in the cell it leaves.
  const SOURCES = [];
  const TARGETS = [];
  for (let i = 0; i < R; i++) for (let t = 0; t < T; t++) SOURCES.push(node(i, t));
  for (let j = 0; j < R; j++) for (let t = 1; t <= T; t++) TARGETS.push(node(j, t));
  const PROBES = [];
  SOURCES.forEach((src, row) => {
    for (let j = 0; j < R; j++) {
      if (j === src.robot) continue;
      for (let b = src.time + 1; b <= T; b++) {
        const dst = node(j, b);
        const kind = dst.key === src.key ? "edge" : "miss";
        PROBES.push({ src, dst, kind, row, col: j * T + b - 1 });
        if (kind === "edge") break;
      }
    }
  });

  // Reachability from n over the given inter-robot edges plus each robot's own next action, with the
  // breadth-first tree that reaches each action (used for MAGE's hover).
  function reachTree(n, edges) {
    const parent = new Map([[n.id, null]]);
    const queue = [n];
    while (queue.length) {
      const cur = queue.shift();
      [next(cur), ...depsFrom(cur, edges).map((d) => d.to)].filter(Boolean).forEach((o) => {
        if (parent.has(o.id)) return;
        parent.set(o.id, cur);
        queue.push(o);
      });
    }
    return parent;
  }

  // A path from a to b over the given edges, written "a → … → b" ("" if there is none).
  function pathIn(a, b, edges) {
    const parent = reachTree(a, edges);
    if (!parent.has(b.id)) return "";
    const path = [];
    for (let cur = b; cur; cur = parent.get(cur.id)) path.unshift(cur.id);
    return path.join(" → ");
  }

  // ---- Small helpers ----
  const clamp01 = (v) => Math.max(0, Math.min(1, v));
  const ease = (p) => p * p * (3 - 2 * p);
  const el = (name, attrs, parent) => {
    const e = document.createElementNS(NS, name);
    Object.keys(attrs).forEach((k) => e.setAttribute(k, attrs[k]));
    if (parent) parent.appendChild(e);
    return e;
  };
  const set = (e, attrs) => Object.keys(attrs).forEach((k) => e.setAttribute(k, attrs[k]));
  const txt = (parent, content, attrs) => {
    const t = el("text", attrs, parent);
    t.textContent = content;
    return t;
  };
  const title = (svg, content) => txt(svg, content, { x: 16, y: 26, fill: "#fff", "font-size": 17, "font-weight": 700 });

  function marker(defs, id, color) {
    const m = el("marker", {
      id, viewBox: "0 0 10 10", refX: 9, refY: 5, markerWidth: 4.2, markerHeight: 4.2,
      orient: "auto-start-reverse", markerUnits: "strokeWidth"
    }, defs);
    el("path", { d: "M0 0.5 L10 5 L0 9.5 z", fill: color }, m);
  }

  // A coloured action label ("R1:2") that can be shown, hidden and outlined.
  function chip(parent, x, y, w, h, size) {
    const g = el("g", { opacity: 0 }, parent);
    const ring = el("rect", { x: x - 2.5, y: y - 2.5, width: w + 5, height: h + 5, rx: 5, fill: "none", "stroke-width": 2 }, g);
    const rect = el("rect", { x, y, width: w, height: h, rx: 3 }, g);
    const label = txt(g, "", {
      x: x + w / 2, y: y + h / 2, dy: "0.35em", "text-anchor": "middle", fill: "#000",
      "font-size": size || 11, "font-weight": 700
    });
    return {
      show(n, ringColor, dim) {
        if (!n) {
          set(g, { opacity: 0 });
          return;
        }
        set(g, { opacity: dim ? 0.35 : 1 });
        set(rect, { fill: COLORS[n.robot] });
        set(ring, { stroke: ringColor || "none" });
        if (label.textContent !== n.id) label.textContent = n.id;
      }
    };
  }

  // Hover (mouse) or tap (touch) on an element; only used while the animation is not playing. While it
  // plays, onEnter returns false and the click falls through to the stage, which pauses it.
  function hoverable(target, onEnter, onLeave) {
    target.setAttribute("data-viz-hit", "");
    target.addEventListener("pointerenter", (e) => {
      if (e.pointerType !== "touch") onEnter();
    });
    target.addEventListener("pointerleave", (e) => {
      if (e.pointerType !== "touch") onLeave();
    });
    target.addEventListener("click", (e) => {
      if (onEnter(true) !== false) e.stopPropagation();
    });
  }

  // ---- Grid world panel ----
  const GW = 230;
  const GH = 246;
  const CELL = 50;
  const GX0 = 40;
  const GY0 = 36;
  const cellCenter = (cell) => [GX0 + cell[1] * CELL + CELL / 2, GY0 + cell[0] * CELL + CELL / 2];
  const PATH_OFFSET = [[-5, 0], [0, -5], [5, 0]];

  // A robot's position at a fractional time, moving cell to cell along its path.
  function positionAt(i, tau) {
    const a = Math.max(0, Math.min(T, Math.floor(tau)));
    const b = Math.min(T, a + 1);
    const f = clamp01(tau - a);
    const [x1, y1] = cellCenter(PATHS[i][a]);
    const [x2, y2] = cellCenter(PATHS[i][b]);
    return [x1 + (x2 - x1) * f, y1 + (y2 - y1) * f];
  }

  function buildGrid(svg) {
    svg.setAttribute("viewBox", `0 0 ${GW} ${GH}`);
    title(svg, "Grid world");
    const clock = txt(svg, "", { x: GW - 14, y: 26, "text-anchor": "end", fill: HI, "font-size": 13, "font-weight": 700 });
    const cellRects = new Map();
    CELLS.forEach(({ key, cell }) => {
      const x = GX0 + cell[1] * CELL;
      const y = GY0 + cell[0] * CELL;
      cellRects.set(key, el("rect", { x: x + 1, y: y + 1, width: CELL - 2, height: CELL - 2, rx: 4, fill: "#161a20", stroke: LINE }, svg));
      txt(svg, cellLabel(cell), { x: x + 5, y: y + 12, fill: "#6b7480", "font-size": 8.5, "font-family": MONO });
    });
    PATHS.forEach((path, i) => {
      const pts = path.map((cell) => {
        const [x, y] = cellCenter(cell);
        return `${x + PATH_OFFSET[i][0]},${y + PATH_OFFSET[i][1]}`;
      });
      el("polyline", { points: pts.join(" "), fill: "none", stroke: COLORS[i], "stroke-opacity": 0.5, "stroke-width": 2.5, "stroke-linejoin": "round" }, svg);
      const [gx, gy] = cellCenter(path[T]);
      el("circle", { cx: gx, cy: gy, r: 19, fill: "none", stroke: COLORS[i], "stroke-width": 2, "stroke-dasharray": "3 3" }, svg);
    });
    const robots = PATHS.map((_, i) => {
      const g = el("g", { opacity: 0 }, svg);
      el("rect", { x: -12, y: -12, width: 24, height: 24, rx: 4, fill: COLORS[i], stroke: "#000", "stroke-width": 1.5 }, g);
      txt(g, String(i + 1), { x: 0, y: 0, dy: "0.35em", "text-anchor": "middle", fill: "#000", "font-size": 13, "font-weight": 700 });
      const badge = txt(g, "", { x: 0, y: 23, "text-anchor": "middle", fill: "#e5e7eb", "font-size": 9.5, "font-weight": 700 });
      return { g, badge };
    });

    return {
      apply(s, p) {
        // Either explicit robots (two compared actions) or every robot at the step's time, moving
        // from timeFrom to time during the first part of the step.
        let shown;
        if (s.robots) shown = s.robots.map((r) => ({ robot: r.robot, tau: r.time, label: `t=${r.time}` }));
        else if (s.time === null) shown = [];
        else {
          const tau = s.timeFrom === null ? s.time : s.timeFrom + (s.time - s.timeFrom) * ease(clamp01(p / (s.move || 0.55)));
          shown = PATHS.map((_, i) => ({ robot: i, tau, label: "" }));
        }
        const sameCell = s.robots && shown.length === 2 &&
          keyOf(PATHS[shown[0].robot][shown[0].tau]) === keyOf(PATHS[shown[1].robot][shown[1].tau]);
        robots.forEach(({ g, badge }, i) => {
          const m = shown.find((x) => x.robot === i);
          if (!m) {
            set(g, { opacity: 0 });
            return;
          }
          let [x, y] = positionAt(i, m.tau);
          if (sameCell) x += shown[0].robot === i ? -10 : 10; // two compared robots sit side by side
          set(g, { opacity: 1, transform: `translate(${x} ${y})` });
          badge.textContent = m.label;
        });
        cellRects.forEach((rect, key) => {
          const c = s.cells[key];
          set(rect, c ? { stroke: c, "stroke-width": 3, fill: c, "fill-opacity": 0.16 } : { stroke: LINE, "stroke-width": 1.2, fill: "#161a20", "fill-opacity": 1 });
        });
        clock.textContent = s.time !== null && !s.robots ? `t = ${s.time}` : "";
      },
      // Transparent hover targets over each visited cell, above the robots (SAGE only).
      hits() {
        const hits = new Map();
        CELLS.forEach(({ key, cell }) => {
          const x = GX0 + cell[1] * CELL;
          const y = GY0 + cell[0] * CELL;
          hits.set(key, el("rect", { x: x + 3, y: y + 3, width: CELL - 6, height: CELL - 6, rx: 4, fill: "transparent" }, svg));
        });
        return hits;
      }
    };
  }

  // ---- Execution graph panel ----
  const PW = 470;
  const PH = 246;
  const COL = 112;
  const NW = 64;
  const NH = 26;
  const colX = (t) => 96 + t * COL;
  const rowY = (i) => 82 + i * 68;

  // Inter-robot edges leave the facing side of the source and enter the facing side of the target.
  // Edges that skip a row pass the middle row through the gap between its nodes.
  function edgePath(a, b) {
    const down = b.robot > a.robot;
    const x1 = colX(a.time);
    const x2 = colX(b.time);
    const y1 = rowY(a.robot) + (down ? NH / 2 : -NH / 2);
    const y2 = rowY(b.robot) + (down ? -NH / 2 - 1 : NH / 2 + 1);
    const spread = (v) => Math.max(-24, Math.min(24, v));
    const sx = x1 + spread((x2 - x1) * 0.12);
    const ex = x2 + spread((x1 - x2) * 0.12);
    if (Math.abs(b.robot - a.robot) === 1) {
      const my = (y1 + y2) / 2;
      return `M${sx} ${y1} C${sx} ${my} ${ex} ${my} ${ex} ${y2}`;
    }
    const gy = rowY(Math.min(a.robot, b.robot) + 1);
    let gx = (sx + ex) / 2;
    const col = Math.round((gx - colX(0)) / COL);
    if (Math.abs(gx - colX(col)) < NW / 2 + 10) gx = colX(col) + (ex >= sx ? COL / 2 : -COL / 2);
    const k1 = (gy - y1) * 0.6;
    const k2 = (y2 - gy) * 0.6;
    return `M${sx} ${y1} C${sx} ${y1 + k1} ${gx} ${gy - k1} ${gx} ${gy} C${gx} ${gy + k2} ${ex} ${y2 - k2} ${ex} ${y2}`;
  }

  function buildGraph(svg, uid) {
    svg.setAttribute("viewBox", `0 0 ${PW} ${PH}`);
    const defs = el("defs", {}, svg);
    const marks = { on: EDGE, new: HI, hl: HI, test: ORANGE, keep: KEEP, del: DEL, cut: DEL, reach: CYAN, chain: "#e5e7eb" };
    Object.keys(marks).forEach((k) => marker(defs, `${uid}-${k}`, marks[k]));
    const url = (k) => `url(#${uid}-${k})`;

    title(svg, "Execution graph");
    const chainEls = new Map();
    for (let t = 0; t <= T; t++) txt(svg, `t = ${t}`, { class: "dv-col", x: colX(t), y: 52, "text-anchor": "middle", fill: SOFT, "font-size": 11 });
    for (let i = 0; i < R; i++) {
      txt(svg, robotName(i), { class: "dv-row", x: 26, y: rowY(i), dy: "0.35em", "text-anchor": "middle", fill: "#fff", "font-size": 13, "font-weight": 700 });
      for (let t = 0; t < T; t++) {
        chainEls.set(edgeKey(node(i, t), node(i, t + 1)), el("line", {
          x1: colX(t) + NW / 2 + 3, y1: rowY(i), x2: colX(t + 1) - NW / 2 - 2, y2: rowY(i),
          stroke: "#e5e7eb", "stroke-width": 1.8, "stroke-dasharray": "5 4", "marker-end": url("chain")
        }, svg));
      }
    }
    const probe = el("line", { stroke: HI, "stroke-width": 2, "stroke-dasharray": "5 4", opacity: 0 }, svg);
    const edgeEls = new Map();
    const gEdges = el("g", { fill: "none", "stroke-linecap": "round" }, svg);
    DEPS.forEach((d) => {
      const path = el("path", { d: edgePath(d.from, d.to), stroke: EDGE, "stroke-width": 2.2, opacity: 0 }, gEdges);
      edgeEls.set(d.key, { path, len: path.getTotalLength ? path.getTotalLength() : 200 });
    });
    const nodeEls = new Map();
    allNodes.forEach((n) => {
      const x = colX(n.time);
      const y = rowY(n.robot);
      const g = el("g", {}, svg);
      const ring = el("rect", { x: x - NW / 2 - 4, y: y - NH / 2 - 4, width: NW + 8, height: NH + 8, rx: 7, fill: "none", "stroke-width": 2.5, stroke: "none" }, g);
      el("rect", { x: x - NW / 2, y: y - NH / 2, width: NW, height: NH, rx: 4, fill: COLORS[n.robot] }, g);
      txt(g, cellLabel(n.cell), { class: "dv-node-label", x, y, dy: "0.35em", "text-anchor": "middle", fill: "#000", "font-size": 12, "font-weight": 700, "font-family": MONO });
      nodeEls.set(n.id, { g, ring });
    });

    const RING = { src: HI, cur: HI, stack: HI, dst: "#fff", reach: CYAN };
    return {
      nodeEls,
      apply(s, p) {
        edgeEls.forEach(({ path, len }, key) => {
          const fx = s.edgeFx[key];
          if (!s.edges.has(key) && !fx) {
            set(path, { opacity: 0 });
            return;
          }
          const style = fx || "on";
          let opacity = fx || !s.dimEdges ? 1 : 0.18;
          let dash = "none";
          let offset = 0;
          let head = url(style);
          if (style === "new") {
            const drawn = ease(clamp01(p / (s.draw || 0.6)));
            dash = `${len}`;
            offset = len * (1 - drawn);
            if (drawn < 0.97) head = "none";
          } else if (style === "del") {
            dash = "6 5";
            opacity = 1 - 0.8 * ease(clamp01((p - 0.35) / 0.65));
          } else if (style === "cut") {
            dash = "6 5"; // a deleted edge, held on screen (MAGE hover)
          }
          set(path, { opacity, stroke: marks[style], "stroke-dasharray": dash, "stroke-dashoffset": offset, "marker-end": head, "stroke-width": style === "on" ? 2.2 : 2.8 });
        });
        chainEls.forEach((line, key) => {
          const fx = s.chainFx && s.chainFx[key];
          set(line, {
            stroke: fx ? CYAN : "#e5e7eb", "stroke-width": fx ? 2.6 : 1.8,
            "marker-end": fx ? url("reach") : url("chain"), opacity: fx || !s.dimEdges ? 1 : 0.25
          });
        });
        if (s.probe) {
          const { from, to, kind } = s.probe;
          set(probe, {
            x1: colX(from.time), y1: rowY(from.robot), x2: colX(to.time), y2: rowY(to.robot), opacity: 1,
            stroke: kind === "edge" ? HI : SOFT, "stroke-dasharray": kind === "edge" ? "none" : "5 4"
          });
        } else set(probe, { opacity: 0 });
        nodeEls.forEach(({ g, ring }, id) => {
          const style = s.nodes[id];
          set(ring, { stroke: (style && RING[style]) || "none" });
          set(g, { opacity: style === "dim" ? 0.3 : 1 });
        });
      }
    };
  }

  // ---- Method panels ----
  const QW = 260;
  const QH = 246;

  // ADG: one square per pair of actions; it fills in as each pair is probed. Same-robot pairs and pairs
  // where the other robot's action is not later are never checked (hatched).
  function adgPanel(svg) {
    svg.setAttribute("viewBox", `0 0 ${QW} ${QH}`);
    title(svg, "Pairs checked");
    const counter = txt(svg, "", { x: QW - 14, y: 26, "text-anchor": "end", fill: SOFT, "font-size": 11.5 });
    const N = SOURCES.length;
    const C = 19;
    const MX = 58;
    const MY = 68;
    txt(svg, "arrives at", { x: MX + (N * C) / 2, y: 41, "text-anchor": "middle", fill: SOFT, "font-size": 10.5 });
    const mid = MY + (N * C) / 2;
    txt(svg, "leaves", { x: 16, y: mid, "text-anchor": "middle", fill: SOFT, "font-size": 10.5, transform: `rotate(-90 16 ${mid})` });
    const header = (x, y, n) => {
      el("circle", { cx: x, cy: y, r: 7.5, fill: COLORS[n.robot] }, svg);
      txt(svg, String(n.time), { x, y, dy: "0.35em", "text-anchor": "middle", fill: "#000", "font-size": 9.5, "font-weight": 700 });
    };
    SOURCES.forEach((n, r) => header(MX - 13, MY + r * C + C / 2, n));
    TARGETS.forEach((n, c) => header(MX + c * C + C / 2, MY - 12, n));
    const cells = [];
    SOURCES.forEach((src, r) => {
      TARGETS.forEach((dst, c) => {
        const skip = src.robot === dst.robot || dst.time <= src.time;
        const x = MX + c * C + 1.5;
        const y = MY + r * C + 1.5;
        const rect = el("rect", { x, y, width: C - 3, height: C - 3, rx: 3, fill: skip ? "#0c0f13" : "#1a1f26" }, svg);
        if (skip) el("line", { x1: x + 4, y1: y + C - 7, x2: x + C - 7, y2: y + 4, stroke: "#262b33", "stroke-width": 1.5 }, svg);
        cells.push({ rect, skip });
      });
    });
    for (let g = 1; g < R; g++) {
      el("line", { x1: MX + g * T * C, y1: MY - 2, x2: MX + g * T * C, y2: MY + N * C + 1, stroke: LINE }, svg);
      el("line", { x1: MX - 2, y1: MY + g * T * C, x2: MX + N * C + 1, y2: MY + g * T * C, stroke: LINE }, svg);
    }
    const cursor = el("rect", { width: C - 1, height: C - 1, rx: 4, fill: "none", stroke: "#fff", "stroke-width": 2, opacity: 0 }, svg);
    const FILL = { edge: HI, miss: "#4b5563" };
    return {
      apply(ps) {
        const marks = new Map(ps.marks || []);
        cells.forEach(({ rect, skip }, idx) => {
          if (!skip) set(rect, { fill: FILL[marks.get(idx)] || "#1a1f26" });
        });
        if (ps.current >= 0) {
          set(cursor, { x: MX + (ps.current % N) * C + 0.5, y: MY + Math.floor(ps.current / N) * C + 0.5, opacity: 1 });
        } else set(cursor, { opacity: 0 });
        counter.textContent = ps.probes ? `${ps.probes} probes · ${ps.found} found` : "";
      }
    };
  }

  // SAGE: a list of visits per cell. FORTED: a single slot per cell. Same rows, so they compare directly.
  function cellPanel(svg, mode) {
    svg.setAttribute("viewBox", `0 0 ${QW} ${QH}`);
    title(svg, mode === "sage" ? "Cell lists" : "Last visitor per cell");
    const rows = new Map();
    CELLS.forEach(({ key, cell }, k) => {
      const y = 44 + k * 33;
      txt(svg, cellLabel(cell), { x: 16, y: y + 13, dy: "0.35em", fill: "#cbd2da", "font-size": 12, "font-family": MONO });
      const box = el("rect", { x: 58, y, width: QW - 68, height: 26, rx: 5, fill: "#111", stroke: LINE, "stroke-width": 1.2 }, svg);
      const list = LISTS.get(key);
      const chips = Array.from({ length: mode === "sage" ? list.length : 1 }, (_, n) => chip(svg, 63 + n * 60, y + 3, 54, 20));
      const status = mode === "forted" ? txt(svg, "", { x: 128, y: y + 13, dy: "0.35em", "font-size": 11, "font-weight": 700 }) : null;
      const hit = el("rect", { x: 6, y: y - 3, width: QW - 12, height: 32, fill: "transparent" }, svg);
      rows.set(key, { box, chips, status, list, hit });
    });
    return {
      rows,
      apply(ps) {
        rows.forEach(({ box, chips, status, list }, key) => {
          if (mode === "sage") {
            // Only the visits involved in the current step are outlined; the hovered list gets a border.
            const hovered = ps.hover === key;
            set(box, { stroke: hovered ? "#fff" : LINE, "stroke-width": hovered ? 2 : 1.2 });
            const visible = (ps.counts && ps.counts[key]) || 0;
            const srcs = ps.srcs || [];
            const dsts = ps.dsts || [];
            chips.forEach((c, n) => {
              const nd = list[n];
              const ring = srcs.includes(nd.id) ? HI : dsts.includes(nd.id) ? "#fff" : null;
              c.show(n < visible ? nd : null, ring, ps.hover && !hovered);
            });
          } else {
            const current = ps.row === key;
            set(box, { stroke: current ? HI : LINE, "stroke-width": current ? 2 : 1.2 });
            const stored = ps.slots ? ps.slots[key] : null;
            chips[0].show(stored || null, current ? HI : null);
            const st = current && ps.status ? ps.status : "";
            status.textContent = st;
            set(status, { fill: st.startsWith("+") ? HI : SOFT });
          }
        });
      }
    };
  }

  // MAGE: the depth-first search stack, the current reachable set, which actions are explored, and
  // the edges removed so far.
  function magePanel(svg) {
    svg.setAttribute("viewBox", `0 0 ${QW} ${QH}`);
    title(svg, "Depth-first search");
    const label = (y, content) => txt(svg, content, { x: 16, y, fill: SOFT, "font-size": 11 });
    label(50, "Stack");
    const stack = Array.from({ length: 4 }, (_, n) => chip(svg, 16 + n * 60, 57, 48, 20));
    const seps = Array.from({ length: 3 }, (_, n) => txt(svg, "›", { x: 16 + n * 60 + 54, y: 67, dy: "0.35em", "text-anchor": "middle", fill: SOFT, "font-size": 14, opacity: 0 }));
    const reachLabel = label(100, "");
    const reach = Array.from({ length: 6 }, (_, n) => chip(svg, 16 + n * 40, 107, 36, 20, 10.5));
    label(150, "Explored once");
    const dots = allNodes.map((n, k) => el("circle", { cx: 22 + k * 19, cy: 165, r: 6.5, fill: "#2a2f36" }, svg));
    label(196, "Removed");
    const removed = Array.from({ length: 2 }, (_, n) => {
      const x = 16 + n * 122;
      const a = chip(svg, x, 203, 44, 20);
      const b = chip(svg, x + 62, 203, 44, 20);
      const arrowText = txt(svg, "→", { x: x + 53, y: 213, dy: "0.35em", "text-anchor": "middle", fill: DEL, "font-size": 13, "font-weight": 700, opacity: 0 });
      return { a, b, arrowText };
    });
    return {
      apply(ps) {
        const st = ps.stack || [];
        stack.forEach((c, n) => c.show(byId.get(st[n]) || null, n === st.length - 1 ? HI : null));
        seps.forEach((s, n) => set(s, { opacity: n < st.length - 1 ? 1 : 0 }));
        reachLabel.textContent = ps.reachOf ? `Reachable from ${ps.reachOf}` : "Reachable";
        const rs = (ps.reach || []).filter((id) => id !== ps.reachOf);
        reach.forEach((c, n) => c.show(byId.get(rs[n]) || null, ps.hit && ps.hit === rs[n] ? DEL : null));
        const explored = new Set(ps.explored || []);
        dots.forEach((d, k) => set(d, { fill: explored.has(allNodes[k].id) ? COLORS[allNodes[k].robot] : "#2a2f36" }));
        // While hovering, the deleted edges made redundant by the hovered action's reach are outlined.
        removed.forEach(({ a, b, arrowText }, n) => {
          const d = (ps.removed || [])[n];
          const cut = d && ps.cut && ps.cut.includes(d.key);
          const dim = d && ps.cut && !cut;
          a.show(d ? d.from : null, cut ? DEL : null, dim);
          b.show(d ? d.to : null, cut ? DEL : null, dim);
          set(arrowText, { opacity: d ? (dim ? 0.35 : 1) : 0 });
        });
      }
    };
  }

  // ---- Steps: each mode produces a list of full states, one per step ----
  function makeSteps() {
    const steps = [];
    let last = null;
    return {
      steps,
      push(dur, s) {
        const step = Object.assign({
          dur, phase: null, title: "", text: "",
          time: null, timeFrom: null, move: 0.55, robots: null, cells: {},
          edges: last ? last.edges : new Set(), edgeFx: {}, chainFx: null, dimEdges: false,
          probe: null, nodes: {}, panel: last ? last.panel : {}
        }, s);
        steps.push(step);
        last = step;
      }
    };
  }

  const MODES = {};

  MODES.adg = ({ panelSvg }) => {
    const panel = adgPanel(panelSvg);
    const S = makeSteps();
    S.push(3, {
      phase: 0, title: "ADG", time: 0,
      text: "Test every action against every later action of every other robot, one pair at a time. Each square on the right is one pair; hatched squares are never checked."
    });
    const edges = new Set();
    const marks = [];
    let found = 0;
    let firstEdge = true;
    PROBES.forEach((pr, n) => {
      const idx = pr.row * SOURCES.length + pr.col;
      marks.push([idx, pr.kind]);
      const fx = {};
      if (pr.kind === "edge") {
        edges.add(edgeKey(pr.src, pr.dst));
        fx[edgeKey(pr.src, pr.dst)] = "new";
        found++;
      }
      const c1 = cellLabel(pr.src.cell);
      const c2 = cellLabel(pr.dst.cell);
      const text = pr.kind === "miss"
        ? `${pr.src.id} leaves ${c1}, ${pr.dst.id} arrives at ${c2}: different cells, so no dependency (grey square).`
        : `${pr.src.id} leaves ${c1} and ${pr.dst.id} arrives there later: add ${arrow(pr.src, pr.dst)}, then move on to the next robot.`;
      const dur = n < 2 ? 2.2 : pr.kind === "edge" ? (firstEdge ? 2.8 : 1.2) : 0.22;
      if (pr.kind === "edge") firstEdge = false;
      S.push(dur, {
        phase: pr.src.robot,
        title: `Probe ${n + 1}`,
        text,
        robots: [{ robot: pr.src.robot, time: pr.src.time }, { robot: pr.dst.robot, time: pr.dst.time }],
        cells: pr.src.key === pr.dst.key ? { [pr.src.key]: HI } : { [pr.src.key]: HI, [pr.dst.key]: "#ffffff" },
        probe: { from: pr.src, to: pr.dst, kind: pr.kind },
        edges: new Set(edges),
        edgeFx: fx,
        nodes: { [pr.src.id]: "src", [pr.dst.id]: "dst" },
        panel: { marks: marks.slice(), current: idx, probes: n + 1, found }
      });
    });
    S.push(4.5, {
      title: "Done", time: 0,
      text: `${PROBES.length} probes to find ${found} dependencies. The number of pairs grows as R²T², so ADG slows down fast for big teams and long paths.`,
      panel: { marks: marks.slice(), current: -1, probes: PROBES.length, found }
    });
    return { chapters: ["R1's actions", "R2's actions", "R3's actions"], steps: S.steps, apply: panel.apply };
  };

  MODES.sage = ({ panelSvg, grid }) => {
    const panel = cellPanel(panelSvg, "sage");
    const S = makeSteps();
    S.push(2, { phase: 0, title: "SAGE", time: 0, text: "Keep one list per cell, holding every visit to it in time order." });

    // Build: one visit at a time, highlighting the cell it goes into.
    const counts = {};
    let firstVisit = true;
    for (let t = 0; t <= T; t++) {
      for (let i = 0; i < R; i++) {
        const n = node(i, t);
        counts[n.key] = (counts[n.key] || 0) + 1;
        const where = cellLabel(n.cell);
        const moved = i === 0 && t > 0;
        const text = t === 0
          ? `${n.id} starts in ${where}: begin ${where}'s list with it.`
          : `${moved ? `t = ${t}: the robots move. ` : ""}${n.id} is in ${where}: append it to ${where}'s list.`;
        S.push(firstVisit ? 2.2 : moved ? 1.1 : 0.75, {
          phase: 0, title: `Build · ${n.id}`, text, time: t, timeFrom: moved ? t - 1 : null,
          cells: { [n.key]: HI },
          panel: { counts: Object.assign({}, counts), srcs: [n.id] }
        });
        firstVisit = false;
      }
    }

    // Link: one cell at a time. Follow the cell forward in time from each visit and add an edge to the
    // next visit by each other robot, one edge per step.
    const full = Object.assign({}, counts);
    const edges = new Set();
    let firstLink = true;
    CELLS.forEach(({ key, cell }) => {
      const where = cellLabel(cell);
      const deps = DEPS.filter((d) => d.from.key === key).sort((a, b) => a.from.time - b.from.time || a.to.time - b.to.time);
      if (!deps.length) {
        const visitors = Array.from(new Set(LISTS.get(key).map((n) => robotName(n.robot))));
        S.push(1, {
          phase: 1, title: `Link · ${where}`, time: LISTS.get(key)[0].time, cells: { [key]: HI },
          text: `Only ${listWords(visitors)} ever ${visitors.length > 1 ? "visit" : "visits"} ${where}, so its list adds no edges.`,
          panel: { counts: full }
        });
        return;
      }
      deps.forEach((d, k) => {
        edges.add(d.key);
        const sameSource = k > 0 && deps[k - 1].from === d.from;
        const text = sameSource
          ? `Further on, ${robotName(d.to.robot)} arrives at t = ${d.to.time}: add ${arrow(d.from, d.to)}.`
          : `${d.from.id} is in ${where} at t = ${d.from.time}. Moving forward in time, ${robotName(d.to.robot)} is the next other robot to arrive, at t = ${d.to.time}: add ${arrow(d.from, d.to)}.`;
        S.push(firstLink ? 3.4 : 2.2, {
          phase: 1, title: `Link · ${where}`, text, time: d.to.time, timeFrom: d.from.time, move: 0.7, draw: 0.85,
          cells: { [key]: HI }, edges: new Set(edges), edgeFx: { [d.key]: "new" },
          nodes: { [d.from.id]: "src", [d.to.id]: "dst" },
          panel: { counts: full, srcs: [d.from.id], dsts: [d.to.id] }
        });
        firstLink = false;
      });
    });
    S.push(4.5, {
      title: "Done", time: 0, panel: { counts: full },
      text: `${edges.size} dependencies, exactly ADG's graph. Hover over a cell list or a grid cell to see the dependencies it produced.`
    });

    // Hover a list (or its cell in the grid world): the cell, the edges it produced, and the visits involved.
    const hover = (key, s) => {
      const where = cellLabel(CELLS.find((c) => c.key === key).cell);
      const deps = DEPS.filter((d) => d.from.key === key && s.edges.has(d.key));
      const nodeFx = {};
      deps.forEach((d) => {
        nodeFx[d.from.id] = "src";
        nodeFx[d.to.id] = "dst";
      });
      return Object.assign({}, s, {
        title: `${where}'s list`,
        text: deps.length
          ? `Added ${listWords(deps.map((d) => arrow(d.from, d.to)))}.`
          : `Added no dependencies: no other robot visits ${where} after these visits.`,
        robots: null, time: null, timeFrom: null, probe: null, cells: { [key]: HI },
        edgeFx: Object.fromEntries(deps.map((d) => [d.key, "hl"])), dimEdges: true, nodes: nodeFx,
        panel: Object.assign({}, s.panel, { hover: key, srcs: deps.map((d) => d.from.id), dsts: deps.map((d) => d.to.id) })
      });
    };
    const bindHover = (setHover) => {
      panel.rows.forEach((row, key) => hoverable(row.hit, (tap) => setHover(key, tap), () => setHover(null)));
      if (grid) grid.hits().forEach((hit, key) => hoverable(hit, (tap) => setHover(key, tap), () => setHover(null)));
    };
    return {
      chapters: ["Build cell lists", "Link within lists"], steps: S.steps, apply: panel.apply, hover, bindHover,
      tip: "When paused or finished, hover over a cell list or a grid cell to see the dependencies it added (tap on a touch screen)."
    };
  };

  MODES.forted = ({ panelSvg }) => {
    const panel = cellPanel(panelSvg, "forted");
    const S = makeSteps();
    S.push(2, { phase: 0, title: "FORTED", time: 0, text: "One pass through time, keeping only the last visitor of each cell." });
    const slots = {};
    const edges = new Set();
    const cells0 = {};
    for (let i = 0; i < R; i++) {
      slots[node(i, 0).key] = node(i, 0);
      cells0[node(i, 0).key] = HI;
    }
    S.push(2.4, {
      phase: 0, title: "t = 0", time: 0, cells: cells0,
      text: "Each robot's start cell stores it as the cell's last visitor.",
      panel: { slots: Object.assign({}, slots) }
    });
    const seen = {};
    for (let t = 1; t <= T; t++) {
      for (let i = 0; i < R; i++) {
        const n = node(i, t);
        const prev = slots[n.key];
        const kind = !prev ? "store" : prev.robot === i ? "own" : "edge";
        const fx = {};
        const nodeFx = { [n.id]: "cur" };
        let text;
        let status;
        const where = cellLabel(n.cell);
        if (kind === "edge") {
          // A consecutive visitor is always the next visit, so this edge is one of ADG's.
          const d = DEPS.find((x) => x.from === prev && x.to === n);
          if (d) {
            edges.add(d.key);
            fx[d.key] = "new";
          }
          nodeFx[prev.id] = "src";
          text = `${n.id} reaches ${where}, last visited by ${prev.id}: add ${arrow(prev, n)} and store ${n.id}.`;
          status = "+ edge, replaced";
        } else if (kind === "own") {
          text = `${robotName(i)} is still in ${where}, so ${n.id} just replaces its own entry. No edge.`;
          status = "same robot, replaced";
        } else {
          text = `${n.id} reaches ${where}, which nobody has visited: store ${n.id}.`;
          status = "stored";
        }
        slots[n.key] = n;
        const fresh = !seen[kind];
        seen[kind] = true;
        S.push(fresh ? 2.6 : kind === "edge" ? 1.4 : 0.8, {
          phase: t, title: `t = ${t} · ${robotName(i)}`, text, time: t, timeFrom: i === 0 ? t - 1 : null,
          cells: { [n.key]: HI }, edges: new Set(edges), edgeFx: fx, nodes: nodeFx,
          panel: { slots: Object.assign({}, slots), row: n.key, status }
        });
      }
    }
    S.push(4.5, {
      title: "Done", time: T, panel: { slots: Object.assign({}, slots) },
      text: `${edges.size} dependencies, the same graph MAGE produces here, in one pass with a single memory slot per cell.`
    });
    return { chapters: ["t = 0", "t = 1", "t = 2", "t = 3"], steps: S.steps, apply: panel.apply };
  };

  MODES.mage = ({ panelSvg, graph }) => {
    const panel = magePanel(panelSvg);
    const S = makeSteps();
    const edges = new Set(DEPS.map((d) => d.key));
    const byKey = new Map(DEPS.map((d) => [d.key, d]));
    const children = (n) => depsFrom(n, edges).map((d) => d.to).sort((a, b) => a.time - b.time);

    // A path from a to b in the current graph, ignoring the direct edge a -> b (to explain a deletion).
    function via(a, b) {
      const withoutDirect = new Set(edges);
      withoutDirect.delete(edgeKey(a, b));
      return pathIn(a, b, withoutDirect);
    }

    // MAGE's reduceGraph: depth-first, the robot's own next action first, then the other children in
    // time order; a child that is already reachable means its edge is redundant. Reachable sets are
    // memoised, so each action is explored once.
    const reachOf = new Map();
    const stack = [];
    const explored = [];
    const removed = [];
    const seen = {};
    let phase = 1;
    const sorted = (set) => allNodes.filter((n) => set.has(n.id)).map((n) => n.id);
    const panelState = (extra) => Object.assign({ stack: stack.map((n) => n.id), explored: explored.slice(), removed: removed.slice() }, extra);
    const pushStep = (dur, s) => S.push(dur, Object.assign({ phase, edges: new Set(edges) }, s));
    const stackNodes = () => Object.fromEntries(stack.map((n, k) => [n.id, k === stack.length - 1 ? "cur" : "stack"]));
    const reachNodes = (set, self) => Object.fromEntries(sorted(set).filter((id) => id !== self).map((id) => [id, "reach"]));

    S.push(2.6, {
      phase: 0, title: "MAGE", edges: new Set(edges),
      text: `Start from SAGE's graph with all ${edges.size} dependencies. Some of them are already implied by others.`,
      panel: panelState({})
    });

    function reduce(n) {
      if (reachOf.has(n.id)) {
        const fresh = !seen.memo;
        seen.memo = true;
        pushStep(fresh ? 2.4 : 1, {
          title: `Reuse ${n.id}`,
          text: `${n.id} was explored already, so its stored reachable set is reused instead of searching again.`,
          nodes: Object.assign(stackNodes(), { [n.id]: "dst" }),
          panel: panelState({ reachOf: n.id, reach: sorted(reachOf.get(n.id)) })
        });
        return reachOf.get(n.id);
      }
      const reach = new Set([n.id]);
      reachOf.set(n.id, reach);
      stack.push(n);
      const fresh = !seen.enter;
      seen.enter = true;
      pushStep(fresh ? 2.4 : 0.4, {
        title: `Visit ${n.id}`,
        text: fresh ? `Depth-first search from ${n.id}, following ${robotName(n.robot)}'s own next action first.` : `Visit ${n.id}.`,
        nodes: stackNodes(),
        panel: panelState({})
      });
      const nx = next(n);
      if (nx) reduce(nx).forEach((id) => reach.add(id));
      for (const c of children(n)) {
        const key = edgeKey(n, c);
        if (reach.has(c.id)) {
          const path = via(n, c);
          const first = !seen.del;
          seen.del = true;
          edges.delete(key);
          removed.push(byKey.get(key));
          pushStep(first ? 3 : 2.2, {
            title: `Test ${arrow(n, c)}`,
            text: `${c.id} is already reachable through ${path}, so ${arrow(n, c)} is implied. Delete it.`,
            edgeFx: { [key]: "del" },
            nodes: Object.assign(reachNodes(reach, n.id), stackNodes(), { [c.id]: "reach" }),
            panel: panelState({ reachOf: n.id, reach: sorted(reach), hit: c.id })
          });
        } else {
          const first = !seen.keep;
          seen.keep = true;
          pushStep(first ? 2.6 : 1.2, {
            title: `Test ${arrow(n, c)}`,
            text: `${c.id} is not reachable from ${n.id} yet, so the edge is needed. Keep it and explore ${c.id}.`,
            edgeFx: { [key]: "keep" },
            nodes: Object.assign(reachNodes(reach, n.id), stackNodes(), { [c.id]: "dst" }),
            panel: panelState({ reachOf: n.id, reach: sorted(reach) })
          });
          reduce(c).forEach((id) => reach.add(id));
        }
      }
      explored.push(n.id);
      const others = sorted(reach).filter((id) => id !== n.id);
      pushStep(0.45, {
        title: `${n.id} done`,
        text: `${n.id} can reach ${others.length ? listWords(others) : "nothing further"}.`,
        nodes: Object.assign(reachNodes(reach, n.id), stackNodes()),
        panel: panelState({ reachOf: n.id, reach: sorted(reach) })
      });
      stack.pop();
      return reach;
    }

    for (let i = 0; i < R; i++) {
      phase = i === 0 ? 1 : 2;
      reduce(node(i, 0));
    }
    S.push(4.5, {
      title: "Done", edges: new Set(edges),
      text: `${removed.length} redundant edges deleted; ${edges.size} dependencies remain, so execution needs ${removed.length} fewer messages. Hover over an action to see what it reaches.`,
      panel: { stack: [], explored: explored.slice(), removed: removed.slice() }
    });

    // Hover an action: everything reachable from it in the current graph, and the edges that reach it.
    const hover = (id, s) => {
      const start = byId.get(id);
      const parent = reachTree(start, s.edges);
      const edgeFx = {};
      const chainFx = {};
      const nodeFx = {};
      allNodes.forEach((n) => {
        nodeFx[n.id] = parent.has(n.id) ? "reach" : "dim";
      });
      nodeFx[id] = "cur";
      parent.forEach((from, to) => {
        if (!from) return;
        const key = `${from.id}>${to}`;
        if (from.robot === byId.get(to).robot) chainFx[key] = true;
        else edgeFx[key] = "reach";
      });
      const reached = allNodes.filter((n) => parent.has(n.id) && n.id !== id).map((n) => n.id);
      // Deleted edges that leave this reachable set are shown again, dotted red: what remains still
      // reaches their targets, which is why they could go.
      const cut = (s.panel.removed || []).filter((d) => parent.has(d.from.id));
      cut.forEach((d) => {
        edgeFx[d.key] = "cut";
      });
      let text = reached.length
        ? `${listWords(reached)} ${reached.length > 1 ? "all wait" : "waits"} for ${id}, directly or through a chain of dependencies.`
        : `${id} is a robot's last action, so nothing waits for it.`;
      if (cut.length === 1) {
        const d = cut[0];
        text += ` Dotted red: ${arrow(d.from, d.to)} was deleted, since ${pathIn(d.from, d.to, s.edges)} already reaches ${d.to.id}.`;
      } else if (cut.length > 1) {
        text += ` Dotted red: ${listWords(cut.map((d) => arrow(d.from, d.to)))} were deleted, as other paths already reach their targets.`;
      }
      return Object.assign({}, s, {
        title: `Reachable from ${id}`,
        text,
        edgeFx, chainFx, dimEdges: true, nodes: nodeFx,
        panel: Object.assign({}, s.panel, {
          reachOf: id, reach: allNodes.filter((n) => parent.has(n.id)).map((n) => n.id), hit: null, cut: cut.map((d) => d.key)
        })
      });
    };
    const bindHover = (setHover) => {
      graph.nodeEls.forEach(({ g }, id) => hoverable(g, (tap) => setHover(id, tap), () => setHover(null)));
    };
    return {
      chapters: ["Start from SAGE", "Search from R1:0", "Search from R2:0, R3:0"], steps: S.steps, apply: panel.apply, hover, bindHover,
      tip: "When paused or finished, hover over an action to see everything that waits for it, and the deleted edges it makes redundant (tap on a touch screen)."
    };
  };

  // ---- One animated card ----
  function createViz(card, mode, index) {
    if (!MODES[mode]) return;
    const uid = `dv${index}`;
    const stage = card.querySelector(".dv-stage");
    const gridSvg = card.querySelector(".dv-grid");
    const grid = gridSvg ? buildGrid(gridSvg) : null;
    const graph = buildGraph(card.querySelector(".dv-graph"), uid);
    const spec = MODES[mode]({ panelSvg: card.querySelector(".dv-panel"), graph, grid });
    const capTitle = card.querySelector(".viz-caption strong");
    const capText = card.querySelector(".viz-caption span");

    let clock = 0;
    spec.steps.forEach((s) => {
      s.start = clock;
      clock += s.dur;
    });
    const chapters = spec.chapters.map((label, k) => {
      const s = spec.steps.find((x) => x.phase === k);
      return { label, start: s ? s.start : 0 };
    });

    function stepAt(t) {
      let found = spec.steps[0];
      for (const s of spec.steps) {
        if (s.start <= t) found = s;
        else break;
      }
      return found;
    }

    let player = null;
    let hover = null;
    let pinned = false;
    function render(t) {
      const s = stepAt(t);
      const showHover = hover !== null && spec.hover && player && !player.isPlaying();
      const view = showHover ? spec.hover(hover, s) : s;
      const p = showHover ? 1 : clamp01((t - s.start) / s.dur);
      if (grid) grid.apply(view, p);
      graph.apply(view, p);
      spec.apply(view.panel, p, view);
      if (capTitle.textContent !== view.title) capTitle.textContent = view.title;
      if (capText.textContent !== view.text) capText.textContent = view.text;
      stage.classList.toggle("is-hovering", showHover);
    }

    player = window.VizPlayer.create({
      card, stage, duration: clock, chapters,
      steps: spec.steps.map((s) => s.start),
      render,
      onPlay: () => {
        hover = null;
        pinned = false;
      },
      // The how-to panel lists the hover interaction too; pointing at that tip outlines the targets.
      tips: spec.tip ? [{ icon: "hover", text: spec.tip, wide: true, hint: (on) => stage.classList.toggle("show-hits", on) }] : []
    });

    // Hover (or tap) highlights only work while the animation is not playing.
    if (spec.bindHover) {
      stage.classList.add("has-hover");
      spec.bindHover((id, tap) => {
        if (player.isPlaying()) return false;
        if (tap) {
          pinned = !(pinned && hover === id);
          hover = pinned ? id : null;
        } else if (!pinned || id !== null) {
          pinned = false;
          hover = id;
        }
        player.refresh();
      });
    }

    // Test hook: jump to a moment of the animation (used to check frames in a headless browser).
    card.dvSeek = player.seek;
    card.dvHover = (id) => {
      hover = id;
      player.refresh();
    };
    card.dvInfo = {
      duration: clock,
      chapters: chapters.map((c) => c.start),
      steps: spec.steps.map((s) => `${s.start.toFixed(2)} ${s.title}`),
      edges: Array.from(spec.steps[spec.steps.length - 1].edges),
      probes: PROBES.length
    };
  }

  cards.forEach((card, index) => createViz(card, card.dataset.discreteViz, index));
})();
