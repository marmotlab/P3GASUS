(function () {
  "use strict";

  // Shared player for the site's SVG animations (the KD-tree and discrete-method cards):
  // play / pause / replay, restart, a seek bar with chapter marks, chapter buttons, and autoplay that
  // runs once, only for the animation in focus (mostly on screen), and never loops.

  const reduceMotion = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const HEADER = 56; // the fixed site header covers this much of the viewport
  const FOCUS = 0.8; // share of the animation (or of the screen, if taller) that must be visible to autoplay
  const BLUR = 0.35; // below this share a playing animation pauses
  const ICONS = {
    play: '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M4.5 2.5v11l9-5.5z"/></svg>',
    pause: '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M3.5 2.5h3v11h-3zM9.5 2.5h3v11h-3z"/></svg>',
    restart:
      '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M3.6 8.6a4.6 4.6 0 1 0 1.5-4.1" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round"/><path d="M4.4 1.6v3.6H8" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"/></svg>',
    seek: '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M1.5 8h13" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round"/><circle cx="10" cy="8" r="3"/></svg>',
    hover: '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M4 1.5v11.4l3-2.9 2 4.6 2-.9-2-4.5h4.2z"/></svg>'
  };
  // Icons for the how-to tips: the controls' own icons where they have one.
  const TIP_ICONS = {
    play: ICONS.play,
    seek: ICONS.seek,
    keys: '<span class="viz-tip-keys">← →</span>',
    chapters: '<span class="viz-tip-num">1</span>',
    restart: ICONS.restart,
    hover: ICONS.hover
  };
  const players = [];
  let howtoCount = 0;
  const scores = new Map();
  let listening = false;
  let queued = false;

  const fmt = (s) => {
    const v = Math.max(0, Math.floor(s + 1e-4));
    return `${Math.floor(v / 60)}:${String(v % 60).padStart(2, "0")}`;
  };

  function makeButton(className, html, label) {
    const b = document.createElement("button");
    b.type = "button";
    b.className = className;
    if (html) b.innerHTML = html;
    if (label) {
      b.setAttribute("aria-label", label);
      b.title = label;
    }
    return b;
  }

  // A small "How to use" panel that opens under the controls. Pointing at (or tapping) a tip outlines
  // the control or the part of the animation it describes.
  function buildHowto(controls, items) {
    const id = `viz-howto-${++howtoCount}`;
    const button = makeButton("viz-help");
    button.innerHTML = '<span class="viz-help-q" aria-hidden="true">?</span><span class="viz-help-label">How to use</span>';
    button.setAttribute("aria-expanded", "false");
    button.setAttribute("aria-controls", id);
    button.title = "How to use this animation";
    controls.appendChild(button);

    const panel = document.createElement("div");
    panel.className = "viz-howto";
    panel.id = id;
    panel.hidden = true;
    const list = document.createElement("ul");
    let active = null;
    const hint = (item, on) => {
      if (on && active && active !== item) hint(active, false);
      active = on ? item : active === item ? null : active;
      (item.targets || []).forEach((t) => t.classList.toggle("is-hinted", on));
      if (item.hint) item.hint(on);
      item.li.classList.toggle("is-active", on);
    };
    items.forEach((item) => {
      const li = document.createElement("li");
      li.innerHTML = `<span class="viz-tip-icon">${TIP_ICONS[item.icon] || ""}</span><span></span>`;
      li.lastChild.textContent = item.text;
      if (item.wide) li.className = "is-wide";
      item.li = li;
      li.addEventListener("pointerenter", (e) => {
        if (e.pointerType !== "touch") hint(item, true);
      });
      li.addEventListener("pointerleave", (e) => {
        if (e.pointerType !== "touch") hint(item, false);
      });
      li.addEventListener("pointerdown", (e) => {
        if (e.pointerType !== "touch") return;
        hint(item, true);
        clearTimeout(item.timer);
        item.timer = setTimeout(() => hint(item, false), 1800);
      });
      list.appendChild(li);
    });
    const note = document.createElement("p");
    note.className = "viz-howto-note";
    note.textContent = reduceMotion
      ? "It waits for you to press play."
      : "It plays once on its own when it is on screen, then stops on the final picture.";
    panel.append(list, note);
    controls.after(panel);

    const setOpen = (open) => {
      panel.hidden = !open;
      button.setAttribute("aria-expanded", String(open));
      if (!open && active) hint(active, false);
    };
    button.addEventListener("click", () => setOpen(panel.hidden));
    [controls, panel].forEach((box) =>
      box.addEventListener("keydown", (e) => {
        if (e.key !== "Escape" || panel.hidden) return;
        setOpen(false);
        button.focus();
      })
    );
  }

  // chapters: [{ label, start }], steps: start times for keyboard stepping, render(t): draws time t,
  // tips: extra how-to entries [{ icon, text, hint(on) }] for interactions specific to an animation.
  function create({ card, stage, duration, chapters, steps, render, onPlay, tips }) {
    const status = card.querySelector(".viz-status");
    const phaseBox = card.querySelector(".viz-phases");

    const controls = document.createElement("div");
    controls.className = "viz-controls";
    const playBtn = makeButton("viz-btn viz-play");
    const restartBtn = makeButton("viz-btn", ICONS.restart, "Restart from the beginning");
    const seekWrap = document.createElement("div");
    seekWrap.className = "viz-seek";
    const seek = document.createElement("input");
    seek.type = "range";
    seek.min = "0";
    seek.max = String(duration);
    seek.step = "0.01";
    seek.setAttribute("aria-label", "Animation position (arrow keys step through it)");
    const ticks = document.createElement("span");
    ticks.className = "viz-ticks";
    ticks.setAttribute("aria-hidden", "true");
    chapters.forEach((c) => {
      if (c.start <= 0) return;
      const mark = document.createElement("span");
      mark.style.left = `calc(7px + (100% - 14px) * ${c.start / duration})`;
      ticks.appendChild(mark);
    });
    seekWrap.append(seek, ticks);
    const clock = document.createElement("span");
    clock.className = "viz-time";
    controls.append(playBtn, restartBtn, seekWrap, clock);
    status.prepend(controls);

    const chapterBtns = chapters.map((c, k) => {
      const b = makeButton("");
      b.innerHTML = `<span>${k + 1}</span>${c.label}`;
      phaseBox.appendChild(b);
      return b;
    });

    buildHowto(controls, [
      { icon: "play", text: "Play or pause, or just click the animation.", targets: [playBtn, stage] },
      { icon: "seek", text: "Drag the bar to jump to any moment. The ticks mark the chapters.", targets: [seekWrap] },
      { icon: "keys", text: "With the bar selected, the arrow keys step one move at a time.", targets: [seekWrap] },
      { icon: "chapters", text: "The numbered buttons jump straight to a chapter.", targets: [phaseBox] },
      { icon: "restart", text: "Restart plays it again from the beginning.", targets: [restartBtn] },
      ...(tips || [])
    ]);

    let t = duration; // until it first plays, show the finished picture, like a poster
    let playing = false;
    let started = false;
    let completed = false;
    let userPaused = false;
    let seeking = false;
    let resume = false;
    let raf = 0;
    let last = 0;

    const atEnd = () => t >= duration - 1e-3;

    function paint() {
      render(t);
      seek.value = String(t);
      seek.style.setProperty("--p", `${(t / duration) * 100}%`);
      clock.textContent = `${fmt(t)} / ${fmt(duration)}`;
      const replay = !playing && started && atEnd();
      playBtn.innerHTML = playing ? ICONS.pause : replay ? ICONS.restart : ICONS.play;
      const label = playing ? "Pause animation" : replay ? "Replay animation" : "Play animation";
      playBtn.setAttribute("aria-label", label);
      playBtn.title = label;
      let active = -1;
      chapters.forEach((c, k) => {
        if (t >= c.start - 1e-6) active = k;
      });
      chapterBtns.forEach((b, k) => {
        b.classList.toggle("is-active", k === active);
        if (k === active) b.setAttribute("aria-current", "step");
        else b.removeAttribute("aria-current");
      });
    }

    function frame(now) {
      if (!playing) return;
      t = Math.min(duration, t + Math.min(0.1, (now - last) / 1000));
      last = now;
      if (t >= duration) {
        playing = false; // stop on the final picture; no loop
        completed = true;
        paint();
        return;
      }
      paint();
      raf = requestAnimationFrame(frame);
    }

    function play() {
      if (playing) return;
      if (!started || atEnd()) t = 0;
      started = true;
      completed = false;
      playing = true;
      if (onPlay) onPlay();
      last = performance.now();
      raf = requestAnimationFrame(frame);
      paint();
    }

    function pause() {
      if (!playing) return;
      playing = false;
      cancelAnimationFrame(raf);
      paint();
    }

    function seekTo(v) {
      t = Math.max(0, Math.min(duration, v));
      started = true;
      paint();
    }

    function toggle() {
      if (playing) {
        userPaused = true;
        pause();
      } else {
        userPaused = false;
        play();
      }
    }

    playBtn.addEventListener("click", toggle);
    restartBtn.addEventListener("click", () => {
      userPaused = false;
      seekTo(0);
      play();
    });
    // Hover targets in the stage stop their clicks when they use them (to pin a highlight).
    stage.addEventListener("click", toggle);
    chapterBtns.forEach((b, k) =>
      b.addEventListener("click", () => {
        userPaused = false;
        seekTo(chapters[k].start + 0.001);
        play();
      })
    );

    // Dragging (or using the keyboard on) the seek bar pauses, and resumes afterwards if it was playing.
    const beginSeek = () => {
      if (seeking) return;
      seeking = true;
      resume = playing;
      pause();
    };
    const endSeek = () => {
      if (!seeking) return;
      seeking = false;
      if (resume && !atEnd()) play();
    };
    seek.addEventListener("pointerdown", beginSeek);
    seek.addEventListener("input", () => {
      beginSeek();
      seekTo(parseFloat(seek.value));
    });
    seek.addEventListener("change", endSeek);
    seek.addEventListener("pointerup", endSeek);
    seek.addEventListener("keydown", (e) => {
      if (e.key !== "ArrowRight" && e.key !== "ArrowLeft") return;
      e.preventDefault();
      const target =
        e.key === "ArrowRight"
          ? steps.find((s) => s > t + 1e-3)
          : steps.slice().reverse().find((s) => s < t - 1e-3);
      pause();
      userPaused = true;
      seekTo(target === undefined ? (e.key === "ArrowRight" ? duration : 0) : target + 0.001);
    });

    const self = {
      stage,
      isPlaying: () => playing,
      refresh: paint,
      // Autoplay when in focus: only if the viewer has not paused it and it has not just finished.
      focus() {
        if (reduceMotion || userPaused || completed || playing) return;
        play();
      },
      blur() {
        pause();
      },
      // Test hook: hold the animation at time s.
      seek(s) {
        userPaused = true;
        pause();
        seekTo(s);
      }
    };
    players.push(self);
    paint();
    if (!reduceMotion) {
      if (!listening) {
        listening = true;
        window.addEventListener("scroll", queueMeasure, { passive: true });
        window.addEventListener("resize", queueMeasure);
      }
      queueMeasure();
    }
    return self;
  }

  // Focus is measured directly on scroll and resize (at most once per frame): the share of each
  // animation visible below the fixed header, relative to its height or the screen's, if smaller.
  // The animation with the largest share is "in focus"; only it autoplays.
  function queueMeasure() {
    if (queued) return;
    queued = true;
    requestAnimationFrame(measure);
  }

  function measure() {
    queued = false;
    const viewTop = HEADER;
    const viewBottom = window.innerHeight;
    players.forEach((p) => {
      const box = p.stage.getBoundingClientRect();
      const visible = Math.max(0, Math.min(box.bottom, viewBottom) - Math.max(box.top, viewTop));
      const height = Math.min(box.height, viewBottom - viewTop) || 1;
      scores.set(p, visible / height);
    });
    let best = null;
    let bestScore = 0;
    players.forEach((p) => {
      const s = scores.get(p) || 0;
      if (s < BLUR) p.blur();
      if (s > bestScore) {
        best = p;
        bestScore = s;
      }
    });
    if (best && bestScore >= FOCUS) {
      players.forEach((p) => {
        if (p !== best && p.isPlaying()) p.blur();
      });
      best.focus();
    }
  }

  window.VizPlayer = { create };
})();
