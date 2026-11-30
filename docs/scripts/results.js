(function () {
  const colors = ["#21a366", "#2189cf", "#d67b31", "#8b5cf6", "#d64f4f", "#586069"];

  const datasets = [
    {
      id: "discrete-python",
      label: "Discrete Python",
      path: "assets/P3GASUS Final Results - Discrete Python.csv",
      parser: parseHeaderCsv,
      xKey: "NUM_AGENTS",
      xLabel: "Agents",
      // The ADG time at 10,000 agents is a polynomial extrapolation (marked "(estimated)" in the CSV),
      // not a measurement, so it is never plotted. SAGE and FORTED were measured there.
      estimated: [{ column: "ADG_Time", x: 10000 }],
      note: "ADG was not run at 10,000 agents; its extrapolated time (about 306 million s) is not plotted.",
      metrics: [
        {
          id: "time",
          label: "Graph Creation Time",
          unit: "s",
          series: [
            ["ADG", "ADG_Time"],
            ["SAGE", "SAGE_TIME"],
            ["FORTED", "FORTED_TIME"],
            ["MAGE", "MAGE_TIME"]
          ]
        },
        {
          id: "comms",
          label: "Communication Edges",
          unit: "edges",
          series: [
            ["ADG", "ADG_Comms"],
            ["SAGE", "SAGE_Comms"],
            ["FORTED", "FORTED_Comms"],
            ["MAGE", "MAGE_Comms"]
          ]
        }
      ]
    },
    {
      id: "discrete-cpp",
      label: "Discrete C++",
      path: "assets/discrete_cpp.csv",
      parser: parseHeaderCsv,
      xKey: "NUM_AGENTS",
      xLabel: "Agents",
      metrics: [
        {
          id: "time",
          label: "Graph Creation Time",
          unit: "s",
          series: [
            ["ADG", "CPP_OriginalADG_Time"],
            ["SAGE", "CPP_SAGE_Time"],
            ["FORTED", "CPP_FORTED_Time"],
            ["MAGE + FORTED", "CPP_MAGE_FORTED_Time"],
            ["MAGE + SAGE", "CPP_MAGE_SAGE_Time"]
          ]
        },
        {
          id: "comms",
          label: "Communication Edges",
          unit: "edges",
          series: [
            ["ADG", "CPP_OriginalADG_Comms"],
            ["SAGE", "CPP_SAGE_Comms"],
            ["FORTED", "CPP_FORTED_Comms"],
            ["MAGE + FORTED", "CPP_MAGE_FORTED_Comms"],
            ["MAGE + SAGE", "CPP_MAGE_SAGE_Comms"]
          ]
        }
      ]
    },
    {
      id: "continuous-python",
      label: "Continuous Python",
      path: "assets/P3GASUS Final Results - Continuous Python.csv",
      parser: parseContinuousCsv,
      xKey: "agents",
      xLabel: "Agents",
      metrics: [
        {
          id: "sage-speedup",
          label: "SAGE Speedup vs ADG",
          unit: "x",
          groupKey: "frequencyHz",
          seriesFromGroups: true,
          valueKey: "sageSpeedup"
        },
        {
          id: "mage-speedup",
          label: "MAGE Speedup vs ADG",
          unit: "x",
          groupKey: "frequencyHz",
          seriesFromGroups: true,
          valueKey: "mageSpeedup"
        },
        {
          id: "comms-ratio",
          label: "MAGE Communication Reduction",
          unit: "x",
          groupKey: "frequencyHz",
          seriesFromGroups: true,
          valueKey: "mageCommsRatio"
        }
      ]
    }
  ];

  // Opens on the C++ discrete results with a linear axis: ADG's time shooting up while the P3GASUS
  // methods stay near zero is the headline. Log scale separates the P3GASUS methods from each other.
  const defaultDataset = datasets.find((dataset) => dataset.id === "discrete-cpp") || datasets[0];
  const state = {
    dataById: new Map(),
    dataset: defaultDataset,
    metric: defaultDataset.metrics[0],
    scale: "linear",
    selectedSeries: new Set(),
    colorBySeries: new Map(),
    lastChart: null,
    animationFrame: null
  };

  const datasetSelect = document.getElementById("dataset-select");
  const metricSelect = document.getElementById("metric-select");
  const scaleSelect = document.getElementById("scale-select");
  const methodCheckboxes = document.getElementById("method-checkboxes");
  const svg = document.getElementById("results-chart");
  const legend = document.getElementById("chart-legend");
  const caption = document.getElementById("chart-caption");
  const tooltip = document.getElementById("chart-tooltip");
  const table = document.getElementById("summary-table");

  if (!datasetSelect || !metricSelect || !svg) return;

  init();

  async function init() {
    datasetSelect.innerHTML = datasets
      .map((dataset) => `<option value="${dataset.id}">${dataset.label}</option>`)
      .join("");
    datasetSelect.value = state.dataset.id;
    datasetSelect.addEventListener("change", onDatasetChange);
    metricSelect.addEventListener("change", onMetricChange);
    scaleSelect.value = state.scale;
    scaleSelect.addEventListener("change", onScaleChange);
    let resizeFrame = 0;
    let lastWidth = 0;
    window.addEventListener("resize", () => {
      cancelAnimationFrame(resizeFrame);
      resizeFrame = requestAnimationFrame(() => {
        const width = chartWidth();
        if (width !== lastWidth) {
          lastWidth = width;
          render();
        }
      });
    });

    await Promise.all(datasets.map(loadDataset));
    populateMetrics();
    render();
  }

  async function loadDataset(dataset) {
    try {
      const response = await fetch(dataset.path);
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const text = await response.text();
      state.dataById.set(dataset.id, dataset.parser(text));
    } catch (error) {
      state.dataById.set(dataset.id, []);
      console.warn(`Could not load ${dataset.path}`, error);
    }
  }

  function onDatasetChange() {
    state.dataset = datasets.find((dataset) => dataset.id === datasetSelect.value) || datasets[0];
    populateMetrics();
    populateSeriesControls();
    render();
  }

  function onMetricChange() {
    state.metric = state.dataset.metrics.find((metric) => metric.id === metricSelect.value) || state.dataset.metrics[0];
    populateSeriesControls();
    render();
  }

  function onScaleChange() {
    state.scale = scaleSelect.value;
    render();
  }

  function populateMetrics() {
    metricSelect.innerHTML = state.dataset.metrics
      .map((metric) => `<option value="${metric.id}">${metric.label}</option>`)
      .join("");
    state.metric = state.dataset.metrics[0];
    populateSeriesControls();
  }

  function populateSeriesControls() {
    const rows = state.dataById.get(state.dataset.id) || [];
    const availableSeries = buildSeries(rows, state.dataset, state.metric);
    state.colorBySeries = buildColorMap(availableSeries);
    const previous = state.selectedSeries;
    const previousStillAvailable = availableSeries
      .map((item) => item.label)
      .filter((label) => previous.has(label));

    const sameMetric = previousStillAvailable.length === availableSeries.length;
    state.selectedSeries = new Set(
      sameMetric ? previousStillAvailable : availableSeries.map((item) => item.label)
    );

    methodCheckboxes.innerHTML = availableSeries
      .map((item, index) => {
        const checked = state.selectedSeries.has(item.label) ? "checked" : "";
        const color = colorForSeries(item.label, index);
        return `
          <label>
            <input type="checkbox" value="${escapeAttribute(item.label)}" ${checked}>
            <span class="legend-swatch" style="background:${color}"></span>
            ${item.label}
          </label>
        `;
      })
      .join("");

    methodCheckboxes.querySelectorAll("input").forEach((checkbox) => {
      checkbox.addEventListener("change", onSeriesToggle);
    });
  }

  function render() {
    cancelChartAnimation();
    const rows = state.dataById.get(state.dataset.id) || [];
    const allSeries = buildSeries(rows, state.dataset, state.metric);
    let series = allSeries.filter((item) => state.selectedSeries.has(item.label));
    if (!series.length && allSeries.length) {
      state.selectedSeries.add(allSeries[0].label);
      const firstCheckbox = methodCheckboxes.querySelector(`input[value="${cssEscape(allSeries[0].label)}"]`);
      if (firstCheckbox) firstCheckbox.checked = true;
      series = [allSeries[0]];
    }
    const points = series.flatMap((item) => item.points);

    if (!rows.length || !points.length) {
      cancelChartAnimation();
      svg.innerHTML = "";
      caption.textContent = "Unable to load CSV data. If you opened this page directly as a file, serve the docs folder locally so browser fetch can read the assets.";
      legend.innerHTML = "";
      table.innerHTML = "";
      return;
    }

    const chart = makeChart(series, points);
    drawChart(chart);
    state.lastChart = chart;
    renderLegend(series);
    renderTable(series);
    caption.textContent = captionText(chart);
  }

  function captionText(chart) {
    const parts = [`${state.dataset.label}: ${state.metric.label}.`];
    if (chart.logX) parts.push("Both axes are logarithmic.");
    else if (chart.logY) parts.push("The y-axis is logarithmic.");
    if (chart.hasGap) parts.push("Dashed segments span team sizes with no measurements in between.");
    if (state.dataset.note) parts.push(state.dataset.note);
    return parts.join(" ");
  }

  // The chart is drawn at the SVG's real pixel width (one viewBox unit = one CSS pixel), so labels stay
  // 12px on phones instead of being shrunk along with a fixed 640px drawing.
  function chartWidth() {
    return Math.max(280, Math.round(svg.getBoundingClientRect().width || svg.parentElement.clientWidth || 900));
  }

  function makeChart(selected, points) {
    const width = chartWidth();
    const compact = width < 520;
    const height = Math.round(Math.min(420, Math.max(260, width * 0.62)));
    const logY = state.scale === "log" && points.some((p) => p.y > 0);

    const xValues = points.map((point) => point.x).filter((x) => Number.isFinite(x) && (!logY || x > 0));
    const xMin = Math.min(...xValues);
    const xMax = Math.max(...xValues);
    // Log-log only when team sizes span more than ~an order of magnitude (e.g. 10 to 10,000 agents).
    const logX = logY && xMin > 0 && xMax / xMin >= 20;
    const series = selected.map((item) => ({
      ...item,
      points: item.points.filter((p) => Number.isFinite(p.y) && (!logY || p.y > 0) && (!logX || p.x > 0))
    }));
    const yValues = series.flatMap((item) => item.points.map((p) => p.y));

    const margin = { top: 16, right: compact ? 16 : 26, bottom: compact ? 48 : 54, left: 0 };
    const innerHeight = height - margin.top - margin.bottom;
    const yCount = Math.max(3, Math.floor(innerHeight / 44));

    let yMin;
    let yMax;
    if (logY) {
      [yMin, yMax] = logDomain(Math.min(...yValues), Math.max(...yValues));
    } else {
      // Start at zero and round the top up to a gridline.
      yMin = 0;
      const top = Math.max(...yValues) || 1;
      const step = niceStep(top, yCount);
      yMax = Math.ceil(top / step - 1e-9) * step;
    }
    const yTicks = yTicksFor(yMin, yMax, logY, innerHeight);

    // Left margin fits the widest tick label plus the rotated axis title.
    const labelWidth = Math.max(...yTicks.map((tick) => formatValue(tick).length)) * 6.8;
    margin.left = Math.round(30 + labelWidth + 10);
    const innerWidth = width - margin.left - margin.right;
    const xTicks = logX
      ? logTicks(xMin, xMax, innerWidth, 58)
      : linearTicks(xMin, xMax, Math.max(3, Math.floor(innerWidth / 80)));

    const xScale = makeScale(xMin, xMax, logX, margin.left, margin.left + innerWidth);
    const yScale = makeScale(yMin, yMax, logY, margin.top + innerHeight, margin.top);
    const hasGap = series.some((item) => gapSegments(item.points).some(Boolean));

    return {
      width,
      height,
      margin,
      innerWidth,
      innerHeight,
      xMin,
      xMax,
      yMin,
      yMax,
      logX,
      logY,
      xTicks,
      yTicks,
      xScale,
      yScale,
      series,
      hasGap,
      key: `${state.dataset.id}:${state.metric.id}:${state.scale}`
    };
  }

  function makeScale(min, max, log, from, to) {
    if (log) {
      const lo = Math.log10(min);
      const span = Math.log10(max) - lo || 1;
      return (v) => from + ((Math.log10(Math.max(v, min)) - lo) / span) * (to - from);
    }
    const span = max - min || 1;
    return (v) => from + ((v - min) / span) * (to - from);
  }

  function logDomain(min, max) {
    const lo = Math.log10(min);
    const hi = Math.log10(max);
    const pad = hi > lo ? (hi - lo) * 0.06 : 0.5;
    return [10 ** (lo - pad), 10 ** (hi + pad)];
  }

  function yTicksFor(yMin, yMax, logY, innerHeight) {
    const count = Math.max(3, Math.floor(innerHeight / 44));
    return logY ? logTicks(yMin, yMax, innerHeight, 24) : linearTicks(yMin, yMax, count);
  }

  function drawChart(chart) {
    svg.setAttribute("viewBox", `0 0 ${chart.width} ${chart.height}`);
    svg.innerHTML = "";
    drawGrid(svg, chart);
    drawSeries(svg, chart);
  }

  function onSeriesToggle(event) {
    const checkbox = event.currentTarget;
    if (checkbox.checked) {
      state.selectedSeries.add(checkbox.value);
    } else {
      state.selectedSeries.delete(checkbox.value);
    }
    renderWithYAxisTransition();
  }

  function renderWithYAxisTransition() {
    const rows = state.dataById.get(state.dataset.id) || [];
    const allSeries = buildSeries(rows, state.dataset, state.metric);
    let series = allSeries.filter((item) => state.selectedSeries.has(item.label));
    if (!series.length && allSeries.length) {
      state.selectedSeries.add(allSeries[0].label);
      const firstCheckbox = methodCheckboxes.querySelector(`input[value="${cssEscape(allSeries[0].label)}"]`);
      if (firstCheckbox) firstCheckbox.checked = true;
      series = [allSeries[0]];
    }

    const points = series.flatMap((item) => item.points);
    if (!rows.length || !points.length) {
      render();
      return;
    }

    const nextChart = makeChart(series, points);
    const previousChart = state.lastChart;
    renderLegend(series);
    renderTable(series);
    caption.textContent = captionText(nextChart);

    if (!canAnimateYAxis(previousChart, nextChart)) {
      cancelChartAnimation();
      drawChart(nextChart);
      state.lastChart = nextChart;
      return;
    }

    cancelChartAnimation();
    const duration = 320;
    const start = performance.now();

    const step = (now) => {
      const progress = Math.min((now - start) / duration, 1);
      const eased = 1 - Math.pow(1 - progress, 3);
      const yMin = interpolateDomain(previousChart.yMin, nextChart.yMin, eased);
      const yMax = interpolateDomain(previousChart.yMax, nextChart.yMax, eased);
      const animatedChart = withYDomain(nextChart, yMin, yMax);
      drawChart(animatedChart);
      state.lastChart = animatedChart;

      if (progress < 1) {
        state.animationFrame = requestAnimationFrame(step);
      } else {
        state.animationFrame = null;
        state.lastChart = nextChart;
      }
    };

    state.animationFrame = requestAnimationFrame(step);
  }

  function canAnimateYAxis(previousChart, nextChart) {
    return (
      previousChart &&
      previousChart.key === nextChart.key &&
      previousChart.width === nextChart.width &&
      previousChart.height === nextChart.height &&
      previousChart.margin.left === nextChart.margin.left &&
      previousChart.logX === nextChart.logX &&
      previousChart.xMin === nextChart.xMin &&
      previousChart.xMax === nextChart.xMax
    );
  }

  function withYDomain(chart, yMin, yMax) {
    const { margin, innerHeight } = chart;
    return {
      ...chart,
      yMin,
      yMax,
      yTicks: yTicksFor(yMin, yMax, chart.logY, innerHeight),
      yScale: makeScale(yMin, yMax, chart.logY, margin.top + innerHeight, margin.top)
    };
  }

  function interpolateDomain(from, to, progress) {
    if (state.scale === "log") {
      return 10 ** (Math.log10(from) + (Math.log10(to) - Math.log10(from)) * progress);
    }
    return from + (to - from) * progress;
  }

  function cancelChartAnimation() {
    if (state.animationFrame) {
      cancelAnimationFrame(state.animationFrame);
      state.animationFrame = null;
    }
  }

  function drawGrid(target, chart) {
    const { width, height, margin, innerWidth, innerHeight, xScale, yScale } = chart;
    const group = el("g");

    chart.yTicks.forEach((tick) => {
      const y = yScale(tick);
      if (y < margin.top - 0.5 || y > margin.top + innerHeight + 0.5) return;
      group.appendChild(line(margin.left, y, width - margin.right, y, "chart-grid"));
      group.appendChild(text(margin.left - 10, y + 4, formatValue(tick), "chart-label", "end"));
    });

    chart.xTicks.forEach((tick) => {
      const x = xScale(tick);
      group.appendChild(line(x, margin.top, x, height - margin.bottom, "chart-grid"));
      group.appendChild(text(x, height - margin.bottom + 22, formatValue(tick), "chart-label", "middle"));
    });

    group.appendChild(line(margin.left, height - margin.bottom, width - margin.right, height - margin.bottom, "chart-axis"));
    group.appendChild(line(margin.left, margin.top, margin.left, height - margin.bottom, "chart-axis"));
    group.appendChild(text(margin.left + innerWidth / 2, height - 10, state.dataset.xLabel, "chart-label", "middle"));
    target.appendChild(group);

    // On a log axis the title says so, e.g. "Graph Creation Time (s, log scale)": the ticks are still
    // seconds, spaced by powers of ten. Shorter forms are used when the axis is too short for it.
    const { label, unit } = state.metric;
    const titles = chart.logY
      ? [`${label} (${unit}, log scale)`, `${label} (${unit}, log)`]
      : [`${label} (${unit})`];
    const yTitle = text(16, margin.top + innerHeight / 2, titles[0], "chart-label", "middle");
    yTitle.setAttribute("transform", `rotate(-90 16 ${margin.top + innerHeight / 2})`);
    group.appendChild(yTitle);
    for (const title of titles) {
      yTitle.textContent = title;
      if (!yTitle.getComputedTextLength || yTitle.getComputedTextLength() <= innerHeight + margin.top) break;
    }
  }

  // Marks consecutive points whose spacing is far larger than usual (e.g. 500 -> 10,000 agents), so the
  // line between them can be dashed instead of implying measurements that were never taken. Spacing is
  // measured in agents, not on screen, since the runs are evenly spaced in agents.
  function gapSegments(points) {
    const steps = points.slice(1).map((p, i) => p.x - points[i].x);
    if (steps.length < 3) return steps.map(() => false);
    const sorted = steps.slice().sort((a, b) => a - b);
    const median = sorted[Math.floor(sorted.length / 2)];
    return steps.map((step) => median > 0 && step > median * 5);
  }

  function drawSeries(target, chart) {
    const { xScale, yScale } = chart;
    chart.series.forEach((item, index) => {
      const color = colorForSeries(item.label, index);
      const gaps = gapSegments(item.points);
      const xy = item.points.map((p) => [xScale(p.x).toFixed(2), yScale(p.y).toFixed(2)]);
      let solid = "";
      let dashed = "";
      xy.forEach(([x, y], i) => {
        if (i === 0) {
          solid += `M ${x} ${y}`;
          return;
        }
        if (gaps[i - 1]) {
          dashed += ` M ${xy[i - 1][0]} ${xy[i - 1][1]} L ${x} ${y}`;
          solid += ` M ${x} ${y}`;
        } else {
          solid += ` L ${x} ${y}`;
        }
      });
      [[solid, "chart-line"], [dashed, "chart-line is-gap"]].forEach(([d, className]) => {
        if (!d.trim()) return;
        const pathEl = el("path");
        pathEl.setAttribute("class", className);
        pathEl.setAttribute("d", d);
        pathEl.setAttribute("stroke", color);
        target.appendChild(pathEl);
      });

      // Where runs sit only a few pixels apart, drawing every marker would bury the line under their
      // white outlines. Show a marker roughly every 10px (plus the ends and the edges of dashed gaps);
      // the rest stay as invisible hover targets.
      let lastShown = null;
      item.points.forEach((point, i) => {
        const cx = Number(xy[i][0]);
        const cy = Number(xy[i][1]);
        const edge = i === 0 || i === item.points.length - 1 || gaps[i - 1] || gaps[i];
        const visible = edge || !lastShown || Math.hypot(cx - lastShown[0], cy - lastShown[1]) >= 10;
        if (visible) lastShown = [cx, cy];
        const circle = el("circle");
        circle.setAttribute("class", visible ? "chart-point" : "chart-point is-hit");
        circle.setAttribute("cx", xy[i][0]);
        circle.setAttribute("cy", xy[i][1]);
        circle.setAttribute("r", 4.5);
        circle.setAttribute("fill", color);
        // Pointer events cover mouse hover and a tap on touch screens.
        circle.addEventListener("pointerenter", (event) => showTooltip(event, item.label, point));
        circle.addEventListener("pointermove", (event) => showTooltip(event, item.label, point));
        circle.addEventListener("pointerdown", (event) => showTooltip(event, item.label, point));
        circle.addEventListener("pointerleave", hideTooltip);
        target.appendChild(circle);
      });
    });
  }

  function renderLegend(series) {
    legend.innerHTML = series
      .map((item, index) => {
        const color = colorForSeries(item.label, index);
        return `<span class="legend-item"><span class="legend-swatch" style="background:${color}"></span>${item.label}</span>`;
      })
      .join("");
  }

  function renderTable(series) {
    const rows = series.map((item) => {
      const last = item.points[item.points.length - 1];
      const max = item.points.reduce((best, point) => (point.y > best.y ? point : best), item.points[0]);
      return `<tr><td>${item.label}</td><td>${formatValue(last.x)}</td><td>${formatValue(last.y)} ${state.metric.unit}</td><td>${formatValue(max.y)} ${state.metric.unit}</td></tr>`;
    });
    table.innerHTML = `
      <thead><tr><th>Series</th><th>Final ${state.dataset.xLabel}</th><th>Final Value</th><th>Max Value</th></tr></thead>
      <tbody>${rows.join("")}</tbody>
    `;
  }

  function showTooltip(event, label, point) {
    tooltip.hidden = false;
    tooltip.innerHTML = `<strong>${label}</strong><br>${state.dataset.xLabel}: ${formatValue(point.x)}<br>${state.metric.label}: ${formatValue(point.y)} ${state.metric.unit}`;
    const wrap = tooltip.offsetParent || svg.parentElement;
    const bounds = wrap.getBoundingClientRect();
    let left = event.clientX - bounds.left + 14;
    if (left + tooltip.offsetWidth > bounds.width - 8) left = event.clientX - bounds.left - tooltip.offsetWidth - 14;
    tooltip.style.left = `${Math.max(8, left)}px`;
    tooltip.style.top = `${event.clientY - bounds.top - 10}px`;
  }

  function hideTooltip() {
    tooltip.hidden = true;
  }

  function buildSeries(rows, dataset, metric) {
    if (metric.seriesFromGroups) {
      const groups = new Map();
      rows.forEach((row) => {
        const x = toNumber(row[dataset.xKey]);
        const y = toNumber(row[metric.valueKey]);
        const group = row[metric.groupKey];
        if (!Number.isFinite(x) || !Number.isFinite(y)) return;
        if (!groups.has(group)) groups.set(group, []);
        groups.get(group).push({ x, y });
      });
      return Array.from(groups.entries())
        .sort(([a], [b]) => Number(a) - Number(b))
        .map(([group, points]) => ({
          label: `${group} Hz`,
          points: averageByX(points)
        }));
    }

    const estimated = dataset.estimated || [];
    return metric.series.map(([label, key]) => ({
      label,
      points: averageByX(
        rows
          .map((row) => ({ x: toNumber(row[dataset.xKey]), y: toNumber(row[key]) }))
          // Empty cells (blank rows, notes) are missing values, not zeros; estimates are not measurements.
          .filter((point) => Number.isFinite(point.x) && Number.isFinite(point.y))
          .filter((point) => !estimated.some((e) => e.column === key && e.x === point.x))
      )
    }));
  }

  // Numbers, including quoted ones with thousands separators ("10,000"). Empty or text cells give NaN.
  function toNumber(value) {
    if (typeof value === "number") return value;
    const textValue = String(value == null ? "" : value).trim().replace(/,/g, "");
    if (!/^[-+]?(\d+\.?\d*|\.\d+)(e[-+]?\d+)?$/i.test(textValue)) return NaN;
    return Number(textValue);
  }

  function buildColorMap(series) {
    return new Map(series.map((item, index) => [item.label, colors[index % colors.length]]));
  }

  function colorForSeries(label, fallbackIndex) {
    return state.colorBySeries.get(label) || colors[fallbackIndex % colors.length];
  }

  function averageByX(points) {
    const buckets = new Map();
    points.forEach((point) => {
      if (!buckets.has(point.x)) buckets.set(point.x, []);
      buckets.get(point.x).push(point.y);
    });
    return Array.from(buckets.entries())
      .sort(([a], [b]) => a - b)
      .map(([x, values]) => ({
        x,
        y: values.reduce((sum, value) => sum + value, 0) / values.length
      }));
  }

  function parseHeaderCsv(text) {
    const [headerLine, ...lines] = text.trim().split(/\r?\n/);
    const headers = splitCsvLine(headerLine);
    return lines
      .map(splitCsvLine)
      .filter((cells) => cells.length > 1)
      .map((cells) => Object.fromEntries(headers.map((header, index) => [header, numberOrString(cells[index])])));
  }

  function parseContinuousCsv(text) {
    return text
      .trim()
      .split(/\r?\n/)
      .slice(1)
      .map(splitCsvLine)
      .filter((cells) => cells.length > 12)
      // Columns: 0 agents, 1 update rate, 5 ADG time, 6 SAGE time, 7 MAGE time, 8 SAGE speedup (= 5 / 6),
      // 9 MAGE speedup (= 5 / 7), 11 SAGE comms, 12 MAGE comms, 13 comms ratio (= 11 / 12).
      .map((cells) => ({
        agents: toNumber(cells[0]),
        frequencyHz: toNumber(cells[1]),
        adgTime: toNumber(cells[5]),
        sageTime: toNumber(cells[6]),
        mageTime: toNumber(cells[7]),
        sageSpeedup: toNumber(cells[8]),
        mageSpeedup: toNumber(cells[9]),
        sageComms: toNumber(cells[11]),
        mageComms: toNumber(cells[12]),
        mageCommsRatio: toNumber(cells[13])
      }))
      .filter((row) => Number.isFinite(row.agents));
  }

  // Splits one CSV line, keeping commas inside double quotes ("10,000") and unescaping "".
  function splitCsvLine(line) {
    const cells = [];
    let cell = "";
    let quoted = false;
    for (let i = 0; i < line.length; i++) {
      const ch = line[i];
      if (quoted) {
        if (ch === '"' && line[i + 1] === '"') {
          cell += '"';
          i++;
        } else if (ch === '"') quoted = false;
        else cell += ch;
      } else if (ch === '"') quoted = true;
      else if (ch === ",") {
        cells.push(cell.trim());
        cell = "";
      } else cell += ch;
    }
    cells.push(cell.trim());
    return cells;
  }

  function numberOrString(value) {
    const number = toNumber(value);
    return Number.isFinite(number) ? number : value;
  }

  const clean = (v) => parseFloat(v.toPrecision(12));

  // Step of 1, 2, 2.5 or 5 x 10^k that splits the range into about `count` intervals.
  function niceStep(range, count) {
    const raw = range / Math.max(count, 1);
    const power = 10 ** Math.floor(Math.log10(raw));
    const m = raw / power;
    return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 2.5 ? 2.5 : m <= 5 ? 5 : 10) * power;
  }

  function linearTicks(min, max, count) {
    if (!(max > min)) return [min];
    const step = niceStep(max - min, count);
    const ticks = [];
    for (let v = Math.ceil(min / step - 1e-9) * step; v <= max + step * 1e-9; v += step) ticks.push(clean(v));
    return ticks;
  }

  // The densest of 1-9, 1-2-3-5, 1-2-5 or powers of ten whose labels stay at least `minGap` pixels apart
  // on an axis `length` pixels long. Ranges narrower than about one power of ten fall back to round
  // linear steps, so the axis never ends up with one label or none.
  function logTicks(min, max, length, minGap) {
    const lo = Math.floor(Math.log10(min));
    const hi = Math.ceil(Math.log10(max));
    const span = Math.log10(max) - Math.log10(min) || 1;
    const inRange = (v) => v >= min * (1 - 1e-9) && v <= max * (1 + 1e-9);
    const build = (mantissas) => {
      const ticks = [];
      for (let p = lo; p <= hi; p++) mantissas.forEach((m) => ticks.push(clean(m * 10 ** p)));
      return ticks.filter(inRange);
    };
    const gap = (ticks) =>
      Math.min(...ticks.slice(1).map((t, i) => ((Math.log10(t) - Math.log10(ticks[i])) / span) * length));
    const options = [[1, 2, 3, 4, 5, 6, 7, 8, 9], [1, 2, 3, 5], [1, 2, 5], [1]].map(build);
    const fits = options.find((t) => t.length >= 2 && gap(t) >= minGap);
    if (fits) return fits;

    const powers = options[3];
    if (powers.length >= 2) {
      const every = Math.ceil(minGap / ((1 / span) * length));
      return powers.filter((_, i) => i % every === 0);
    }
    const count = Math.max(2, Math.floor(length / (minGap * 1.6)));
    return linearTicks(min, max, count).filter((v) => v > 0);
  }

  function formatValue(value) {
    if (!Number.isFinite(value)) return "";
    if (Math.abs(value) >= 1000) return value.toLocaleString(undefined, { maximumFractionDigits: 0 });
    if (Math.abs(value) >= 10) return value.toLocaleString(undefined, { maximumFractionDigits: 2 });
    if (Math.abs(value) >= 1) return value.toLocaleString(undefined, { maximumFractionDigits: 3 });
    return value.toLocaleString(undefined, { maximumSignificantDigits: 3 });
  }

  function escapeAttribute(value) {
    return String(value)
      .replace(/&/g, "&amp;")
      .replace(/"/g, "&quot;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;");
  }

  function cssEscape(value) {
    if (window.CSS && CSS.escape) return CSS.escape(value);
    return String(value).replace(/"/g, '\\"');
  }

  function el(name) {
    return document.createElementNS("http://www.w3.org/2000/svg", name);
  }

  function line(x1, y1, x2, y2, className) {
    const element = el("line");
    element.setAttribute("x1", x1);
    element.setAttribute("y1", y1);
    element.setAttribute("x2", x2);
    element.setAttribute("y2", y2);
    element.setAttribute("class", className);
    return element;
  }

  function text(x, y, content, className, anchor) {
    const element = el("text");
    element.setAttribute("x", x);
    element.setAttribute("y", y);
    element.setAttribute("class", className);
    element.setAttribute("text-anchor", anchor);
    element.textContent = content;
    return element;
  }
})();
