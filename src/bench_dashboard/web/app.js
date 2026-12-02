"use strict";
// Read-only view of the bench. Buttons only issue POSTs that become ROS service calls.

const WHEELS = [
  { key: "FL", joint: "left_front_wheel_joint", color: "--fl" },
  { key: "FR", joint: "right_front_wheel_joint", color: "--fr" },
  { key: "BL", joint: "left_back_wheel_joint", color: "--bl" },
  { key: "BR", joint: "right_back_wheel_joint", color: "--br" },
];
const STATUS_STALE_MS = 500;   // /bench/status is published at 20 Hz
const STREAM_DEAD_MS = 1000;
const WINDOW_S = 20;
const FEEDBACK_TIMEOUT_MS = 100;

const $ = (id) => document.getElementById(id);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const fmt = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v) ? "—" : Number(v).toFixed(d));

let last = null;
let lastMsgAt = 0;
let lastState = null;
let lastFaults = "";
const history = [];

function event(text, cls = "") {
  const li = document.createElement("li");
  li.textContent = `${new Date().toLocaleTimeString()}  ${text}`;
  if (cls) li.className = cls;
  const list = $("events");
  list.prepend(li);
  while (list.children.length > 200) list.removeChild(list.lastChild);
}

function buildCards() {
  const root = $("wheels");
  for (const w of WHEELS) {
    const card = document.createElement("div");
    card.className = "card";
    card.id = `card-${w.key}`;
    card.innerHTML = `
      <div class="head"><span class="name" style="color:var(${w.color})">${w.key}</span>
        <span><span class="tag" data-f="tag">—</span><span class="tag sat hidden" data-f="sat">SAT</span></span></div>
      <div class="hint">${w.joint} · motor <span data-f="id">—</span></div>
      <div class="grid2">
        <div>实际 rad/s</div><div class="big" data-f="vel">—</div>
        <div>目标 rad/s</div><div data-f="target">—</div>
        <div>命令 raw</div><div data-f="cmd">—</div>
        <div>反馈电流</div><div data-f="cur">—</div>
        <div>温度</div><div data-f="temp">—</div>
        <div>转子 rpm</div><div data-f="rpm">—</div>
        <div>编码器</div><div data-f="angle">—</div>
        <div>反馈年龄</div><div data-f="age">—</div>
        <div>反馈帧数</div><div data-f="frames">—</div>
      </div>`;
    root.appendChild(card);
  }
  $("legend").innerHTML = WHEELS.map((w) => `<span style="color:var(${w.color})">${w.key}</span>`).join("");
}

function setField(card, f, text) {
  const el = card.querySelector(`[data-f="${f}"]`);
  if (el) el.textContent = text;
}

function renderRmHw(s) {
  const source = s.source || "unknown";
  const isRmHw = source === "rm_hw";
  $("hw-source").textContent = isRmHw
    ? "rm_hw + /actuator_states"
    : source === "chassis_can_hw" ? "chassis_can_hw + /bench/*" : "无数据";

  const can = s.can || {};
  const canState = can.available
    ? `${can.interface || "—"} · ${fmt(can.rx_rate_hz, 0)} Hz · 命令 ${fmt(can.command_rate_hz, 0)} Hz`
    : `${can.interface || "—"} · 未打开${can.error ? `：${can.error}` : ""}`;
  $("can-monitor-state").textContent = canState;

  const cmd = can.command;
  $("can-command-summary").textContent = cmd
    ? `0x${cmd.id.toString(16).toUpperCase()}#${cmd.payload} · slots [${cmd.slots.join(", ")}] · ${fmt(cmd.age_ms, 1)} ms`
    : "尚未捕获 0x200/0x1FF";

  const actuatorRows = (s.motors || []).filter((m) => m.actuator_name).map((m) => {
    const status = m.halted ? "<b class='alert'>HALTED</b>" : m.online ? "ONLINE" : "STALE";
    return `<tr><td>${esc(m.actuator_name)}</td><td>${esc(m.joint_name)}</td>
      <td>${m.motor_id}</td><td>${status}</td>
      <td>${m.angle_raw}</td><td>${m.rotor_rpm}</td><td>${m.current_raw} / ${fmt(m.current_a)} A</td>
      <td>${m.temperature}</td><td>${fmt(m.effort_command, 4)}</td>
      <td>${m.command_raw}</td><td>${m.command_saturated ? "<b class='alert'>SAT</b>" : "否"}</td>
      <td>${fmt(m.feedback_age_ms, 1)}</td><td>${m.feedback_frames}</td></tr>`;
  });
  $("actuator-table").innerHTML = `<tr><th>actuator</th><th>joint</th><th>ID</th><th>状态</th>
    <th>angle raw</th><th>rpm raw</th><th>电流 raw / A</th><th>温度</th>
    <th>joint effort cmd</th><th>raw cmd</th><th>饱和</th><th>反馈年龄 ms</th><th>帧数</th></tr>`
    + (actuatorRows.join("") || "<tr><td colspan='13'>等待 /actuator_states</td></tr>");

  const cmdRow = cmd ? `<tr><td>0x${cmd.id.toString(16).toUpperCase()}</td><td class="mono">${cmd.payload}</td>
    <td>${cmd.slots.join(", ")}</td><td>${fmt(cmd.age_ms, 1)}</td></tr>` : "";
  $("can-command-table").innerHTML = `<tr><th>ID</th><th>8 字节负载</th><th>四槽位 int16</th><th>年龄 ms</th></tr>`
    + (cmdRow || "<tr><td colspan='4'>尚未捕获</td></tr>");

  const feedbackRows = Object.values(can.feedback || {}).sort((a, b) => a.id - b.id).map((f) =>
    `<tr><td>0x${f.id.toString(16).toUpperCase()}</td><td class="mono">${f.payload}</td>
     <td>${f.angle_raw}</td><td>${f.rotor_rpm}</td><td>${f.current_raw}</td>
     <td>${f.temperature}</td><td>${fmt(f.age_ms, 1)}</td></tr>`);
  $("can-feedback-table").innerHTML = `<tr><th>ID</th><th>8 字节负载</th><th>angle</th><th>rpm</th>
    <th>current raw</th><th>temp</th><th>年龄 ms</th></tr>`
    + (feedbackRows.join("") || "<tr><td colspan='7'>尚未捕获</td></tr>");

  const pid = s.pid || {};
  const pidRows = WHEELS.map((w) => {
    const p = pid[w.key.toLowerCase()] || {};
    return `<tr><td>${w.key}</td><td>${fmt(p.p, 4)}</td><td>${fmt(p.i, 4)}</td>
      <td>${fmt(p.d, 4)}</td><td>${fmt(p.i_clamp, 4)}</td><td>${p.antiwindup === null ? "—" : (p.antiwindup ? "开" : "关")}</td></tr>`;
  });
  $("pid-table").innerHTML = `<tr><th>轮</th><th>p</th><th>i</th><th>d</th><th>i_clamp</th><th>antiwindup</th></tr>`
    + pidRows.join("");

  // These controls belong to the old chassis_can_hw safety services.
  $("btn-estop").disabled = isRmHw;
  $("btn-reset").disabled = isRmHw;
  $("btn-test-fault").disabled = isRmHw;
  $("btn-profile").disabled = isRmHw;
  $("btn-dump").disabled = isRmHw;
}

function render(s) {
  const now = Date.now();
  const status = s.status;
  const source = s.source || "unknown";
  const statusAge = source === "rm_hw" ? s.ages_ms.actuators : s.ages_ms.status;
  const stale = !status || statusAge === null || statusAge > STATUS_STALE_MS;

  // banner: never pretend to be live
  const banner = $("stale-banner");
  if (!s.ros_master_ok) {
    banner.className = "banner down";
    banner.textContent = "ROS Master 不可达 —— 以下数据不是实时的";
  } else if (stale) {
    banner.className = "banner stale";
    banner.textContent = source === "rm_hw"
      ? `STALE：/actuator_states 已 ${fmt(statusAge / 1000, 1)} s 未更新（rm_hw 可能已退出）`
      : status
        ? `STALE：/bench/status 已 ${fmt(statusAge / 1000, 1)} s 未更新（chassis_can_hw_node 可能已退出）`
        : "等待 /bench/status 或 /actuator_states …";
  } else {
    banner.className = "banner hidden";
  }

  const mode = status ? status.mode : "—";
  const badge = $("mode-badge");
  badge.textContent = mode;
  badge.className = "badge mode " + (mode === "SIMULATION" ? "sim" : mode === "REAL" ? "real" : "");
  $("can-if").textContent = status ? status.can_interface : "—";
  $("can-link").className = "dot " + (status && !stale ? (status.interface_up ? "ok" : "bad") : "");

  const stateEl = $("state");
  const stateText = stale ? "STALE" : status.state;
  stateEl.textContent = stateText;
  stateEl.className = "state " + stateText;
  $("faults").textContent = status && status.active_faults.length ? status.active_faults.join(" | ") : "无";
  $("conn").textContent = stale ? "STALE" : "实时";

  if (status && !stale) {
    if (status.state !== lastState) {
      event(`状态 ${lastState || "∅"} → ${status.state}`, status.state.endsWith("LATCHED") ? "bad" : "ok");
      lastState = status.state;
    }
    const fj = status.active_faults.join(",");
    if (fj !== lastFaults) {
      if (fj) event(`故障锁存：${fj} —— ${status.last_fault_reason}`, "bad");
      lastFaults = fj;
    }
  }

  // chassis + safety
  const c = s.cmd_vel;
  $("cmd").textContent = c ? `${fmt(c.x)} / ${fmt(c.y)} / ${fmt(c.w)}` : "—";
  if (status) {
    $("cmd-age").textContent = status.cmd_fresh ? `新鲜（${fmt(status.cmd_age_ms, 0)} ms）`
      : status.cmd_age_ms < 0 ? "从未收到命令" : `超时（${fmt(status.cmd_age_ms / 1000, 1)} s 前）`;
    $("ctrl").textContent = status.controller_active ? "HeroChassisController 运行中" : "未运行（输出被门控为 0）";
    $("confirm").textContent = status.state === "WAIT_FEEDBACK" ? `${fmt(status.reset_confirm_remaining_ms, 0)} ms` : "—";
    $("reason").textContent = status.last_fault_reason || "—";
    $("latency").textContent = status.fault_detect_mono > 0
      ? (status.zero_cmd_sent_mono > 0
        ? `${fmt((status.zero_cmd_sent_mono - status.fault_detect_mono) * 1000, 1)} ms（首个全零 0x200 帧）`
        : "尚未发出零命令帧（总线不可写？）")
      : "—";
    $("warnings").textContent = status.warnings.length ? status.warnings.join(" · ") : "—";
    $("rates").textContent = `${fmt(status.tx_rate_hz, 0)} / ${fmt(status.rx_rate_hz, 0)} Hz`;
    $("counts").textContent = `${status.tx_frames} / ${status.rx_frames}`;
    $("txerr").textContent = String(status.tx_errors);
    $("badframes").textContent = `${status.bad_frames} / ${status.unknown_id_frames}`;
    $("lasttx").textContent = status.last_tx_frame || "—";
    $("lastrx").textContent = status.last_rx_frame || "—";
    $("loop").textContent = `${fmt(status.loop_rate_hz, 0)} Hz · 最大抖动 ${fmt(status.loop_jitter_max_ms, 2)} ms · 超时 ${status.loop_overruns}`;
  }

  // wheel cards
  const motors = {};
  (s.motors || []).forEach((m) => (motors[m.joint_name] = m));
  const motorsStale = s.ages_ms.motors === null || s.ages_ms.motors > STATUS_STALE_MS;
  const js = s.joint_states || {};
  const jsStale = s.ages_ms.joint_states === null || s.ages_ms.joint_states > STATUS_STALE_MS;
  const sample = { t: now / 1000, vel: [], target: [], cmd: [], age: [] };
  for (const w of WHEELS) {
    const card = $(`card-${w.key}`);
    const m = motors[w.joint];
    const j = js[w.joint];
    const tgtAge = s.target_age_ms[w.joint];
    const target = tgtAge !== null && tgtAge < STATUS_STALE_MS ? s.targets[w.joint] : null;
    let tag = "STALE", cls = "stale";
    if (m && !motorsStale) {
      tag = m.online ? "ONLINE" : "OFFLINE";
      cls = m.online ? "online" : "offline";
    }
    card.className = `card ${cls}`;
    const tagEl = card.querySelector('[data-f="tag"]');
    tagEl.textContent = tag;
    tagEl.className = `tag ${cls}`;
    card.querySelector('[data-f="sat"]').classList.toggle("hidden", !(m && m.command_saturated && !motorsStale));
    const vel = j && !jsStale && !(m && !m.online) ? j.velocity : null;
    setField(card, "vel", m && !m.online ? "无有效反馈" : fmt(vel));
    setField(card, "target", fmt(target));
    setField(card, "id", m ? m.motor_id : "—");
    setField(card, "cmd", m ? String(m.command_raw) : "—");
    setField(card, "cur", m ? `${fmt(m.current_a)} A（raw ${m.current_raw}）` : "—");
    setField(card, "temp", m ? `${m.temperature} °C` : "—");
    setField(card, "rpm", m ? String(m.rotor_rpm) : "—");
    setField(card, "angle", m ? String(m.angle_raw) : "—");
    setField(card, "age", m ? (m.feedback_age_ms < 0 ? "从未收到" : `${fmt(m.feedback_age_ms, 1)} ms`) : "—");
    setField(card, "frames", m ? String(m.feedback_frames) : "—");
    sample.vel.push(vel);
    sample.target.push(target);
    sample.cmd.push(m && !motorsStale ? m.command_raw : null);
    sample.age.push(m && !motorsStale && m.feedback_age_ms >= 0 ? Math.min(m.feedback_age_ms, 500) : null);
  }
  history.push(sample);
  while (history.length && history[0].t < sample.t - WINDOW_S) history.shift();

  // fault injection only in SIMULATION with a live virtual_c620
  const v = s.virtual;
  const vAlive = v && s.ages_ms.virtual !== null && s.ages_ms.virtual < STATUS_STALE_MS;
  const injectOk = status && !stale && status.mode === "SIMULATION" && vAlive && v.injection_enabled;
  document.querySelector(".inject").classList.toggle("disabled-panel", !injectOk);
  if (v) {
    const active = [...v.global_faults];
    v.motors.forEach((m) => m.faults.forEach((f) => active.push(`${f}(${m.motor_id})`)));
    $("injected").textContent = vAlive ? (active.length ? active.join(" · ") : "无") : "virtual_c620 无数据";
    const rows = v.motors.map((m) => `<tr><td>${m.motor_id}</td><td>${m.feedback_enabled ? "发送" : "<b>停发</b>"}</td>
      <td>${m.command_raw_rx}</td><td>${fmt(m.command_age_ms, 0)}</td><td>${fmt(m.current_a)}</td>
      <td>${fmt(m.rotor_rpm, 0)}</td><td>${fmt(m.wheel_forward_rad_s)}</td><td>${fmt(m.temperature, 1)}</td></tr>`);
    $("virtual-table").innerHTML = `<tr><th>id</th><th>反馈</th><th>收到命令</th><th>命令年龄ms</th><th>电流A</th>
      <th>rpm</th><th>轮前进 rad/s</th><th>温度</th></tr>` + rows.join("");
  } else {
    $("injected").textContent = "virtual_c620 未运行（REAL 模式下不会启动）";
    $("virtual-table").innerHTML = "";
  }

  const rec = s.recording;
  $("btn-rec").textContent = rec && rec.active ? "停止记录" : "开始记录";
  $("rec-state").textContent = rec && rec.active ? `记录中：${rec.files.join(", ")}` : "rosbag + candump 日志";

  renderPolicy(s, motors, stale);
  renderMetrics(s);
  renderRecorder(s);
  renderBenchEvents(s);
  renderRmHw(s);
  drawCharts();
}

// ------------------------------------------------------------------ phase 2 panels
const esc = (t) => String(t ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const METRICS_STALE_MS = 3000;   // /bench/metrics is 1 Hz
const RECORDER_STALE_MS = 3000;  // recorder status is 1 Hz
let seenEvents = new Set();

// Age of a topic as seen *now* in the browser: server-side age when the snapshot was taken + time since.
function liveAge(s, key) {
  const a = s && s.ages_ms ? s.ages_ms[key] : null;
  return a === null || a === undefined ? null : a + (Date.now() - lastMsgAt);
}

function renderPolicy(s, motors, stale) {
  const st = s.status;
  $("profile").textContent = st && !stale ? st.safety_profile || "—" : "STALE";
  $("policy-actions").textContent = st ? st.policy_actions || "—" : "—";
  const inh = $("policy-inhibit");
  inh.textContent = st ? (st.policy_inhibit ? `是：${st.policy_inhibit_reason}（释放 /cmd_vel 后恢复，无需复位）` : "否") : "—";
  inh.className = st && st.policy_inhibit ? "reason" : "";
  const rows = WHEELS.map((w) => {
    const m = motors[w.joint];
    if (!m) return `<tr><td>${w.key}</td><td colspan="4">—</td></tr>`;
    return `<tr><td>${w.key}</td><td class="${m.policy_state ? "policy-state" : ""}">${esc(m.policy_state || "正常")}</td>
      <td>${fmt(m.reverse_ms, 0)}</td><td>${fmt(m.no_response_ms, 0)}</td><td>${fmt(m.stall_ms, 0)}</td></tr>`;
  });
  $("policy-table").innerHTML = "<tr><th>轮</th><th>策略状态</th><th>反向 ms</th><th>无响应 ms</th><th>堵转 ms</th></tr>" + rows.join("");
}

function renderMetrics(s) {
  const m = s.metrics;
  const age = liveAge(s, "metrics");
  const mstale = !m || age === null || age > METRICS_STALE_MS;
  $("metrics-age").textContent = m ? (mstale ? `STALE（${fmt(age / 1000, 1)} s 前）` : `数据年龄 ${fmt(age / 1000, 1)} s`) : "无数据";
  $("metrics-age").className = mstale ? "hint alert" : "hint";
  if (!m) { $("metrics-table").innerHTML = ""; return; }
  const rows = m.stats.map((x) => {
    const cls = x.alert ? "alert" : "";
    return `<tr title="${esc(x.semantics)}"><td>${esc(x.name)}</td><td>${esc(x.unit)}</td><td>${x.count}</td>
      <td>${fmt(x.p50, 3)}</td><td>${fmt(x.p95, 3)}</td><td class="${cls}">${fmt(x.p99, 3)}</td><td>${fmt(x.max, 3)}</td>
      <td>${esc(x.threshold_stat)} ${fmt(x.threshold, 2)}</td></tr>`;
  });
  $("metrics-table").innerHTML = `<tr><th>指标</th><th>单位</th><th>n</th><th>p50</th><th>p95</th><th>p99</th><th>max</th><th>阈值</th></tr>`
    + rows.join("") + `<tr><td colspan="8" class="${m.alerts.length ? "alert" : ""}">告警：${esc(m.alerts.join(", ") || "无")} ·
      丢弃样本 ${m.samples_dropped} · 控制环超时 ${m.loop_overruns}${mstale ? " · <b class='alert'>数据已过期</b>" : ""}</td></tr>`;
}

function renderRecorder(s) {
  const r = s.recorder;
  const age = liveAge(s, "recorder");
  const dead = !r || age === null || age > RECORDER_STALE_MS;
  $("bb-top").textContent = !r ? "未运行" : dead ? "无心跳" : (r.capturing ? "采集中" : "缓冲中");
  $("bb-top").className = dead ? "alert" : "";
  $("bb-age").textContent = r ? (dead ? `STALE（${fmt(age / 1000, 1)} s 无状态）` : `心跳 ${fmt(age / 1000, 1)} s 前`) : "未运行";
  if (!r) return;
  $("bb-buffer").textContent = `前 ${fmt(r.pre_window_s, 0)} s / 后 ${fmt(r.post_window_s, 0)} s · CAN ${r.can_frames_buffered} 帧 · ROS ${r.ros_samples_buffered} 条 · ${fmt(r.buffer_mb_estimate, 1)}/${fmt(r.max_memory_mb, 0)} MB · RSS ${fmt(r.rss_mb, 0)} MB${r.memory_capped ? " · 已触顶" : ""}`;
  $("bb-capture").textContent = r.capturing ? `采集后窗口：${r.open_incident || "写盘中"}` : "空闲";
  $("bb-counts").textContent = `已写 ${r.incidents_written} · 丢弃 ${r.incidents_dropped} · 合并 ${r.triggers_merged}`;
  $("bb-root").textContent = r.output_root;
  $("bb-error").textContent = r.last_error || "—";
}

function renderBenchEvents(s) {
  for (const e of s.bench_events || []) {
    const key = `${e.mono}|${e.kind}`;
    if (seenEvents.has(key)) continue;
    seenEvents.add(key);
    event(`[${e.source}] ${e.kind} ${e.success ? "OK" : "失败"}：${e.detail}`, e.success ? "" : "bad");
  }
  if (seenEvents.size > 500) seenEvents = new Set([...seenEvents].slice(-200));
}

async function getJSON(path) {
  try { const r = await fetch(path); return await r.json(); } catch (e) { return null; }
}

async function refreshSlow() {
  const inc = await getJSON("/api/incidents");
  if (inc) {
    const rows = inc.incidents.map((i) => {
      const links = i.files.filter((f) => ["summary.md", "timeline.csv", "can.log", "plot.png", "incident.json", "incident.bag"].includes(f))
        .map((f) => `<a href="/api/incident/file?id=${encodeURIComponent(i.id)}&name=${f}" target="_blank">${f.replace("incident.", "")}</a>`).join("");
      const when = i.wall ? new Date(i.wall * 1000).toLocaleTimeString() : "";
      return `<tr><td>${esc(when)}</td><td>${esc(i.kinds.join(","))}${i.triggers > 1 ? ` (+${i.triggers - 1})` : ""}</td>
        <td title="${esc(i.detail)}">${esc(i.detail.slice(0, 60))}</td><td>${esc(i.mode)}</td><td>${links}</td></tr>`;
    });
    $("incident-table").innerHTML = "<tr><th>时间</th><th>触发</th><th>详情</th><th>模式</th><th>文件</th></tr>" + (rows.join("") || "<tr><td colspan=5>尚无事故记录</td></tr>");
  }
  const doc = await getJSON("/api/doctor/latest");
  if (doc) renderDoctor(doc.doctor);
  const sc = await getJSON("/api/scenarios");
  if (sc) renderScenarios(sc);
}

function renderDoctor(d) {
  if (!d) { $("doctor-head").textContent = "尚无诊断报告"; return; }
  const c = d.counts || {};
  const when = d.timestamps && d.timestamps.start_wall ? new Date(d.timestamps.start_wall).toLocaleString() : "";
  $("doctor-head").innerHTML = `<span class="lvl ${esc(d.verdict)}">${esc(d.verdict)}</span> ${esc(d.iface || "")} ${esc(d.interface_class || "")} · ${esc(when)} ·
    BLOCKER ${c.BLOCKER || 0} / WARN ${c.WARN || 0} / INFO ${c.INFO || 0} / PASS ${c.PASS || 0} · 发送帧 ${esc(d.frames_sent)}`;
  $("doctor-findings").innerHTML = d.findings.filter((f) => f.level !== "PASS")
    .map((f) => `<li><span class="lvl ${esc(f.level)}">${esc(f.level)}</span>${esc(f.message)}<br><span class="hint">→ ${esc(f.action)}</span></li>`).join("")
    || "<li>全部 PASS</li>";
  $("online-seq").innerHTML = (d.online_sequence || []).map((step) =>
    `<li><span class="lvl ${/block/.test(step.status) ? "BLOCKER" : /pass|done|ok/.test(step.status) ? "PASS" : "INFO"}">${esc(step.status)}</span>${esc(step.title || step.step || "")}
     <span class="hint">${esc(step.detail || step.note || "")}</span></li>`).join("");
}

function renderScenarios(sc) {
  const box = $("scenario-groups");
  if (!box.children.length) {
    box.innerHTML = sc.groups.map((g) => `<label><input type="checkbox" value="${g}" ${g === "smoke" ? "checked" : ""}> ${g}</label>`).join(" ");
  }
  $("btn-scenario").disabled = !sc.allowed;
  const p = sc.progress;
  if (p) {
    const pct = p.planned ? Math.min(100, (100 * p.done) / p.planned) : 0;
    $("scenario-bar").style.width = `${pct}%`;
    const age = p.updated_wall ? Date.now() / 1000 - p.updated_wall : null;
    const live = p.state === "running" && age !== null && age < 120;
    $("scenario-state").textContent = `${p.dir}：${p.state === "running" ? (live ? "运行中" : "无进度（已中断？）") : "已结束"} · ${p.done}/${p.planned} 场景 · `
      + `通过 ${p.passed} 失败 ${p.failed} 跳过 ${p.skipped}${p.current ? " · 当前 " + p.current : ""}`;
  } else {
    $("scenario-state").textContent = sc.allowed ? "尚无运行" : "非 SIMULATION：禁止启动";
  }
  $("runs-table").innerHTML = "<tr><th>运行</th><th>组</th><th>结果</th></tr>" + sc.index.map((e) =>
    `<tr><td>${esc(e.dir)}</td><td>${esc(e.groups)}</td><td class="${e.failed ? "alert" : "ok"}">${e.passed}/${e.passed + e.failed}${e.skipped ? ` (跳过 ${e.skipped})` : ""}</td></tr>`).join("");
}

function wirePhase2() {
  $("btn-profile").onclick = () => post("/api/profile", { profile: $("profile-select").value });
  $("btn-dump").onclick = () => {
    const reason = prompt("事故说明（写入 incident.json / summary.md）", "operator observation");
    if (reason !== null) post("/api/incident/dump", { reason });
  };
  $("btn-doctor").onclick = async () => {
    $("doctor-head").textContent = "诊断中（只读，监听 1 s）…";
    const r = await post("/api/doctor/run", {});
    if (r && r.doctor) renderDoctor(r.doctor);
  };
  $("btn-scenario").onclick = () => {
    const groups = [...document.querySelectorAll("#scenario-groups input:checked")].map((i) => i.value);
    if (confirm(`在虚拟台架上运行验收组：${groups.join(", ")}？\n会驱动 /cmd_vel 并注入模拟故障。`)) {
      post("/api/scenario/start", { groups, soak_minutes: Number($("soak-min").value) });
    }
  };
  $("btn-scenario-stop").onclick = () => post("/api/scenario/stop", {});
  setInterval(refreshSlow, 3000);
  refreshSlow();
  setInterval(() => { if (last) { renderMetrics(last); renderRecorder(last); } }, 500);
}

function drawSeries(canvas, series, opts) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.height;
  if (canvas.width !== w * dpr) { canvas.width = w * dpr; canvas.style.height = `${h / dpr}px`; }
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);
  if (!history.length) return;
  const tEnd = history[history.length - 1].t, tStart = tEnd - WINDOW_S;
  let lo = opts.min, hi = opts.max;
  if (lo === undefined || hi === undefined) {
    let a = Infinity, b = -Infinity;
    for (const s of history) for (const sel of series) for (const v of sel.get(s)) if (v !== null) { a = Math.min(a, v); b = Math.max(b, v); }
    if (!Number.isFinite(a)) { a = -1; b = 1; }
    const pad = Math.max(1e-3, (b - a) * 0.1);
    lo = lo ?? a - pad; hi = hi ?? b + pad;
    if (hi - lo < (opts.minSpan || 0)) { const mid = (hi + lo) / 2; lo = mid - opts.minSpan / 2; hi = mid + opts.minSpan / 2; }
  }
  const x = (t) => ((t - tStart) / WINDOW_S) * W;
  const y = (v) => H - ((v - lo) / (hi - lo)) * H;
  ctx.strokeStyle = "#2a3542"; ctx.lineWidth = 1; ctx.font = `${10 * dpr}px monospace`; ctx.fillStyle = "#8796a5";
  for (let i = 0; i <= 4; i++) {
    const v = lo + ((hi - lo) * i) / 4, yy = y(v);
    ctx.beginPath(); ctx.moveTo(0, yy); ctx.lineTo(W, yy); ctx.stroke();
    ctx.fillText(v.toFixed(Math.abs(hi - lo) > 50 ? 0 : 2), 4, Math.min(H - 2, Math.max(10 * dpr, yy - 2)));
  }
  if (opts.threshold !== undefined) {
    ctx.strokeStyle = "#e74c3c"; ctx.setLineDash([4 * dpr, 4 * dpr]);
    ctx.beginPath(); ctx.moveTo(0, y(opts.threshold)); ctx.lineTo(W, y(opts.threshold)); ctx.stroke();
    ctx.setLineDash([]);
  }
  for (const sel of series) {
    WHEELS.forEach((wh, i) => {
      ctx.strokeStyle = css(wh.color); ctx.lineWidth = 1.6 * dpr; ctx.setLineDash(sel.dash ? [5 * dpr, 4 * dpr] : []);
      ctx.beginPath();
      let pen = false;
      for (const s of history) {
        const v = sel.get(s)[i];
        if (v === null || v === undefined) { pen = false; continue; }
        if (!pen) { ctx.moveTo(x(s.t), y(v)); pen = true; } else ctx.lineTo(x(s.t), y(v));
      }
      ctx.stroke();
    });
  }
  ctx.setLineDash([]);
}

function drawCharts() {
  drawSeries($("chart-vel"), [{ get: (s) => s.vel }, { get: (s) => s.target, dash: true }], { minSpan: 2 });
  drawSeries($("chart-cmd"), [{ get: (s) => s.cmd }], { minSpan: 200 });
  drawSeries($("chart-age"), [{ get: (s) => s.age }], { min: 0, max: 250, threshold: FEEDBACK_TIMEOUT_MS });
}

async function post(path, body) {
  try {
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}) });
    const j = await r.json();
    event(`${path} → ${j.success ? "OK" : "拒绝"}：${j.message}`, j.success ? "ok" : "bad");
    return j;
  } catch (e) {
    event(`${path} 失败：${e}`, "bad");
    return null;
  }
}

function faultRequest(enable) {
  const fault = $("fault-type").value;
  return { fault, motor_id: Number($("fault-motor").value), value: Number($("fault-value").value), enable };
}

function wire() {
  $("btn-estop").onclick = () => post("/api/estop");
  $("btn-reset").onclick = () => {
    const st = last && last.status;
    const why = st ? `当前状态 ${st.state}，故障 ${st.active_faults.join(",") || "无"}` : "";
    if (confirm(`确认复位故障？\n${why}\n硬件节点会检查反馈恢复、无非零命令等条件，不满足将拒绝。`)) {
      post("/api/reset", { confirm: true });
    }
  };
  $("btn-inject").onclick = () => post("/api/fault", faultRequest(true));
  $("btn-clear-one").onclick = () => post("/api/fault", faultRequest(false));
  $("btn-clear-all").onclick = () => post("/api/fault", { fault: "none", motor_id: 0, value: 0, enable: false });
  $("btn-test-fault").onclick = () => post("/api/test_fault");
  $("btn-rec").onclick = () => post("/api/record", { action: last && last.recording && last.recording.active ? "stop" : "start" });
  $("fault-type").onchange = () => {
    const f = $("fault-type").value;
    $("fault-value").value = { timing_jitter: 150, load_torque: 2.5, rpm_noise: 200 }[f] ?? 0.3;
  };
}

function connect() {
  const es = new EventSource("/api/stream");
  es.onmessage = (ev) => {
    lastMsgAt = Date.now();
    last = JSON.parse(ev.data);
    render(last);
  };
  es.onerror = () => { /* EventSource reconnects by itself; the watchdog below shows the outage */ };
}

setInterval(() => {
  if (Date.now() - lastMsgAt > STREAM_DEAD_MS) {
    const banner = $("stale-banner");
    banner.className = "banner down";
    banner.textContent = "与 Dashboard 服务器断开 —— 页面数据已冻结，不代表当前状态";
    $("conn").textContent = "断开";
    const st = $("state");
    st.textContent = "STALE";
    st.className = "state STALE";
  }
}, 250);

buildCards();
wire();
wirePhase2();
connect();
