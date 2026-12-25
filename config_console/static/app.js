"use strict";

const $ = (id) => document.getElementById(id);
const modelName = (path) => path.split("/").at(-1).replace(/\.ya?ml$/i, "");
const sceneName = (path) => path ? path.replace(/^scene\//, "").replace(/\.xml$/i, "") : "默认空地面";
const motorFields = {
  max_rot_velocity_rad_s: "最大桨速 (rad/s)",
  motor_constant: "推力系数 kF",
  moment_constant: "反扭矩与推力比",
  time_constant_up_s: "升速时间常数 (s)",
  time_constant_down_s: "降速时间常数 (s)",
  rotor_drag_coefficient: "侧向阻力系数",
  rolling_moment_coefficient: "滚转力矩系数",
  rotor_velocity_slowdown_sim: "桨速仿真缩放",
};
let saved;
let selector;
let model;
let timestep;
let poseEdits = {};
let jointRefEdits = {};
let jointAxisFlips = {};
let upload;
let draft;
let dirty = false;
let busy = false;
let tab = "simulation";
// Zero-position & 3D axis viewer state
let viewer = null;
let viewerScene = null;
let viewerLoadedKey = "";
let viewerJoint = "";
let viewerSolveEq = true;
let viewerShowCad = false;
let viewerArmAxis = "auto";
let viewerRefAxis = "world:+Z";
let viewerGoalDeg = 0;
let viewerMeasure = null;
let solveInFlight = false;
let solveQueued = false;
// Startup scene & robot placement 3D preview state
let scenePreviewHost = null;
let scenePreviewViewer = null;
let scenePreviewRobotCache = new Map();
let scenePreviewWorldCache = new Map();
let scenePreviewSyncSeq = 0;

function element(tag, className = "", children = []) {
  const node = document.createElement(tag);
  node.className = className;
  node.append(...children);
  return node;
}

function button(label, action, style = "") {
  const node = element("button", "button " + style, [label]);
  node.type = "button";
  node.addEventListener("click", action);
  return node;
}

function textInput(value, onChange, options = {}) {
  const input = document.createElement("input");
  input.type = options.number ? "number" : "text";
  if (options.number) input.step = "any";
  if (options.list) input.setAttribute("list", options.list);
  input.value = value ?? "";
  input.placeholder = options.hint ?? "";
  input.readOnly = !onChange;
  if (onChange) {
    input.addEventListener("input", () => {
      const result = options.number ? (input.value ? input.valueAsNumber : undefined) : input.value;
      onChange(result);
    });
  }
  return input;
}

function selectInput(value, choices, onChange, placeholder) {
  const input = document.createElement("select");
  const items = choices.map((choice) => Array.isArray(choice) ? choice : [choice, choice]);
  if (value && !items.some(([key]) => key === String(value))) items.push([String(value), String(value)]);
  if (placeholder !== undefined) items.unshift(["", placeholder]);
  for (const [key, label] of items) {
    const option = element("option", "", [label]);
    option.value = key;
    input.append(option);
  }
  input.value = value ?? "";
  input.addEventListener("change", () => onChange(input.value));
  return input;
}

function field(label, input, help = "", wide = false) {
  const children = [element("span", "", [label]), input];
  if (help) children.push(element("small", "", [help]));
  return element(input.tagName === "LABEL" ? "div" : "label", "field" + (wide ? " wide" : ""), children);
}

function checkbox(label, value, change) {
  const input = document.createElement("input");
  input.type = "checkbox";
  input.checked = Boolean(value);
  input.addEventListener("change", () => change(input.checked));
  return element("label", "check", [input, label]);
}

function panel(title, content = [], action) {
  const header = [element("h2", "", [title])];
  if (action) header.push(action);
  return element("section", "panel", [element("div", "panel-head", header), ...content]);
}

function setValue(object, key, value) {
  if (value === undefined) delete object[key];
  else object[key] = value;
  dirty = true;
  status();
}

function status(message) {
  $("save").disabled = !saved || busy || (!dirty && !draft);
  $("save").textContent = draft ? "保存模型" : "保存配置";
  $("footer").hidden = tab === "import" && !dirty && !draft;
  $("save-status").textContent = message ?? (busy ? "正在处理…" :
    (draft ? "新模型尚未保存" : (dirty ? "有未保存的修改" : "下次手动启动时加载保存的配置")));
}

function error(message = "") {
  $("error").hidden = !message;
  $("error").textContent = message;
  if (message) $("error").scrollIntoView({block: "nearest"});
}

function openTab(name) {
  tab = name;
  $("main").classList.toggle("wide-mode", name === "zero");
  for (const control of document.querySelectorAll("[data-tab]")) {
    const selected = control.dataset.tab === name;
    control.classList.toggle("active", selected);
    if (selected) control.setAttribute("aria-current", "page");
    else control.removeAttribute("aria-current");
    $(control.dataset.tab).hidden = !selected;
  }
  status();
  if (name === "zero") ensureViewerLoaded();
}

async function api(path, data) {
  const options = data === undefined ? {} : {
    method: "POST",
    headers: {
      "Content-Type": data instanceof Blob ? "application/zip" : "application/json",
      "X-Config-Request": "local",
    },
    body: data instanceof Blob ? data : JSON.stringify(data),
  };
  const response = await fetch(path, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || "请求失败。");
  return result;
}

async function action(work, done) {
  if (busy) return;
  busy = true;
  error();
  status();
  try {
    await work();
    return true;
  } catch (failure) {
    error(failure.message);
    return false;
  } finally {
    busy = false;
    status(done && !$("error").textContent ? done : undefined);
  }
}

function fileWarning(inventory) {
  if (!inventory.missing.length) return null;
  return element("details", "notice", [
    element("summary", "", ["模型缺少 " + inventory.missing.length + " 个引用文件"]),
    element("ul", "", inventory.missing.map((file) => element("li", "", [file]))),
  ]);
}

function inventoryView(inventory) {
  function list(title, items) {
    return element("details", "", [
      element("summary", "", [title + " · " + items.length]),
      element("ul", "", items.length ? items.map((name) => element("li", "", [name])) :
        [element("li", "", ["无"])]),
    ]);
  }
  const joints = Object.entries(inventory.joints).map(([name, meta]) => name + " (" + meta.type + ")");
  const actuator = Object.entries(inventory.actuators).map(([name, joint]) => joint ? name + " · " + joint : name);
  return element("div", "inventory", [
    list("关节", joints), list("执行器", actuator), list("Site", Object.keys(inventory.sites)),
  ]);
}

function createScenePreviewHost() {
  if (scenePreviewHost) return scenePreviewHost;
  const stage = element("div", "viewer-stage");
  stage.setAttribute("aria-label", "启动场景与机型三维摆放预览");
  const progress = element("div", "viewer-progress");
  progress.hidden = true;
  const badge = element("div", "viewer-badge", ["正在加载三维预览…"]);
  const stageWrap = element("div", "scene-preview-stage-wrap", [stage, progress, badge]);

  const viewButtons = [
    ["iso", "等轴"],
    ["top", "俯视 XY"],
    ["side", "侧视 XZ"],
    ["front", "正视 YZ"],
    ["fit", "适配全览"],
  ].map(([key, label]) => button(label, () => scenePreviewViewer?.setViewPreset(key), "small"));

  const mkToggle = (label, prop, initial) => {
    const btn = button(label, () => {
      if (!scenePreviewViewer) return;
      scenePreviewViewer[prop] = !scenePreviewViewer[prop];
      btn.classList.toggle("active-toggle", scenePreviewViewer[prop]);
      btn.setAttribute("aria-pressed", String(scenePreviewViewer[prop]));
      scenePreviewViewer.requestRender();
    }, "small" + (initial ? " active-toggle" : ""));
    btn.setAttribute("aria-pressed", String(initial));
    return btn;
  };
  const toggleGrid = mkToggle("地面网格", "showGrid", true);
  const toggleAxes = mkToggle("坐标轴与标签", "showAxes", true);
  const toggleDist = mkToggle("测距线", "showDistance", true);

  const toolbar = element("div", "viewer-toolbar", [
    element("div", "btn-group", viewButtons),
    element("div", "viewer-toggles", [toggleGrid, toggleAxes, toggleDist]),
  ]);

  const legend = element("div", "viewer-legend", [
    element("span", "", ["蓝标：导入/启动机型位置"]),
    element("span", "", ["橙标：场景原点与姿态"]),
    element("span", "", ["虚线：机身到场景中心距"]),
    element("span", "legend-tip", ["左键旋转 · 右键/Shift平移 · 滚轮缩放"]),
  ]);

  const box = element("div", "scene-preview-box", [toolbar, stageWrap, legend]);
  scenePreviewHost = { box, stage, progress, badge };
  if (typeof window.ScenePlacementViewer === "function") {
    scenePreviewViewer = new window.ScenePlacementViewer(stage, {
      onProgress: (done, total) => {
        if (!total || done >= total) {
          progress.hidden = true;
        } else {
          progress.hidden = false;
          progress.textContent = `加载模型网格 ${done}/${total}…`;
        }
      },
    });
  } else {
    badge.textContent = "三维预览脚本未加载";
    badge.className = "viewer-badge warn";
  }
  return scenePreviewHost;
}

function computeRobotPoseOverride(targetConfig) {
  if (!saved || targetConfig !== saved.config) return null;
  const bodyName = model?.body;
  const orig = saved.inventory?.initialPoses?.[bodyName];
  if (!orig || (!poseEdits.position_m && poseEdits.heading_deg === undefined)) return null;
  const origPos = orig.position_m || [0, 0, 0];
  const curPos = poseEdits.position_m || origPos;
  const dPos = [
    (Number.isFinite(curPos[0]) ? curPos[0] : origPos[0]) - origPos[0],
    (Number.isFinite(curPos[1]) ? curPos[1] : origPos[1]) - origPos[1],
    (Number.isFinite(curPos[2]) ? curPos[2] : origPos[2]) - origPos[2],
  ];
  let dYawRad = 0;
  if (orig.heading_deg !== null && Number.isFinite(poseEdits.heading_deg)) {
    dYawRad = ((poseEdits.heading_deg - orig.heading_deg) * Math.PI) / 180;
  }
  const hy = 0.5 * dYawRad;
  return {
    pivot: origPos,
    deltaPos: dPos,
    deltaYawQuat: [Math.cos(hy), 0, 0, Math.sin(hy)],
  };
}

function updateScenePreviewBadge() {
  if (!scenePreviewHost) return;
  const ws = selector?.world_scene ?? {path: "", pos: [0, 0, 0], rpy_deg: [0, 0, 0]};
  const pos = Array.isArray(ws.pos) && ws.pos.length === 3 ? ws.pos : [0, 0, 0];
  const rpy = Array.isArray(ws.rpy_deg) && ws.rpy_deg.length === 3 ? ws.rpy_deg : [0, 0, 0];
  const mLabel = selector?.model_config ? modelName(selector.model_config) : "—";
  const fmt = (v) => (Number.isFinite(v) ? Number(v).toFixed(2) : "0.00");
  const fmtDeg = (v) => (Number.isFinite(v) ? Number(v).toFixed(1) : "0.0");
  if (ws.path) {
    scenePreviewHost.badge.textContent =
      `机型: ${mLabel} · 场景: ${sceneName(ws.path)} @ (${fmt(pos[0])}, ${fmt(pos[1])}, ${fmt(pos[2])})m · RPY (${fmtDeg(rpy[0])}°, ${fmtDeg(rpy[1])}°, ${fmtDeg(rpy[2])}°)`;
    scenePreviewHost.badge.className = "viewer-badge ok";
  } else {
    scenePreviewHost.badge.textContent = `机型: ${mLabel} · 场景: 默认空地面（选择场景后实时显示相对摆放位置）`;
    scenePreviewHost.badge.className = "viewer-badge";
  }
}

async function syncScenePreview(forceReload = false) {
  if (!scenePreviewViewer || !selector) return;
  const seq = ++scenePreviewSyncSeq;
  const cfg = selector.model_config;
  const ws = selector.world_scene ?? {path: "", pos: [0, 0, 0], rpy_deg: [0, 0, 0]};
  const wsPath = ws.path || "";
  scenePreviewViewer.setWorldSceneTransform(ws.pos, ws.rpy_deg);
  updateScenePreviewBadge();

  try {
    // 1) Load startup robot 3D scene
    if (cfg) {
      let robotData = !forceReload ? scenePreviewRobotCache.get(cfg) : null;
      if (!robotData) {
        robotData = await api("/api/viewer/scene?config=" + encodeURIComponent(cfg));
        scenePreviewRobotCache.set(cfg, robotData);
      }
      if (seq !== scenePreviewSyncSeq) return;
      scenePreviewViewer.setRobotScene(robotData, modelName(cfg), computeRobotPoseOverride(cfg));
    }
    // 2) Load selected world scene 3D geometry
    if (wsPath) {
      let worldData = !forceReload ? scenePreviewWorldCache.get(wsPath) : null;
      if (!worldData) {
        worldData = await api("/api/viewer/world_scene?path=" + encodeURIComponent(wsPath));
        scenePreviewWorldCache.set(wsPath, worldData);
      }
      if (seq !== scenePreviewSyncSeq) return;
      scenePreviewViewer.setWorldScene(worldData, sceneName(wsPath));
    } else {
      scenePreviewViewer.setWorldScene(null, "");
    }
    scenePreviewViewer.setWorldSceneTransform(ws.pos, ws.rpy_deg);
    scenePreviewViewer.resize();
    updateScenePreviewBadge();
  } catch (err) {
    if (seq !== scenePreviewSyncSeq) return;
    if (scenePreviewHost) {
      scenePreviewHost.badge.textContent = "预览加载失败：" + err.message;
      scenePreviewHost.badge.className = "viewer-badge warn";
    }
  }
}

function ensureWorldScene() {
  selector.world_scene ??= {path: "", pos: [0, 0, 0], rpy_deg: [0, 0, 0]};
  if (!Array.isArray(selector.world_scene.pos) || selector.world_scene.pos.length !== 3) {
    selector.world_scene.pos = [0, 0, 0];
  }
  if (!Array.isArray(selector.world_scene.rpy_deg) || selector.world_scene.rpy_deg.length !== 3) {
    selector.world_scene.rpy_deg = [0, 0, 0];
  }
  if (typeof selector.world_scene.path !== "string") {
    selector.world_scene.path = "";
  }
  return selector.world_scene;
}

function renderGeneral() {
  const savedActive = saved.selector.model_config;
  const savedScene = saved.selector.world_scene?.path || "";
  $("active-model").textContent = modelName(savedActive);
  $("side-config").textContent = savedActive;
  if ($("active-scene")) $("active-scene").textContent = sceneName(savedScene);
  const main = $("general");
  const contents = [];
  if (saved.config === savedActive) {
    const missing = fileWarning(saved.inventory);
    if (missing) contents.push(missing);
  }
  const select = selectInput(selector.model_config, saved.models.map((item) => [item, modelName(item)]),
    (value) => {
      setValue(selector, "model_config", value);
      syncScenePreview();
    });
  contents.push(panel("启动配置", [element("div", "fields", [
    field("启动机型", select, selector.model_config),
    field("仿真窗口", checkbox("启动时打开窗口", selector.viewer,
      (value) => setValue(selector, "viewer", value))),
    field("状态发布频率 (Hz)", textInput(selector.publish_rate, (value) => setValue(selector, "publish_rate", value),
      {number: true, hint: "100"}), "关节状态、仿真状态和可选 site 位姿"),
    field("IMU 发布频率 (Hz)", textInput(selector.imu_publish_rate, (value) => setValue(selector, "imu_publish_rate", value),
      {number: true, hint: "400"}), "IMU 和 SITL 同步反馈"),
    field("执行器指令话题", textInput(selector.ros_topics?.actuator_cmd, (value) => {
      selector.ros_topics ??= {};
      setValue(selector.ros_topics, "actuator_cmd", value.trim());
    }, {hint: "/robot_sim/actuator_cmd"}), "留空使用 /robot_sim/actuator_cmd", true),
  ])]));

  const ws = selector.world_scene ?? {path: "", pos: [0, 0, 0], rpy_deg: [0, 0, 0]};
  const wsPos = Array.isArray(ws.pos) && ws.pos.length === 3 ? ws.pos : [0, 0, 0];
  const wsRpy = Array.isArray(ws.rpy_deg) && ws.rpy_deg.length === 3 ? ws.rpy_deg : [0, 0, 0];
  const worldScenes = saved.worldScenes ?? [];
  const selectedMeta = worldScenes.find((item) => item.path === (ws.path || ""));
  const sceneSelect = selectInput(
    ws.path || "",
    worldScenes.map((item) => [item.path, item.label + " (" + item.path + ")"]),
    (value) => {
      const target = ensureWorldScene();
      target.path = value;
      dirty = true;
      renderGeneral();
      status();
    },
    "无（仅默认空地面）",
  );
  let sceneHelp = "自动扫描 rotors_mujoco/scene/ 下的 .xml 场景文件。";
  if (selectedMeta?.error) {
    sceneHelp = "XML 警告：" + selectedMeta.error;
  } else if (selectedMeta?.sites?.length) {
    sceneHelp = "自动发布场景参考点：" + selectedMeta.sites.map((s) => "/robot_sim/scene/" + s + "/pose").join("、");
  }
  const updateVec = (key, idx, value) => {
    const target = ensureWorldScene();
    target[key] = [...target[key]];
    target[key][idx] = value;
    dirty = true;
    status();
    if (scenePreviewViewer) {
      scenePreviewViewer.setWorldSceneTransform(target.pos, target.rpy_deg);
      updateScenePreviewBadge();
    }
  };
  const resetPoseBtn = button("归零摆放位姿", () => {
    const target = ensureWorldScene();
    target.pos = [0, 0, 0];
    target.rpy_deg = [0, 0, 0];
    dirty = true;
    renderGeneral();
    status();
  }, "small quiet");
  const previewHost = createScenePreviewHost();
  contents.push(panel("启动场景与摆放", [
    element("div", "fields three", [
      field("启动场景", sceneSelect, sceneHelp, true),
      field("位置 X (m)", textInput(wsPos[0], (value) => updateVec("pos", 0, value), {number: true, hint: "0"}), "世界系东向 +X"),
      field("位置 Y (m)", textInput(wsPos[1], (value) => updateVec("pos", 1, value), {number: true, hint: "0"}), "世界系北向 +Y"),
      field("位置 Z (m)", textInput(wsPos[2], (value) => updateVec("pos", 2, value), {number: true, hint: "0"}), "世界系竖直 +Z"),
      field("滚转 Roll (°)", textInput(wsRpy[0], (value) => updateVec("rpy_deg", 0, value), {number: true, hint: "0"}), "绕 X 轴 (ZYX)"),
      field("俯仰 Pitch (°)", textInput(wsRpy[1], (value) => updateVec("rpy_deg", 1, value), {number: true, hint: "0"}), "绕 Y 轴 (ZYX)"),
      field("偏航 Yaw (°)", textInput(wsRpy[2], (value) => updateVec("rpy_deg", 2, value), {number: true, hint: "0"}), "绕 Z 轴 (ZYX)"),
    ]),
    previewHost.box,
  ], resetPoseBtn));

  if (!draft) {
    contents.push(panel("当前编辑的机型场景", [element("div", "fields", [
      field("机型场景文件", textInput(saved.scene), "在机型参数页切换要编辑的模型。"),
      field("仿真步长 (s)", textInput(timestep, (value) => { timestep = value; dirty = true; status(); },
        {number: true})),
    ])]));
  }
  main.replaceChildren(...contents);
  syncScenePreview();
}

function motorInputs(target, fallback, onChange) {
  return Object.entries(motorFields).map(([key, label]) =>
    field(label, textInput(target[key], (value) => onChange(key, value),
      {number: true, hint: String(fallback[key])})));
}

function openMotor(row) {
  const fields = [
    field("速度伺服增益", textInput(row.velocity_gain, (value) => setValue(row, "velocity_gain", value),
      {number: true, hint: String(model.velocity_gain ?? 1)})),
    ...motorInputs(row.motor ?? {}, {...saved.motorDefaults, ...model.motor_defaults}, (key, value) => {
      row.motor ??= {};
      setValue(row.motor, key, value);
      if (!Object.keys(row.motor).length) delete row.motor;
    }),
  ];
  $("motor-detail").replaceChildren(...fields);
  $("motor-dialog").querySelector("h2").textContent = row.joint || "单桨参数";
  $("motor-dialog").showModal();
}

function tablePanel(title, group, columns, blank) {
  const rows = model[group] ?? [];
  const add = button("添加", () => {
    model[group] ??= [];
    model[group].push({...blank});
    dirty = true;
    renderVehicle();
    status();
  });
  if (!rows.length) return panel(title, [element("div", "empty", ["尚未配置通道。"])], add);
  const headings = ["顺序", ...columns.map((column) => column.label), "操作"];
  const head = element("thead", "", [element("tr", "", headings.map((name) => element("th", "", [name])))]);
  const body = element("tbody");
  rows.forEach((row, index) => {
    const cells = [element("td", "", [String(index + 1)])];
    for (const column of columns) {
      const key = column.key;
      const storedKey = key === "ROS_name" && Object.hasOwn(row, "name") ? "name" : key;
      const setter = (value) => setValue(row, storedKey, value);
      let input;
      if (column.choices) {
        input = selectInput(row[storedKey] ?? column.defaultValue, column.choices, (value) => {
          setter(value === "" && column.optional ? undefined : column.number && value ? Number(value) : value);
        }, column.placeholder ?? "请选择");
      } else {
        input = textInput(row[storedKey], (value) => setter(value === "" && column.optional ? undefined : value),
          {number: column.number, list: key === "actuator" ? "actuator-names" : undefined, hint: column.hint});
      }
      input.setAttribute("aria-label", title + " " + (index + 1) + " " + column.label);
      cells.push(element("td", "", [input]));
    }
    const move = (offset) => {
      const other = index + offset;
      if (other < 0 || other >= rows.length) return;
      [rows[index], rows[other]] = [rows[other], rows[index]];
      dirty = true;
      renderVehicle();
      status();
    };
    const up = button("上移", () => move(-1));
    const down = button("下移", () => move(1));
    up.disabled = index === 0;
    down.disabled = index === rows.length - 1;
    const actions = [up, down];
    if (group === "rotors") actions.push(button("单桨参数", () => openMotor(row)));
    actions.push(button("移除", () => {
      rows.splice(index, 1);
      dirty = true;
      renderVehicle();
      status();
    }, "dangerous"));
    cells.push(element("td", "", [element("span", "row-actions", actions)]));
    body.append(element("tr", "", cells));
  });
  return panel(title, [element("div", "table-wrap", [element("table", "", [head, body])])], add);
}

function initialPosePanel(inventory) {
  const original = inventory.initialPoses?.[model.body];
  if (!original) {
    return panel("初始位置和朝向", [
      element("div", "empty", ["选择根刚体位于 robot.xml 中的机身参考 site。"]),
    ]);
  }
  const axes = ["X", "Y", "Z"];
  const inputs = axes.map((axis, index) => field(
    "初始 " + axis + " (m)",
    textInput((poseEdits.position_m ?? original.position_m)[index], (value) => {
      const position = [...(poseEdits.position_m ?? original.position_m)];
      position[index] = value;
      setValue(poseEdits, "position_m", position);
    }, {number: true}),
  ));
  const heading = original.heading_deg === null ? null :
    (value) => setValue(poseEdits, "heading_deg", value);
  const shownHeading = heading ? Number(original.heading_deg.toFixed(6)) : null;
  inputs.push(field("机头朝向 (°)", textInput(poseEdits.heading_deg ?? shownHeading,
    heading, {number: true, hint: heading ? "沿用 XML" : "机身 site 的 +X 竖直"}),
  "机身 site 的 +X 朝向。0° 朝世界 +X，90° 朝世界 +Y。", true));
  return panel("初始位置和朝向", [
    element("div", "fields three", inputs),
  ], element("code", "path-label", [original.file]));
}

function renderVehicle() {
  const context = draft?.plan ?? saved;
  const inventory = context.inventory;
  $("model-path").textContent = context.config;
  const contents = [];
  const missing = fileWarning(inventory);
  if (missing) contents.push(missing);
  if (draft) {
    const intro = [element("p", "", ["将模型保存到 " + context.scene.replace(/\/scene\.xml$/, "") + "。"])];
    if (context.matchedRotors.length) intro.push(element("p", "", ["已复用 " + context.matchedRotors.length + " 个同名旋翼通道。"]));
    intro.push(checkbox("已核对桨序、旋向和推力轴", draft.confirmed,
      (value) => { draft.confirmed = value; status(); }));
    intro.push(checkbox("设为启动机型", draft.makeCurrent,
      (value) => { draft.makeCurrent = value; status(); }));
    contents.push(panel("确认导入", [element("div", "fields", intro)],
      button("返回导入", () => {
        if (!confirm("放弃当前导入表单中的参数修改？")) return;
        draft = null;
        dirty = false;
        model = structuredClone(saved.vehicle);
        timestep = saved.inventory.timestep;
        poseEdits = {};
        jointRefEdits = {};
        jointAxisFlips = {};
        renderGeneral();
        openTab("import");
      })));
  }

  const sites = Object.keys(inventory.sites);
  const jointKeys = Object.keys(inventory.joints).filter((name) => inventory.joints[name].type === "hinge");
  const hinges = {key: "joint", label: "关节", choices: jointKeys};
  const actuator = {key: "actuator", label: "执行器", optional: true, hint: "同关节名"};
  const effort = {key: "max_torque_nm", label: "最大力矩 (N·m)", number: true};
  const datalist = element("datalist");
  datalist.id = "actuator-names";
  for (const name of Object.keys(inventory.actuators)) {
    const option = element("option");
    option.value = name;
    datalist.append(option);
  }

  const headFields = [];
  if (!draft) headFields.push(field("编辑机型", selectInput(saved.config, saved.models.map((item) => [item, modelName(item)]),
    (value) => {
      if (!allowDiscard()) {
        renderVehicle();
        return;
      }
      refresh(value);
    }), "", true));
  headFields.push(
    field("机身参考 site", selectInput(model.body, sites, (value) => {
      setValue(model, "body", value);
      renderVehicle();
    }, "选择 site")),
    field("场景文件", textInput(context.scene)),
    field("速度伺服增益", textInput(model.velocity_gain, (value) => setValue(model, "velocity_gain", value),
      {number: true, hint: "1"})),
    field("仿真步长 (s)", textInput(timestep, (value) => {
      timestep = value;
      dirty = true;
      status();
    }, {number: true})),
  );
  contents.push(panel("模型和场景", [element("div", "fields", headFields), inventoryView(inventory)]), datalist);
  contents.push(initialPosePanel(inventory));
  contents.push(tablePanel("旋翼通道", "rotors", [
    hinges, actuator,
    {key: "spin", label: "旋向", choices: ["CW", "CCW"]},
    {key: "axis_sign", label: "推力轴", choices: [["1", "+1 同向"], ["-1", "−1 反向"]], number: true, defaultValue: 1},
    {key: "force_site", label: "施力点", choices: sites, optional: true, placeholder: "关节锚点"},
  ], {joint: "", spin: "", axis_sign: ""}));

  const defaults = motorInputs(model.motor_defaults ?? {}, saved.motorDefaults, (key, value) => {
    model.motor_defaults ??= {};
    setValue(model.motor_defaults, key, value);
  });
  contents.push(panel("默认电机参数", [element("div", "fields three", defaults)]));
  contents.push(tablePanel("位置控制 (PID)", "P_pid", [
    hinges, actuator, ...["kp", "ki", "kd"].map((key) => ({key, label: key, number: true, hint: key === "kp" ? "" : "0"})),
    effort, {key: "integral_limit_nm", label: "积分限幅 (N·m)", number: true, hint: "0"},
  ], {joint: ""}));
  contents.push(tablePanel("直接力矩控制", "T_ctrl", [hinges, actuator, effort], {joint: ""}));
  contents.push(tablePanel("反馈坐标点", "frames", [
    {key: "ROS_name", label: "话题名称"}, {key: "site", label: "Site", choices: sites},
  ], {ROS_name: "", site: ""}));
  $("vehicle").replaceChildren(...contents);
}

function renderUpload() {
  const result = $("import-result");
  if (!upload || !saved) {
    result.replaceChildren();
    return;
  }
  const folder = textInput("model/" + (upload.name.trim() || "机型名称") + "/");
  const controls = [
    field("机型名称", textInput(upload.name, (value) => {
      upload.name = value;
      folder.value = "model/" + (value.trim() || "机型名称") + "/";
    }, {hint: "例如 good"})),
    field("保存位置", folder, "在 rotors_mujoco/model/ 下新建同名目录。"),
    field("复用现有通道映射", selectInput(upload.template, saved.models.map((item) => [item, modelName(item)]),
      (value) => { upload.template = value; }, "新建映射"), "只带入仍能找到对应名称的通道。", true),
  ];
  const warning = fileWarning(upload.inventory);
  if (warning) warning.classList.add("inline-notice");
  const name = element("div", "notice info inline-notice", [upload.filename]);
  result.replaceChildren(name, ...(warning ? [warning] : []), element("div", "fields", controls),
    inventoryView(upload.inventory),
    element("div", "panel-actions", [
      button("配置参数", () => {
        if (!allowDiscard()) return;
        action(async () => {
          const values = {token: upload.token, name: upload.name.trim(), template: upload.template};
          const plan = await api("/api/import/plan", values);
          selector = structuredClone(saved.selector);
          draft = {values, plan, makeCurrent: false, confirmed: false};
          model = structuredClone(plan.vehicle);
          timestep = plan.inventory.timestep;
          poseEdits = {};
          jointRefEdits = {};
          jointAxisFlips = {};
          dirty = false;
          renderGeneral();
          renderVehicle();
          openTab("model");
        });
      }, "primary"),
      button("取消导入", () => {
        if (draft && !allowDiscard()) return;
        action(async () => {
          await api("/api/import/cancel", {token: upload.token});
          upload = null;
          if (draft) useState(saved);
          renderUpload();
        });
      }),
    ]));
}

function useState(state) {
  saved = state;
  selector = structuredClone(state.selector);
  model = structuredClone(state.vehicle);
  timestep = state.inventory.timestep;
  poseEdits = {};
  jointRefEdits = {};
  jointAxisFlips = {};
  draft = null;
  dirty = false;
  $("connection").textContent = "已连接本地工程";
  $("connection").dataset.ready = "true";
  scenePreviewRobotCache.clear();
  scenePreviewWorldCache.clear();
  renderGeneral();
  renderVehicle();
  renderUpload();
  if (tab === "zero") ensureViewerLoaded(true);
  else if (viewerScene && viewerLoadedKey !== state.config + ":" + state.modelRevision) viewerLoadedKey = "";
}

function allowDiscard() {
  return (!dirty && !draft) || confirm("放弃尚未保存的修改？");
}

function refresh(config) {
  return action(async () => {
    const suffix = config ? "?config=" + encodeURIComponent(config) : "";
    useState(await api("/api/state" + suffix));
  });
}

$("reload").addEventListener("click", () => {
  if (allowDiscard()) refresh(saved?.config);
});
$("save").addEventListener("click", () => action(async () => {
  const common = {
    vehicle: model, timestep, initialPose: poseEdits,
    jointRefs: jointRefEdits, jointAxisFlips,
    selectorRevision: saved.selectorRevision,
  };
  if (draft && !draft.confirmed) throw new Error("请先确认已核对桨序、旋向和推力轴。");
  const state = draft
    ? await api("/api/import/finish", {...common, ...draft.values,
      confirmed: draft.confirmed, makeCurrent: draft.makeCurrent})
    : await api("/api/save", {...common, selector, config: saved.config, modelRevision: saved.modelRevision});
  if (draft) upload = null;
  useState(state);
}, "已保存 · 下次手动启动时加载"));

function uploadZip(file) {
  if (!file || busy) return;
  if (!/\.zip$/i.test(file.name)) {
    error("请选择 ZIP 文件。");
    return;
  }
  if (draft && !allowDiscard()) return;
  action(async () => {
    if (upload) await api("/api/import/cancel", {token: upload.token});
    upload = null;
    if (draft) useState(saved);
    renderUpload();
    const response = await api("/api/upload", file);
    upload = {...response, filename: file.name, name: "", template: ""};
    renderUpload();
  });
}
for (const control of document.querySelectorAll("[data-tab]")) {
  control.addEventListener("click", () => {
    if (control.dataset.tab === "simulation" && draft) {
      error("请先保存导入的模型，或在机型参数页返回导入。");
      return;
    }
    if (control.dataset.tab === "zero" && draft) {
      error("请先保存导入的模型，再进入零位与轴线调节。");
      return;
    }
    error();
    if (control.dataset.tab === "simulation" && saved) renderGeneral();
    if (control.dataset.tab === "model" && saved) renderVehicle();
    openTab(control.dataset.tab);
  });
}

// ---------- Zero-position & Axis Alignment View ----------

const radToDeg = (r) => (r * 180) / Math.PI;
const degToRad = (d) => (d * Math.PI) / 180;
const fmtNum = (n, digits = 3) => (Number.isFinite(n) ? Number(n.toFixed(digits)).toString() : "—");
const fmtDeg = (n, digits = 3) => (Number.isFinite(n) ? n.toFixed(digits) + "°" : "—");

function initViewerIfNeeded() {
  if (viewer || typeof window.JointViewer !== "function") return viewer;
  viewer = new window.JointViewer($("viewer-stage"), {
    onProgress: (done, total) => {
      const el = $("viewer-progress");
      if (!total || done >= total) {
        el.hidden = true;
      } else {
        el.hidden = false;
        el.textContent = `正在加载网格 ${done}/${total}…`;
      }
    },
    onMeasure: (meas) => {
      viewerMeasure = meas;
      renderAngleReadout();
    },
  });
  for (const btn of document.querySelectorAll("[data-view]")) {
    btn.addEventListener("click", () => viewer?.setViewPreset(btn.dataset.view));
  }
  const bindToggle = (id, prop, invert = false) => {
    $(id).addEventListener("click", (e) => {
      if (!viewer) return;
      viewer[prop] = !viewer[prop];
      const active = invert ? !viewer[prop] : viewer[prop];
      e.currentTarget.setAttribute("aria-pressed", String(active));
      e.currentTarget.classList.toggle("active-toggle", active);
      viewer.requestRender();
    });
  };
  bindToggle("toggle-world", "showWorldAxes");
  bindToggle("toggle-frames", "showFrames");
  $("toggle-closing").addEventListener("click", (e) => {
    if (!viewer) return;
    viewer.hideClosingSites = !viewer.hideClosingSites;
    const active = !viewer.hideClosingSites;
    e.currentTarget.setAttribute("aria-pressed", String(active));
    e.currentTarget.classList.toggle("active-toggle", active);
    viewer.requestRender();
    renderAxisControls();
  });
  bindToggle("toggle-axes", "showJointAxes");
  bindToggle("toggle-xray", "xray");
  $("toggle-fullmesh").addEventListener("click", (e) => {
    if (!viewer) return;
    const next = viewer.quality === "full" ? "preview" : "full";
    viewer.setQuality(next);
    const active = next === "full";
    e.currentTarget.setAttribute("aria-pressed", String(active));
    e.currentTarget.classList.toggle("active-toggle", active);
  });
  return viewer;
}

function jointMetaByName(name) {
  return viewerScene?.joints?.find((j) => j.name === name) ?? null;
}

function currentRefRad(name) {
  if (Object.hasOwn(jointRefEdits, name)) return jointRefEdits[name];
  return jointMetaByName(name)?.refRad ?? 0;
}

function currentRefMap() {
  const out = {};
  if (!viewerScene) return out;
  for (const j of viewerScene.joints) {
    if (Object.hasOwn(jointRefEdits, j.name)) out[j.name] = jointRefEdits[j.name];
  }
  return out;
}

function currentFlipMap() {
  const out = {};
  if (!viewerScene) return out;
  for (const j of viewerScene.joints) {
    if (jointAxisFlips[j.name]) out[j.name] = true;
  }
  return out;
}

function setJointFlip(name, flipped) {
  const meta = jointMetaByName(name);
  if (!meta || !meta.editable) return;
  if (flipped) jointAxisFlips[name] = true;
  else delete jointAxisFlips[name];
  dirty = Object.keys(jointRefEdits).length > 0 || Object.keys(jointAxisFlips).length > 0 || dirty;
  status();
  renderZeroControls();
  scheduleViewerSolve();
}

function currentTestAngles() {
  if (!viewerShowCad || !viewerScene) return {};
  const out = {};
  for (const j of viewerScene.joints) {
    out[j.name] = currentRefRad(j.name);
  }
  return out;
}

function setJointRef(name, rad) {
  const meta = jointMetaByName(name);
  if (!meta || !meta.editable || !Number.isFinite(rad)) return;
  if (Math.abs(rad - meta.refRad) < 1e-9) {
    delete jointRefEdits[name];
  } else {
    jointRefEdits[name] = rad;
  }
  dirty = Object.keys(jointRefEdits).length > 0 || dirty;
  status();
  syncZeroInputs();
  scheduleViewerSolve();
}

function updateSolverBadge(pose) {
  const badge = $("viewer-badge");
  if (!badge) return;
  badge.classList.remove("warn", "ok");
  if (!viewerScene) {
    badge.textContent = "未加载模型";
    return;
  }
  if (pose?.note === "fk_fallback" || !viewerScene.solverAvailable) {
    badge.classList.add("warn");
    badge.textContent = viewerScene.solverError
      ? "FK 预览（求解器不可用: " + viewerScene.solverError.slice(0, 60) + "）"
      : "FK 预览（未连接 MuJoCo 求解器）";
    return;
  }
  const neq = pose?.neq ?? viewerScene.equality?.length ?? 0;
  if (neq === 0) {
    badge.classList.add("ok");
    badge.textContent = "MuJoCo 4.0.1 运动学预览 · 开链（无闭链约束）";
  } else if (!viewerSolveEq) {
    badge.classList.add("warn");
    badge.textContent = `闭链求解已暂停（${neq} 个约束）`;
  } else if (pose?.converged) {
    badge.classList.add("ok");
    const errMm = (pose.maxError || 0) * 1000;
    badge.textContent = `MuJoCo 闭链已收敛 · ${neq} 约束 · 残差 ${errMm.toExponential(1)} mm (${pose.iterations || 0} 步)`;
  } else {
    badge.classList.add("warn");
    const errMm = (pose?.maxError || 0) * 1000;
    badge.textContent = `超出闭链可达范围 · 残差 ${errMm.toFixed(2)} mm`;
  }
}

async function scheduleViewerSolve() {
  if (!viewerScene || !viewer) return;
  if (solveInFlight) {
    solveQueued = true;
    return;
  }
  solveInFlight = true;
  try {
    const pose = await api("/api/viewer/solve", {
      config: viewerScene.config,
      refOverrides: currentRefMap(),
      testAngles: currentTestAngles(),
      axisFlips: currentFlipMap(),
      solveEq: viewerSolveEq,
      warmStart: true,
    });
    if (pose?.ok) {
      viewer.setPose(pose);
      updateSolverBadge(pose);
    }
  } catch (err) {
    error(err.message);
  } finally {
    solveInFlight = false;
    if (solveQueued) {
      solveQueued = false;
      scheduleViewerSolve();
    }
  }
}

async function ensureViewerLoaded(force = false) {
  if (!saved) return;
  initViewerIfNeeded();
  const key = saved.config + ":" + saved.modelRevision;
  if (!force && viewerScene && viewerLoadedKey === key) {
    viewer?.resize();
    scheduleViewerSolve();
    renderZeroControls();
    renderAxisControls();
    return;
  }
  $("zero-path").textContent = saved.config;
  $("viewer-badge").textContent = "正在加载模型与 frame 轴线…";
  $("viewer-badge").classList.remove("warn", "ok");
  try {
    const scene = await api("/api/viewer/scene?config=" + encodeURIComponent(saved.config));
    const sameConfig = viewerScene && viewerScene.config === scene.config;
    viewerScene = scene;
    viewerLoadedKey = key;
    if (!sameConfig) {
      const preferred = scene.joints.find((j) => j.role === "pid") ||
                        scene.joints.find((j) => j.role === "torque") ||
                        scene.joints.find((j) => j.role === "other") ||
                        scene.joints[0];
      viewerJoint = preferred?.name || "";
      viewerSolveEq = scene.equality.length > 0;
      viewerArmAxis = "auto";
      viewerRefAxis = "world:+Z";
      viewerGoalDeg = 0;
    } else if (!scene.joints.some((j) => j.name === viewerJoint)) {
      viewerJoint = scene.joints[0]?.name || "";
    }
    viewer?.setScene(scene);
    viewer?.setSelectedJoint(viewerJoint);
    viewer?.setAxisSelection(viewerArmAxis, viewerRefAxis, viewerGoalDeg);
    updateSolverBadge(scene.pose);
    renderZeroControls();
    renderAxisControls();
    viewer?.resize();
    if (Object.keys(jointRefEdits).length > 0 || viewerShowCad) {
      scheduleViewerSolve();
    }
  } catch (err) {
    error(err.message);
    $("viewer-badge").classList.add("warn");
    $("viewer-badge").textContent = "模型加载失败";
  }
}

function syncZeroInputs() {
  const slider = $("zero-slider");
  const degIn = $("zero-deg");
  const radIn = $("zero-rad");
  const refHint = $("zero-xml-ref");
  if (!slider || !degIn || !radIn || !viewerJoint) return;
  const refRad = currentRefRad(viewerJoint);
  const cmdRad = -refRad;
  const cmdDeg = radToDeg(cmdRad);
  if (document.activeElement !== slider) slider.value = String(Math.max(Number(slider.min), Math.min(Number(slider.max), cmdDeg)));
  if (document.activeElement !== degIn) degIn.value = fmtNum(cmdDeg, 3);
  if (document.activeElement !== radIn) radIn.value = fmtNum(cmdRad, 5);
  if (refHint) {
    const meta = jointMetaByName(viewerJoint);
    const flipped = Boolean(jointAxisFlips[viewerJoint]);
    const effAxis = meta?.localAxis ? meta.localAxis.map((v) => fmtNum(flipped ? -v : v, 3)).join(" ") : "";
    refHint.textContent = `实际写入 XML: ref = ${fmtNum(radToDeg(refRad), 3)}° (${fmtNum(refRad, 5)} rad)` +
      (effAxis ? ` · axis = "${effAxis}"${flipped ? "（已反转）" : ""}` : "");
  }
  const chips = $("zero-mod-chips");
  if (chips) renderModChips(chips);
}

function renderModChips(container) {
  const names = [...new Set([...Object.keys(jointRefEdits), ...Object.keys(jointAxisFlips)])];
  if (!names.length) {
    container.replaceChildren(element("small", "muted", ["尚未修改任何关节零位或正反转。"]));
    return;
  }
  const nodes = names.map((name) => {
    const parts = [];
    if (Object.hasOwn(jointRefEdits, name)) {
      const refRad = jointRefEdits[name];
      const cmdDeg = radToDeg(-refRad);
      parts.push(`${cmdDeg >= 0 ? "+" : ""}${fmtDeg(cmdDeg, 2)} (ref ${fmtDeg(radToDeg(refRad), 2)})`);
    }
    if (jointAxisFlips[name]) parts.push("反转轴");
    const chip = element("button", "mod-chip", [`${name}: ${parts.join(" · ")}`]);
    chip.type = "button";
    chip.title = "点击切换到该关节";
    chip.addEventListener("click", () => {
      viewerJoint = name;
      viewer?.setSelectedJoint(name);
      renderZeroControls();
      renderAxisControls();
    });
    return chip;
  });
  container.replaceChildren(...nodes);
}

function renderZeroControls() {
  const root = $("zero-controls");
  if (!root || !viewerScene) {
    if (root) root.replaceChildren();
    return;
  }
  const roleLabel = { pid: "PID", torque: "力矩", rotor: "旋翼", other: "铰链" };
  const body = element("div", "zero-body");

  // Model switcher
  const modelSelect = selectInput(saved.config, saved.models.map((item) => [item, modelName(item)]), (val) => {
    if (!allowDiscard()) {
      renderZeroControls();
      return;
    }
    refresh(val);
  });
  body.append(field("切换机型", modelSelect));

  // Joint selector
  const choices = viewerScene.joints.map((j) => {
    const mark = (Object.hasOwn(jointRefEdits, j.name) || jointAxisFlips[j.name]) ? " *" : "";
    return [j.name, `${j.name} [${roleLabel[j.role] || "铰链"}]${mark}`];
  });
  const jSelect = selectInput(viewerJoint, choices, (val) => {
    viewerJoint = val;
    viewer?.setSelectedJoint(val);
    renderZeroControls();
    renderAxisControls();
  }, viewerScene.joints.length ? undefined : "无可用旋转关节");
  body.append(field("目标旋转关节", jSelect));

  // Solver & preview toggles
  const eqCount = viewerScene.equality.length;
  const eqCheck = checkbox(
    eqCount ? `启用 MuJoCo 闭链求解（${eqCount} 个约束）` : "MuJoCo 闭链求解（当前模型为开链）",
    viewerSolveEq,
    (val) => { viewerSolveEq = val; scheduleViewerSolve(); },
  );
  if (!eqCount) eqCheck.querySelector("input").disabled = true;
  const cadToggle = element("div", "step-row", [
    button("预览零位 (qpos=0)", () => { viewerShowCad = false; renderZeroControls(); scheduleViewerSolve(); },
      "small" + (!viewerShowCad ? " active-toggle" : "")),
    button("CAD 原始姿态", () => { viewerShowCad = true; renderZeroControls(); scheduleViewerSolve(); },
      "small" + (viewerShowCad ? " active-toggle" : "")),
  ]);
  body.append(eqCheck, cadToggle);

  const meta = jointMetaByName(viewerJoint);
  if (meta) {
    // Show θ = -ref (matches ROS2 joint_position_rad sign: + = 正转, - = 反转)
    const refRad = currentRefRad(meta.name);
    const cmdRad = -refRad;
    const cmdDeg = radToDeg(cmdRad);
    const minDeg = meta.limited && meta.rangeRad ? Math.max(-180, -radToDeg(meta.rangeRad[1]) - 60) : -180;
    const maxDeg = meta.limited && meta.rangeRad ? Math.min(180, -radToDeg(meta.rangeRad[0]) + 60) : 180;

    const slider = document.createElement("input");
    slider.type = "range";
    slider.id = "zero-slider";
    slider.min = String(minDeg);
    slider.max = String(maxDeg);
    slider.step = "0.1";
    slider.value = String(Math.max(minDeg, Math.min(maxDeg, cmdDeg)));
    slider.disabled = !meta.editable;
    slider.addEventListener("input", () => setJointRef(meta.name, -degToRad(Number(slider.value))));

    const degIn = document.createElement("input");
    degIn.type = "number";
    degIn.id = "zero-deg";
    degIn.step = "any";
    degIn.value = fmtNum(cmdDeg, 3);
    degIn.disabled = !meta.editable;
    degIn.addEventListener("input", () => {
      if (degIn.value === "" || !Number.isFinite(degIn.valueAsNumber)) return;
      setJointRef(meta.name, -degToRad(degIn.valueAsNumber));
    });

    const radIn = document.createElement("input");
    radIn.type = "number";
    radIn.id = "zero-rad";
    radIn.step = "any";
    radIn.value = fmtNum(cmdRad, 5);
    radIn.disabled = !meta.editable;
    radIn.addEventListener("input", () => {
      if (radIn.value === "" || !Number.isFinite(radIn.valueAsNumber)) return;
      setJointRef(meta.name, -radIn.valueAsNumber);
    });

    const stepRow = element("div", "step-row", [-5, -1, -0.1, 0.1, 1, 5].map((delta) =>
      button((delta > 0 ? "+" : "") + delta + "°", () => {
        setJointRef(meta.name, currentRefRad(meta.name) - degToRad(delta));
      }, "small")));

    const flipped = Boolean(jointAxisFlips[meta.name]);
    const effAxis = meta.localAxis.map((v) => fmtNum(flipped ? -v : v, 3)).join(" ");
    const flipRow = field("发送角度正方向（修改 XML axis）", element("div", "step-row", [
      button("默认方向 (+axis)", () => setJointFlip(meta.name, false),
        "small" + (!flipped ? " active-toggle" : "")),
      button("反转方向 (−axis)", () => setJointFlip(meta.name, true),
        "small" + (flipped ? " active-toggle" : "")),
    ]), `增大角度时，仿真中绕当前青色转轴按右手定则（逆时针）旋转。`);

    const refHint = element("small", "muted");
    refHint.id = "zero-xml-ref";
    refHint.textContent = `实际写入 XML: ref = ${fmtNum(radToDeg(refRad), 3)}° (${fmtNum(refRad, 5)} rad) · axis = "${effAxis}"${flipped ? "（已反转）" : ""}`;

    const infoLine = element("div", "chip-list", [
      element("span", "joint-pill", [`刚体: ${meta.body}`]),
      element("span", "joint-pill", [`XML原值: ${fmtDeg(radToDeg(-meta.refRad), 3)}`]),
      element("span", "joint-pill", [`单位: ${viewerScene.compilerAngle === "degree" ? "°" : "rad"}`]),
    ]);

    const actions = element("div", "step-row", [
      button("设为 0 (CAD 原位)", () => setJointRef(meta.name, 0), "small"),
      button("恢复 XML 值", () => {
        delete jointAxisFlips[meta.name];
        setJointRef(meta.name, meta.refRad);
        renderZeroControls();
      }, "small"),
      button("全部恢复", () => {
        jointRefEdits = {};
        jointAxisFlips = {};
        renderZeroControls();
        scheduleViewerSolve();
        status();
      }, "small dangerous"),
    ]);

    body.append(
      infoLine,
      flipRow,
      element("div", "slider-row", [slider]),
      stepRow,
      element("div", "dual-num", [
        element("label", "", ["关节角度 (°)  右拖角度增大", degIn]),
        element("label", "", ["关节角度 (rad)", radIn]),
      ]),
      refHint,
      actions,
    );
  }

  const chips = element("div", "chip-list");
  chips.id = "zero-mod-chips";
  renderModChips(chips);
  body.append(element("div", "", [element("small", "muted", ["待写入 robot.xml 的修改（点击下方保存配置生效）："]), chips]));

  root.replaceChildren(panel("旋转关节零位与正反转 (joint ref / axis)", [body]));
}

function refAxisChoices() {
  const groups = [{
    label: "世界坐标轴 (world)",
    items: ["+X", "+Y", "+Z", "-X", "-Y", "-Z"].map((ax) => [`world:${ax}`, `world  ${ax}`]),
  }];
  if (viewerScene?.sites?.length) {
    const sites = viewerScene.sites.filter((s) => !(viewer?.hideClosingSites && s.name.startsWith("closing_")));
    const ordered = [...sites].sort((a, b) => Number(a.name.startsWith("closing_")) - Number(b.name.startsWith("closing_")));
    for (const s of ordered) {
      const display = s.alias ? `${s.alias} (${s.name})` : s.name;
      groups.push({
        label: `Frame: ${display}`,
        items: ["+X", "+Y", "+Z", "-X", "-Y", "-Z"].map((ax) => [`site:${s.name}:${ax}`, `${display}  ${ax}`]),
      });
    }
  }
  return groups;
}

function groupedSelect(value, groups, onChange) {
  const select = document.createElement("select");
  for (const g of groups) {
    const og = document.createElement("optgroup");
    og.label = g.label;
    for (const [k, label] of g.items) {
      const opt = element("option", "", [label]);
      opt.value = k;
      og.append(opt);
    }
    select.append(og);
  }
  select.value = value;
  select.addEventListener("change", () => onChange(select.value));
  return select;
}

function renderAxisControls() {
  const root = $("axis-controls");
  if (!root || !viewerScene) {
    if (root) root.replaceChildren();
    return;
  }
  const jMeta = jointMetaByName(viewerJoint);
  const autoLabel = jMeta?.armSourceLabel ? `自动（${jMeta.armSourceLabel}）` : "自动连杆方向";
  const armSelect = selectInput(viewerArmAxis, [
    ["auto", autoLabel],
    ["+X", "刚体局部 +X（投影到垂直平面）"],
    ["+Y", "刚体局部 +Y（投影到垂直平面）"],
    ["+Z", "刚体局部 +Z（投影到垂直平面）"],
    ["-X", "刚体局部 -X（投影到垂直平面）"],
    ["-Y", "刚体局部 -Y（投影到垂直平面）"],
    ["-Z", "刚体局部 -Z（投影到垂直平面）"],
  ], (val) => {
    viewerArmAxis = val;
    viewer?.setAxisSelection(viewerArmAxis, viewerRefAxis, viewerGoalDeg);
  });

  const groups = refAxisChoices();
  const refSelect = groupedSelect(viewerRefAxis, groups, (val) => {
    viewerRefAxis = val;
    viewer?.setAxisSelection(viewerArmAxis, viewerRefAxis, viewerGoalDeg);
  });

  const goalInput = document.createElement("input");
  goalInput.type = "number";
  goalInput.id = "goal-angle-deg";
  goalInput.step = "any";
  goalInput.min = "-360";
  goalInput.max = "360";
  goalInput.value = fmtNum(viewerGoalDeg, 3);
  goalInput.addEventListener("input", () => {
    if (goalInput.value === "" || !Number.isFinite(goalInput.valueAsNumber)) return;
    viewerGoalDeg = goalInput.valueAsNumber;
    viewer?.setAxisSelection(viewerArmAxis, viewerRefAxis, viewerGoalDeg);
  });

  const quickRow = element("div", "step-row", [-90, 0, 30, 45, 90, 180].map((ang) =>
    button((ang > 0 ? "+" : "") + ang + "°", () => {
      viewerGoalDeg = ang;
      goalInput.value = String(ang);
      viewer?.setAxisSelection(viewerArmAxis, viewerRefAxis, viewerGoalDeg);
    }, "small")));

  const readout = element("div", "angle-readout");
  readout.id = "angle-readout";
  const body = element("div", "zero-body", [
    field("随转轴旋转的轴线（橙色）", armSelect, "始终投影到垂直于关节转轴的平面内。"),
    field("参考轴线（蓝色 · 只读高亮）", refSelect, "世界坐标轴或模型设计的 frame/site 轴线。"),
    field("目标夹角 (°) — 绕当前关节正方向", goalInput),
    quickRow,
    readout,
  ]);
  root.replaceChildren(panel("旋转轴线夹角", [body]));
  renderAngleReadout();
}

function renderAngleReadout() {
  const box = $("angle-readout");
  if (!box) return;
  const m = viewerMeasure || viewer?.computeMeasurement();
  if (!m || !m.valid) {
    let msg = "请选择有效的旋转关节与参考轴线。";
    if (m?.reason === "arm_parallel") msg = "所选刚体局部轴与关节转轴平行，请切换其他方向（如自动连杆方向）。";
    else if (m?.reason === "ref_parallel") msg = "所选参考轴与关节转轴平行，无法在垂直平面内定义夹角，请换一条参考轴。";
    box.replaceChildren(element("small", "muted", [msg]));
    return;
  }
  const signedPhi = (m.phiDeg >= 0 ? "+" : "") + m.phiDeg.toFixed(3) + "°";
  const signedGoal = (m.signedGoalDeg >= 0 ? "+" : "") + m.signedGoalDeg.toFixed(3) + "°";
  const children = [
    element("div", "angle-big", [
      element("strong", "", [signedPhi]),
      element("span", "", [`3D夹角 ${fmtDeg(m.angle3Deg, 2)}`]),
    ]),
    element("div", "align-box", [
      element("span", "", [
        `目标: ${signedGoal}` +
        (m.refMoves
          ? " · 注意：参考 frame 随该关节一起转动，请改选固定刚体上的 frame 或世界轴"
          : ` · 需转动 ${-m.refDeltaDeg >= 0 ? "+" : ""}${(-m.refDeltaDeg).toFixed(3)}°（XML ref ${m.refDeltaDeg >= 0 ? "+" : ""}${m.refDeltaDeg.toFixed(3)}°）`),
      ]),
    ]),
  ];
  const meta = jointMetaByName(m.joint);
  if (meta?.editable && !m.refMoves) {
    const btnAlign = button(`应用到零位 (ref → ${signedGoal})`, () => {
      setJointRef(m.joint, currentRefRad(m.joint) + m.refDeltaRad);
    }, "small primary");
    children.push(element("div", "align-actions", [btnAlign]));
  }
  box.replaceChildren(...children);
}
$("choose").addEventListener("click", () => $("archive").click());
$("archive").addEventListener("change", (event) => {
  uploadZip(event.target.files[0]);
  event.target.value = "";
});
$("drop").addEventListener("dragover", (event) => {
  event.preventDefault();
  $("drop").classList.add("drag-over");
});
$("drop").addEventListener("dragleave", () => $("drop").classList.remove("drag-over"));
$("drop").addEventListener("drop", (event) => {
  event.preventDefault();
  $("drop").classList.remove("drag-over");
  uploadZip(event.dataTransfer.files[0]);
});
$("close-motor").addEventListener("click", () => $("motor-dialog").close());
window.addEventListener("beforeunload", (event) => {
  if (dirty || draft) {
    event.preventDefault();
    event.returnValue = "";
  }
});
refresh();
