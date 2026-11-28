"use strict";

const $ = (id) => document.getElementById(id);
const modelName = (path) => path.split("/").at(-1).replace(/\.ya?ml$/i, "");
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
let upload;
let draft;
let dirty = false;
let busy = false;
let tab = "simulation";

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
  for (const control of document.querySelectorAll("[data-tab]")) {
    const selected = control.dataset.tab === name;
    control.classList.toggle("active", selected);
    if (selected) control.setAttribute("aria-current", "page");
    else control.removeAttribute("aria-current");
    $(control.dataset.tab).hidden = !selected;
  }
  status();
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

function renderGeneral() {
  const savedActive = saved.selector.model_config;
  $("active-model").textContent = modelName(savedActive);
  $("side-config").textContent = savedActive;
  const main = $("general");
  const contents = [];
  if (saved.config === savedActive) {
    const missing = fileWarning(saved.inventory);
    if (missing) contents.push(missing);
  }
  const select = selectInput(selector.model_config, saved.models.map((item) => [item, modelName(item)]),
    (value) => setValue(selector, "model_config", value));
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
  if (!draft) {
    contents.push(panel("当前编辑的场景", [element("div", "fields", [
      field("场景文件", textInput(saved.scene), "在机型参数页切换要编辑的模型。"),
      field("仿真步长 (s)", textInput(timestep, (value) => { timestep = value; dirty = true; status(); },
        {number: true})),
    ])]));
  }
  main.replaceChildren(...contents);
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
  draft = null;
  dirty = false;
  $("connection").textContent = "已连接本地工程";
  $("connection").dataset.ready = "true";
  renderGeneral();
  renderVehicle();
  renderUpload();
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
  const common = {vehicle: model, timestep, initialPose: poseEdits, selectorRevision: saved.selectorRevision};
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
    error();
    if (control.dataset.tab === "simulation" && saved) renderGeneral();
    if (control.dataset.tab === "model" && saved) renderVehicle();
    openTab(control.dataset.tab);
  });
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
