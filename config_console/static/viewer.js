"use strict";

// Self-contained WebGL 3D viewer + 2D frame-axis overlay for joint zero-position tuning.
// Displays only the robot geometry, world coordinate axes, model frame (site) axes,
// and the selected hinge joint axis with live angle alignment.
(function () {
  const V3 = {
    add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
    sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
    scale: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
    dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
    cross: (a, b) => [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
    ],
    len: (a) => Math.hypot(a[0], a[1], a[2]),
    norm: (a) => {
      const l = Math.hypot(a[0], a[1], a[2]);
      return l > 1e-12 ? [a[0] / l, a[1] / l, a[2] / l] : [0, 0, 0];
    },
    rotQuat: (q, v) => {
      const [w, x, y, z] = q;
      const t = [
        2 * (y * v[2] - z * v[1]),
        2 * (z * v[0] - x * v[2]),
        2 * (x * v[1] - y * v[0]),
      ];
      return [
        v[0] + w * t[0] + (y * t[2] - z * t[1]),
        v[1] + w * t[1] + (z * t[0] - x * t[2]),
        v[2] + w * t[2] + (x * t[1] - y * t[0]),
      ];
    },
  };

  const AXIS_VECS = {
    "+X": [1, 0, 0],
    "+Y": [0, 1, 0],
    "+Z": [0, 0, 1],
    "-X": [-1, 0, 0],
    "-Y": [0, -1, 0],
    "-Z": [0, 0, -1],
  };

  function quatMul(a, b) {
    const [aw, ax, ay, az] = a;
    const [bw, bx, by, bz] = b;
    return [
      aw * bw - ax * bx - ay * by - az * bz,
      aw * bx + ax * bw + ay * bz - az * by,
      aw * by - ax * bz + ay * bw + az * bx,
      aw * bz + ax * by - ay * bx + az * bw,
    ];
  }

  function quatFromZyxDeg(rpyDeg) {
    const d2r = Math.PI / 180;
    const hr = 0.5 * (Number(rpyDeg?.[0]) || 0) * d2r;
    const hp = 0.5 * (Number(rpyDeg?.[1]) || 0) * d2r;
    const hy = 0.5 * (Number(rpyDeg?.[2]) || 0) * d2r;
    const cr = Math.cos(hr), sr = Math.sin(hr);
    const cp = Math.cos(hp), sp = Math.sin(hp);
    const cy = Math.cos(hy), sy = Math.sin(hy);
    const w = cr * cp * cy + sr * sp * sy;
    const x = sr * cp * cy - cr * sp * sy;
    const y = cr * sp * cy + sr * cp * sy;
    const z = cr * cp * sy - sr * sp * cy;
    const n = Math.hypot(w, x, y, z) || 1;
    return [w / n, x / n, y / n, z / n];
  }

  function quatToMat4(q, p) {
    const [w, x, y, z] = q;
    const n = Math.hypot(w, x, y, z) || 1;
    const qw = w / n, qx = x / n, qy = y / n, qz = z / n;
    const xx = qx * qx, yy = qy * qy, zz = qz * qz;
    const xy = qx * qy, xz = qx * qz, yz = qy * qz;
    const wx = qw * qx, wy = qw * qy, wz = qw * qz;
    return new Float32Array([
      1 - 2 * (yy + zz), 2 * (xy + wz), 2 * (xz - wy), 0,
      2 * (xy - wz), 1 - 2 * (xx + zz), 2 * (yz + wx), 0,
      2 * (xz + wy), 2 * (yz - wx), 1 - 2 * (xx + yy), 0,
      p[0], p[1], p[2], 1,
    ]);
  }

  function mat4Mul(a, b) {
    const out = new Float32Array(16);
    for (let c = 0; c < 4; c++) {
      for (let r = 0; r < 4; r++) {
        out[c * 4 + r] =
          a[r] * b[c * 4] +
          a[4 + r] * b[c * 4 + 1] +
          a[8 + r] * b[c * 4 + 2] +
          a[12 + r] * b[c * 4 + 3];
      }
    }
    return out;
  }

  function mat4TRS(pos, quat, scale) {
    const m = quatToMat4(quat, pos);
    m[0] *= scale[0]; m[1] *= scale[0]; m[2] *= scale[0];
    m[4] *= scale[1]; m[5] *= scale[1]; m[6] *= scale[1];
    m[8] *= scale[2]; m[9] *= scale[2]; m[10] *= scale[2];
    return m;
  }

  function mat4Perspective(fovRad, aspect, near, far) {
    const f = 1 / Math.tan(fovRad / 2);
    const nf = 1 / (near - far);
    return new Float32Array([
      f / aspect, 0, 0, 0,
      0, f, 0, 0,
      0, 0, (far + near) * nf, -1,
      0, 0, 2 * far * near * nf, 0,
    ]);
  }

  function mat4LookAt(eye, target, up) {
    const z = V3.norm(V3.sub(eye, target));
    let x = V3.cross(up, z);
    if (V3.len(x) < 1e-6) x = V3.cross([0, 1, 0], z);
    x = V3.norm(x);
    const y = V3.cross(z, x);
    return new Float32Array([
      x[0], y[0], z[0], 0,
      x[1], y[1], z[1], 0,
      x[2], y[2], z[2], 0,
      -V3.dot(x, eye), -V3.dot(y, eye), -V3.dot(z, eye), 1,
    ]);
  }

  function mat4MulVec4(m, v) {
    return [
      m[0]*v[0] + m[4]*v[1] + m[8]*v[2] + m[12]*v[3],
      m[1]*v[0] + m[5]*v[1] + m[9]*v[2] + m[13]*v[3],
      m[2]*v[0] + m[6]*v[1] + m[10]*v[2] + m[14]*v[3],
      m[3]*v[0] + m[7]*v[1] + m[11]*v[2] + m[15]*v[3],
    ];
  }

  function compileShader(gl, type, src) {
    const sh = gl.createShader(type);
    gl.shaderSource(sh, src);
    gl.compileShader(sh);
    if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
      throw new Error(gl.getShaderInfoLog(sh) || "Shader compile error");
    }
    return sh;
  }

  function createProgram(gl, vs, fs) {
    const prog = gl.createProgram();
    gl.attachShader(prog, compileShader(gl, gl.VERTEX_SHADER, vs));
    gl.attachShader(prog, compileShader(gl, gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
      throw new Error(gl.getProgramInfoLog(prog) || "Program link error");
    }
    return prog;
  }

  function makeBoxGeom() {
    const faces = [
      [[0,0,1], [[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]]],
      [[0,0,-1], [[-1,1,-1],[1,1,-1],[1,-1,-1],[-1,-1,-1]]],
      [[1,0,0], [[1,-1,-1],[1,1,-1],[1,1,1],[1,-1,1]]],
      [[-1,0,0], [[-1,-1,1],[-1,1,1],[-1,1,-1],[-1,-1,-1]]],
      [[0,1,0], [[-1,1,1],[1,1,1],[1,1,-1],[-1,1,-1]]],
      [[0,-1,0], [[-1,-1,-1],[1,-1,-1],[1,-1,1],[-1,-1,1]]],
    ];
    const pos = [], norm = [];
    for (const [n, q] of faces) {
      for (const idx of [0,1,2, 0,2,3]) {
        pos.push(...q[idx]);
        norm.push(...n);
      }
    }
    return { pos: new Float32Array(pos), norm: new Float32Array(norm) };
  }

  function makeSphereGeom(lat = 10, lon = 14) {
    const pos = [], norm = [];
    for (let i = 0; i < lat; i++) {
      const t0 = (i / lat) * Math.PI, t1 = ((i + 1) / lat) * Math.PI;
      for (let j = 0; j < lon; j++) {
        const p0 = (j / lon) * 2 * Math.PI, p1 = ((j + 1) / lon) * 2 * Math.PI;
        const pt = (t, p) => [Math.sin(t) * Math.cos(p), Math.sin(t) * Math.sin(p), Math.cos(t)];
        const a = pt(t0, p0), b = pt(t1, p0), c = pt(t1, p1), d = pt(t0, p1);
        for (const v of [a, b, c, a, c, d]) {
          pos.push(...v);
          norm.push(...v);
        }
      }
    }
    return { pos: new Float32Array(pos), norm: new Float32Array(norm) };
  }

  function makeCylinderGeom(segs = 18) {
    const pos = [], norm = [];
    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * 2 * Math.PI, a1 = ((i + 1) / segs) * 2 * Math.PI;
      const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
      const p00 = [c0, s0, -1], p10 = [c1, s1, -1], p11 = [c1, s1, 1], p01 = [c0, s0, 1];
      const n0 = [c0, s0, 0], n1 = [c1, s1, 0];
      pos.push(...p00, ...p10, ...p11, ...p00, ...p11, ...p01);
      norm.push(...n0, ...n1, ...n1, ...n0, ...n1, ...n0);
      pos.push(0, 0, 1, ...p01, ...p11);
      norm.push(0, 0, 1, 0, 0, 1, 0, 0, 1);
      pos.push(0, 0, -1, ...p10, ...p00);
      norm.push(0, 0, -1, 0, 0, -1, 0, 0, -1);
    }
    return { pos: new Float32Array(pos), norm: new Float32Array(norm) };
  }

  const MESH_VS = `
    attribute vec3 aPos;
    attribute vec3 aNorm;
    uniform mat4 uMVP;
    uniform mat4 uModel;
    varying vec3 vNorm;
    void main() {
      vec4 w = uModel * vec4(aPos, 1.0);
      vNorm = normalize(mat3(uModel) * aNorm);
      gl_Position = uMVP * w;
    }
  `;
  const MESH_FS = `
    precision mediump float;
    varying vec3 vNorm;
    uniform vec4 uColor;
    uniform float uHighlight;
    void main() {
      vec3 n = normalize(gl_FrontFacing ? vNorm : -vNorm);
      vec3 l1 = normalize(vec3(0.55, -0.45, 0.85));
      vec3 l2 = normalize(vec3(-0.65, 0.7, 0.35));
      float d1 = max(dot(n, l1), 0.0);
      float d2 = max(dot(n, l2), 0.0);
      float hemi = 0.5 + 0.5 * n.z;
      vec3 base = mix(uColor.rgb, vec3(0.05, 0.68, 0.56), uHighlight * 0.32);
      vec3 lit = base * (0.34 + 0.56 * d1 + 0.24 * d2 + 0.14 * hemi);
      vec3 halfVec = normalize(l1 + vec3(0.0, 0.0, 1.0));
      float spec = pow(max(dot(n, halfVec), 0.0), 28.0) * 0.14;
      gl_FragColor = vec4(clamp(lit + spec, 0.0, 1.0), uColor.a);
    }
  `;
  const LINE_VS = `
    attribute vec3 aPos;
    attribute vec3 aColor;
    uniform mat4 uVP;
    varying vec3 vColor;
    void main() {
      vColor = aColor;
      gl_Position = uVP * vec4(aPos, 1.0);
    }
  `;
  const LINE_FS = `
    precision mediump float;
    varying vec3 vColor;
    void main() {
      gl_FragColor = vec4(vColor, 1.0);
    }
  `;

  function parseAxisKey(key) {
    if (!key) return null;
    if (key.startsWith("world:")) {
      const axis = key.slice(6);
      if (!AXIS_VECS[axis]) return null;
      return { kind: "world", name: "world", axis, label: `world ${axis}` };
    }
    if (key.startsWith("site:")) {
      const rest = key.slice(5);
      const sep = rest.lastIndexOf(":");
      if (sep <= 0) return null;
      const name = rest.slice(0, sep);
      const axis = rest.slice(sep + 1);
      if (!AXIS_VECS[axis]) return null;
      return { kind: "site", name, axis, label: `${name} ${axis}` };
    }
    return null;
  }

  class JointViewer {
    constructor(stageEl, callbacks = {}) {
      this.stage = stageEl;
      this.callbacks = callbacks;
      this.glCanvas = document.createElement("canvas");
      this.glCanvas.className = "viewer-gl";
      this.ovCanvas = document.createElement("canvas");
      this.ovCanvas.className = "viewer-overlay";
      this.stage.replaceChildren(this.glCanvas, this.ovCanvas);

      this.gl = this.glCanvas.getContext("webgl", { antialias: true, alpha: false });
      this.ctx2d = this.ovCanvas.getContext("2d");
      this.width = 640;
      this.height = 480;
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);

      this.yaw = -2.35;
      this.pitch = 0.42;
      this.distance = 1.15;
      this.target = [0.15, 0, 0];

      this.scene = null;
      this.pose = null;
      this.meshBuffers = new Map();
      this.meshCacheKey = "";
      this.quality = "preview";
      this.loadToken = 0;

      this.xray = false;
      this.showJointAxes = true;
      this.showWorldAxes = true;
      this.showFrames = true;
      this.hideClosingSites = true;
      this.selectedJoint = "";
      this.armAxisKey = "auto"; // "auto" | "+X" | "+Y" | "+Z" | "-X" | "-Y" | "-Z"
      this.refAxisKey = "world:+Z";
      this.goalAngleDeg = 0; // signed degrees around the joint's effective +axis

      this.pointerDown = null;
      this.rafPending = false;
      this.lastVP = null;

      if (this.gl) this._initGL();
      this._bindEvents();
      this.resize();
      if (window.ResizeObserver) {
        this._ro = new ResizeObserver(() => this.resize());
        this._ro.observe(this.stage);
      }
      this.requestRender();
    }

    _initGL() {
      const gl = this.gl;
      this.meshProg = createProgram(gl, MESH_VS, MESH_FS);
      this.meshLoc = {
        aPos: gl.getAttribLocation(this.meshProg, "aPos"),
        aNorm: gl.getAttribLocation(this.meshProg, "aNorm"),
        uMVP: gl.getUniformLocation(this.meshProg, "uMVP"),
        uModel: gl.getUniformLocation(this.meshProg, "uModel"),
        uColor: gl.getUniformLocation(this.meshProg, "uColor"),
        uHighlight: gl.getUniformLocation(this.meshProg, "uHighlight"),
      };
      this.lineProg = createProgram(gl, LINE_VS, LINE_FS);
      this.lineLoc = {
        aPos: gl.getAttribLocation(this.lineProg, "aPos"),
        aColor: gl.getAttribLocation(this.lineProg, "aColor"),
        uVP: gl.getUniformLocation(this.lineProg, "uVP"),
      };

      const gPos = [], gCol = [];
      const half = 1.0, step = 0.1;
      for (let i = -10; i <= 10; i++) {
        const v = i * step;
        const maj = i === 0 ? [0.62, 0.72, 0.70] : (i % 5 === 0 ? [0.76, 0.82, 0.81] : [0.85, 0.89, 0.88]);
        gPos.push(v, -half, 0, v, half, 0);
        gCol.push(...maj, ...maj);
        gPos.push(-half, v, 0, half, v, 0);
        gCol.push(...maj, ...maj);
      }
      this.gridCount = gPos.length / 3;
      this.gridPosBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.gridPosBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(gPos), gl.STATIC_DRAW);
      this.gridColBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.gridColBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(gCol), gl.STATIC_DRAW);

      this.primitives = {
        box: this._uploadGeom(makeBoxGeom()),
        sphere: this._uploadGeom(makeSphereGeom()),
        cylinder: this._uploadGeom(makeCylinderGeom()),
      };
      gl.enable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.clearColor(0.933, 0.953, 0.949, 1.0);
    }

    _uploadGeom(geom) {
      const gl = this.gl;
      const posBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
      gl.bufferData(gl.ARRAY_BUFFER, geom.pos, gl.STATIC_DRAW);
      const normBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, normBuf);
      gl.bufferData(gl.ARRAY_BUFFER, geom.norm, gl.STATIC_DRAW);
      return { posBuf, normBuf, count: geom.pos.length / 3 };
    }

    _bindEvents() {
      const el = this.ovCanvas;
      el.addEventListener("contextmenu", (e) => e.preventDefault());
      el.addEventListener("pointerdown", (e) => {
        el.setPointerCapture(e.pointerId);
        this.pointerDown = { x: e.clientX, y: e.clientY, button: e.button, shift: e.shiftKey };
      });
      el.addEventListener("pointermove", (e) => {
        if (!this.pointerDown) return;
        const dx = e.clientX - this.pointerDown.x;
        const dy = e.clientY - this.pointerDown.y;
        this.pointerDown.x = e.clientX;
        this.pointerDown.y = e.clientY;
        if (this.pointerDown.button === 0 && !this.pointerDown.shift) {
          this.yaw -= dx * 0.0085;
          this.pitch = Math.max(-1.52, Math.min(1.52, this.pitch + dy * 0.0085));
        } else {
          this._pan(dx, dy);
        }
        this.requestRender();
      });
      el.addEventListener("pointerup", () => { this.pointerDown = null; });
      el.addEventListener("wheel", (e) => {
        e.preventDefault();
        const factor = Math.exp(e.deltaY * 0.0012);
        this.distance = Math.max(0.08, Math.min(8.0, this.distance * factor));
        this.requestRender();
      }, { passive: false });
    }

    _pan(dx, dy) {
      const eye = this._eyePos();
      const forward = V3.norm(V3.sub(this.target, eye));
      let right = V3.cross(forward, [0, 0, 1]);
      if (V3.len(right) < 1e-5) right = [1, 0, 0];
      right = V3.norm(right);
      const up = V3.norm(V3.cross(right, forward));
      const scale = this.distance * 0.0016;
      this.target = V3.add(this.target, V3.add(V3.scale(right, -dx * scale), V3.scale(up, dy * scale)));
    }

    _eyePos() {
      const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
      return [
        this.target[0] + this.distance * cp * Math.cos(this.yaw),
        this.target[1] + this.distance * cp * Math.sin(this.yaw),
        this.target[2] + this.distance * sp,
      ];
    }

    resize() {
      const rect = this.stage.getBoundingClientRect();
      this.width = Math.max(200, Math.round(rect.width));
      this.height = Math.max(200, Math.round(rect.height));
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);
      for (const c of [this.glCanvas, this.ovCanvas]) {
        c.width = Math.round(this.width * this.dpr);
        c.height = Math.round(this.height * this.dpr);
      }
      if (this.gl) this.gl.viewport(0, 0, this.glCanvas.width, this.glCanvas.height);
      this.requestRender();
    }

    setScene(scene) {
      this.scene = scene;
      this.pose = scene?.pose ?? null;
      const newKey = scene ? `${scene.config}:${scene.modelRevision}:${this.quality}` : "";
      if (newKey !== this.meshCacheKey) {
        this._clearMeshBuffers();
        this.meshCacheKey = newKey;
        if (scene) this._loadMeshes(scene);
      }
      this.fitView();
      this.requestRender();
      this._emitMeasure();
    }

    setQuality(quality) {
      if (this.quality === quality) return;
      this.quality = quality;
      if (this.scene) {
        this.meshCacheKey = "";
        this.setScene(this.scene);
      }
    }

    setPose(pose) {
      this.pose = pose;
      this.requestRender();
      this._emitMeasure();
    }

    setSelectedJoint(name) {
      this.selectedJoint = name || "";
      this.requestRender();
      this._emitMeasure();
    }

    setAxisSelection(armKey, refKey, goalAngleDeg) {
      if (armKey !== undefined) this.armAxisKey = armKey;
      if (refKey !== undefined) this.refAxisKey = refKey;
      if (goalAngleDeg !== undefined && Number.isFinite(goalAngleDeg)) this.goalAngleDeg = goalAngleDeg;
      this.requestRender();
      this._emitMeasure();
    }

    _clearMeshBuffers() {
      if (!this.gl) return;
      for (const entry of this.meshBuffers.values()) {
        this.gl.deleteBuffer(entry.posBuf);
        this.gl.deleteBuffer(entry.normBuf);
      }
      this.meshBuffers.clear();
    }

    async _loadMeshes(scene) {
      const token = ++this.loadToken;
      const names = Object.keys(scene.meshes || {});
      const total = names.length;
      let done = 0;
      this.callbacks.onProgress?.(0, total);
      const queue = [...names];
      const concurrency = 6;
      const worker = async () => {
        while (queue.length && token === this.loadToken) {
          const name = queue.shift();
          try {
            const url = `/api/viewer/mesh?config=${encodeURIComponent(scene.config)}&mesh=${encodeURIComponent(name)}&quality=${encodeURIComponent(this.quality)}&rev=${encodeURIComponent(scene.modelRevision)}`;
            const resp = await fetch(url);
            if (!resp.ok || token !== this.loadToken) continue;
            const buf = await resp.arrayBuffer();
            if (token !== this.loadToken || buf.byteLength < 12) continue;
            const dv = new DataView(buf);
            const nVerts = dv.getUint32(4, true);
            if (nVerts === 0) continue;
            const posOff = 12;
            const normOff = posOff + nVerts * 12;
            const pos = new Float32Array(buf, posOff, nVerts * 3);
            const norm = new Float32Array(buf, normOff, nVerts * 3);
            this.meshBuffers.set(name, this._uploadGeom({ pos, norm }));
            this.requestRender();
          } catch (_) {
            // Skip failed mesh cleanly
          } finally {
            done++;
            if (token === this.loadToken) this.callbacks.onProgress?.(done, total);
          }
        }
      };
      await Promise.all(Array.from({ length: Math.min(concurrency, total) }, worker));
      if (token === this.loadToken) this.callbacks.onProgress?.(total, total);
    }

    fitView() {
      if (!this.pose?.bodies) return;
      const pts = Object.entries(this.pose.bodies)
        .filter(([name]) => name !== "world")
        .map(([, b]) => b.pos);
      if (!pts.length) return;
      let min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
      for (const p of pts) {
        for (let k = 0; k < 3; k++) {
          min[k] = Math.min(min[k], p[k]);
          max[k] = Math.max(max[k], p[k]);
        }
      }
      this.target = [(min[0] + max[0]) / 2, (min[1] + max[1]) / 2, (min[2] + max[2]) / 2];
      const span = Math.max(0.25, V3.len(V3.sub(max, min)));
      this.distance = Math.max(0.55, span * 1.45);
      this.requestRender();
    }

    setViewPreset(name) {
      if (name === "iso") { this.yaw = -2.35; this.pitch = 0.42; }
      else if (name === "front") { this.yaw = 0; this.pitch = 0; }
      else if (name === "right") { this.yaw = -Math.PI / 2; this.pitch = 0; }
      else if (name === "top") { this.yaw = -Math.PI / 2; this.pitch = 1.5; }
      else if (name === "focus" && this.selectedJoint && this.pose?.joints?.[this.selectedJoint]) {
        this.target = [...this.pose.joints[this.selectedJoint].anchor];
        this.distance = Math.min(this.distance, 0.55);
      } else if (name === "reset") {
        this.yaw = -2.35; this.pitch = 0.42;
        this.fitView();
        return;
      }
      this.requestRender();
    }

    _sitePose(name) {
      const sp = this.pose?.sites?.[name];
      if (sp?.pos && sp?.quat) return sp;
      const meta = this.scene?.sites?.find((s) => s.name === name);
      if (!meta || !this.pose?.bodies) return null;
      const bp = this.pose.bodies[meta.body];
      if (!bp) return null;
      return {
        pos: V3.add(bp.pos, V3.rotQuat(bp.quat, meta.localPos)),
        quat: bp.quat,
      };
    }

    _resolveAxis(key) {
      const parsed = parseAxisKey(key);
      if (!parsed) return null;
      const local = AXIS_VECS[parsed.axis];
      if (parsed.kind === "world") {
        return { ...parsed, origin: [0, 0, 0], dir: local, body: "world" };
      }
      const sp = this._sitePose(parsed.name);
      const meta = this.scene?.sites?.find((s) => s.name === parsed.name);
      if (!sp || !meta) return null;
      const label = meta.alias ? `${meta.alias} ${parsed.axis}` : `${parsed.name} ${parsed.axis}`;
      return {
        ...parsed,
        label,
        origin: sp.pos,
        dir: V3.norm(V3.rotQuat(sp.quat, local)),
        body: meta.body,
      };
    }

    _isDescendant(bodyName, ancestorName) {
      if (!this.scene || !bodyName || !ancestorName || bodyName === "world") return false;
      const parentOf = new Map();
      for (const b of this.scene.bodies) parentOf.set(b.name, b.parent);
      let cur = bodyName;
      for (let i = 0; i < 64 && cur && cur !== "world"; i++) {
        if (cur === ancestorName) return true;
        cur = parentOf.get(cur);
      }
      return false;
    }

    _resolveArmAxis(jMeta, jPose) {
      if (!jMeta || !jPose || !this.pose?.bodies) return null;
      const bp = this.pose.bodies[jMeta.body];
      if (!bp) return null;
      const u = V3.norm(jPose.axis);
      let localDir = jMeta.armLocalDir || [1, 0, 0];
      let label = jMeta.armSourceLabel || "自动连杆方向";
      if (this.armAxisKey && this.armAxisKey !== "auto" && AXIS_VECS[this.armAxisKey]) {
        localDir = AXIS_VECS[this.armAxisKey];
        label = `刚体 ${this.armAxisKey}`;
      }
      const worldRaw = V3.norm(V3.rotQuat(bp.quat, localDir));
      const perp = V3.sub(worldRaw, V3.scale(u, V3.dot(worldRaw, u)));
      const plen = V3.len(perp);
      if (plen < 1e-4) {
        return {
          origin: jPose.anchor,
          dir: null,
          rawDir: worldRaw,
          parallelToAxis: true,
          label,
          body: jMeta.body,
        };
      }
      return {
        origin: jPose.anchor,
        dir: V3.scale(perp, 1 / plen),
        rawDir: worldRaw,
        parallelToAxis: false,
        label,
        body: jMeta.body,
      };
    }

    computeMeasurement() {
      const jPose = this.selectedJoint && this.pose?.joints?.[this.selectedJoint];
      const jMeta = this.selectedJoint && this.scene?.joints?.find((j) => j.name === this.selectedJoint);
      const ref = this._resolveAxis(this.refAxisKey);
      const arm = this._resolveArmAxis(jMeta, jPose);
      if (!jMeta || !jPose || !ref || !arm) {
        return { arm, ref, joint: jMeta?.name || "", valid: false };
      }
      if (arm.parallelToAxis) {
        return { arm, ref, joint: jMeta.name, valid: false, reason: "arm_parallel" };
      }
      const u = V3.norm(jPose.axis);
      // 3D angle between rotating arm axis and reference axis
      const dot3 = Math.max(-1, Math.min(1, V3.dot(arm.dir, ref.dir)));
      const angle3Deg = (Math.acos(dot3) * 180) / Math.PI;

      // Project reference axis onto the plane perpendicular to the joint's rotation axis u
      const rP = V3.sub(ref.dir, V3.scale(u, V3.dot(ref.dir, u)));
      const rLen = V3.len(rP);
      if (rLen < 1e-4) {
        return { arm, ref, joint: jMeta.name, angle3Deg, valid: false, reason: "ref_parallel" };
      }
      const refProj = V3.scale(rP, 1 / rLen);
      // Signed angle from refProj to arm.dir around joint's effective +u (CCW positive)
      const phiRad = Math.atan2(V3.dot(u, V3.cross(refProj, arm.dir)), V3.dot(refProj, arm.dir));
      const signedGoalDeg = this.goalAngleDeg;
      const signedGoalRad = (signedGoalDeg * Math.PI) / 180;
      const refMoves = this._isDescendant(ref.body, jMeta.body);
      // Rotating joint by (goal - phi) sets new signed angle to goal; increasing <joint ref> rotates arm negatively.
      const refDeltaRad = phiRad - signedGoalRad;
      // Compute goal direction ray in the joint plane for preview
      const perpRef = V3.cross(u, refProj);
      const goalDirVec = V3.norm(V3.add(
        V3.scale(refProj, Math.cos(signedGoalRad)),
        V3.scale(perpRef, Math.sin(signedGoalRad)),
      ));
      return {
        valid: true,
        joint: jMeta.name,
        axis: u,
        arm,
        ref,
        refProj,
        goalDirVec,
        angle3Deg,
        phiRad,
        phiDeg: (phiRad * 180) / Math.PI,
        signedGoalDeg,
        signedGoalRad,
        refDeltaRad,
        refDeltaDeg: (refDeltaRad * 180) / Math.PI,
        refMoves,
      };
    }

    _emitMeasure() {
      this.callbacks.onMeasure?.(this.computeMeasurement());
    }

    requestRender() {
      if (this.rafPending) return;
      this.rafPending = true;
      requestAnimationFrame(() => {
        this.rafPending = false;
        this.render();
      });
    }

    _project(world) {
      if (!this.lastVP) return null;
      const v = mat4MulVec4(this.lastVP, [world[0], world[1], world[2], 1]);
      if (v[3] <= 1e-4) return null;
      const nx = v[0] / v[3], ny = v[1] / v[3], nz = v[2] / v[3];
      if (nz < -1 || nz > 1) return null;
      return {
        x: (nx * 0.5 + 0.5) * this.width,
        y: (0.5 - ny * 0.5) * this.height,
        z: nz,
      };
    }

    _drawArrow(ctx, p0, p1, color, width = 2, headLen = 8, dashed = false) {
      const s0 = this._project(p0);
      const s1 = this._project(p1);
      if (!s0 || !s1) return null;
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(s0.x, s0.y);
      ctx.lineTo(s1.x, s1.y);
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      if (dashed) ctx.setLineDash([5, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
      if (headLen > 0 && Math.hypot(s1.x - s0.x, s1.y - s0.y) > 4) {
        const ang = Math.atan2(s1.y - s0.y, s1.x - s0.x);
        ctx.beginPath();
        ctx.moveTo(s1.x, s1.y);
        ctx.lineTo(s1.x - headLen * Math.cos(ang - 0.38), s1.y - headLen * Math.sin(ang - 0.38));
        ctx.lineTo(s1.x - headLen * Math.cos(ang + 0.38), s1.y - headLen * Math.sin(ang + 0.38));
        ctx.closePath();
        ctx.fillStyle = color;
        ctx.fill();
      }
      ctx.restore();
      return { s0, s1 };
    }

    _drawTriad(ctx, origin, quat, len, label, opts = {}) {
      const axes = [
        ["X", [1, 0, 0], "#dc2626"],
        ["Y", [0, 1, 0], "#16a34a"],
        ["Z", [0, 0, 1], "#2563eb"],
      ];
      const w = opts.width ?? 2.0;
      const head = opts.head ?? 7;
      for (const [axisName, localDir, color] of axes) {
        const dir = quat ? V3.rotQuat(quat, localDir) : localDir;
        const end = V3.add(origin, V3.scale(dir, len));
        const drawn = this._drawArrow(ctx, origin, end, color, w, head);
        if (drawn && opts.axisLabels) {
          ctx.font = "700 10.5px ui-monospace, monospace";
          ctx.fillStyle = color;
          ctx.fillText(opts.axisLabels[axisName] ?? axisName, drawn.s1.x + 4, drawn.s1.y - 3);
        }
      }
      const pc = this._project(origin);
      if (pc) {
        ctx.beginPath();
        ctx.arc(pc.x, pc.y, opts.dotRadius ?? 3.5, 0, Math.PI * 2);
        ctx.fillStyle = opts.dotFill ?? "#13473f";
        ctx.fill();
        ctx.lineWidth = 1.4;
        ctx.strokeStyle = "#fff";
        ctx.stroke();
        if (label) {
          ctx.font = opts.bold ? "700 11.5px ui-monospace, monospace" : "650 11px ui-monospace, monospace";
          const tw = ctx.measureText(label).width;
          ctx.fillStyle = opts.labelBg ?? "rgba(255,255,255,0.88)";
          ctx.fillRect(pc.x + 6, pc.y + 4, tw + 8, 16);
          ctx.strokeStyle = "rgba(19, 71, 63, 0.28)";
          ctx.lineWidth = 1;
          ctx.strokeRect(pc.x + 6, pc.y + 4, tw + 8, 16);
          ctx.fillStyle = "#12322f";
          ctx.fillText(label, pc.x + 10, pc.y + 15.5);
        }
      }
    }

    render() {
      const eye = this._eyePos();
      const aspect = this.width / Math.max(1, this.height);
      const proj = mat4Perspective((42 * Math.PI) / 180, aspect, 0.01, 40.0);
      const view = mat4LookAt(eye, this.target, [0, 0, 1]);
      this.lastVP = mat4Mul(proj, view);

      if (this.gl) this._renderGL(this.lastVP);
      this._renderOverlay();
    }

    _renderGL(vp) {
      const gl = this.gl;
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

      gl.useProgram(this.lineProg);
      gl.uniformMatrix4fv(this.lineLoc.uVP, false, vp);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.gridPosBuf);
      gl.enableVertexAttribArray(this.lineLoc.aPos);
      gl.vertexAttribPointer(this.lineLoc.aPos, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.gridColBuf);
      gl.enableVertexAttribArray(this.lineLoc.aColor);
      gl.vertexAttribPointer(this.lineLoc.aColor, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.LINES, 0, this.gridCount);

      if (!this.scene || !this.pose?.bodies) return;

      gl.useProgram(this.meshProg);
      gl.uniformMatrix4fv(this.meshLoc.uMVP, false, vp);
      gl.enableVertexAttribArray(this.meshLoc.aPos);
      gl.enableVertexAttribArray(this.meshLoc.aNorm);

      const selBody = this.selectedJoint
        ? (this.scene.joints.find((j) => j.name === this.selectedJoint)?.body || "")
        : "";
      const alphaScale = this.xray ? 0.36 : 1.0;
      gl.depthMask(!this.xray);

      for (const body of this.scene.bodies) {
        const bp = this.pose.bodies[body.name];
        if (!bp) continue;
        const bodyMat = quatToMat4(bp.quat, bp.pos);
        const hi = selBody && body.name === selBody ? 1.0 : 0.0;
        for (const geom of body.geoms) {
          let buf = null;
          let scale = [1, 1, 1];
          if (geom.type === "mesh") {
            buf = this.meshBuffers.get(geom.meshName);
            scale = geom.scale || [1, 1, 1];
          } else if (geom.type === "box" && geom.size?.length >= 3) {
            buf = this.primitives.box;
            scale = geom.size.slice(0, 3);
          } else if (geom.type === "sphere" && geom.size?.length >= 1) {
            buf = this.primitives.sphere;
            scale = [geom.size[0], geom.size[0], geom.size[0]];
          } else if ((geom.type === "cylinder" || geom.type === "capsule") && geom.size?.length >= 2) {
            buf = this.primitives.cylinder;
            scale = [geom.size[0], geom.size[0], geom.size[1]];
          }
          if (!buf) continue;
          const modelMat = mat4Mul(bodyMat, mat4TRS(geom.pos, geom.quat, scale));
          gl.uniformMatrix4fv(this.meshLoc.uModel, false, modelMat);
          const rgba = geom.rgba || [0.68, 0.72, 0.74, 1.0];
          gl.uniform4f(this.meshLoc.uColor, rgba[0], rgba[1], rgba[2], (rgba[3] ?? 1.0) * alphaScale);
          gl.uniform1f(this.meshLoc.uHighlight, hi);
          gl.bindBuffer(gl.ARRAY_BUFFER, buf.posBuf);
          gl.vertexAttribPointer(this.meshLoc.aPos, 3, gl.FLOAT, false, 0, 0);
          gl.bindBuffer(gl.ARRAY_BUFFER, buf.normBuf);
          gl.vertexAttribPointer(this.meshLoc.aNorm, 3, gl.FLOAT, false, 0, 0);
          gl.drawArrays(gl.TRIANGLES, 0, buf.count);
        }
      }
      gl.depthMask(true);
    }

    _renderOverlay() {
      const ctx = this.ctx2d;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.clearRect(0, 0, this.width, this.height);

      // 1) World coordinate axes
      if (this.showWorldAxes) {
        this._drawTriad(ctx, [0, 0, 0.001], null, 0.28, "world", {
          width: 2.6,
          head: 9,
          dotRadius: 4,
          dotFill: "#111827",
          axisLabels: { X: "+X", Y: "+Y", Z: "+Z" },
        });
      }

      if (!this.scene || !this.pose) return;

      // 2) Selected (and optionally all) hinge joint axes
      if (this.showJointAxes) {
        for (const j of this.scene.joints) {
          const jp = this.pose.joints?.[j.name];
          if (!jp) continue;
          const isSel = j.name === this.selectedJoint;
          const len = isSel ? 0.16 : 0.055;
          const a = V3.sub(jp.anchor, V3.scale(jp.axis, len * 0.45));
          const b = V3.add(jp.anchor, V3.scale(jp.axis, len));
          const drawn = this._drawArrow(
            ctx, a, b,
            isSel ? "#086e60" : "rgba(15, 118, 110, 0.45)",
            isSel ? 3.2 : 1.5,
            isSel ? 10 : 0,
            !isSel,
          );
          const pc = this._project(jp.anchor);
          if (pc) {
            ctx.beginPath();
            ctx.arc(pc.x, pc.y, isSel ? 4.5 : 2.6, 0, Math.PI * 2);
            ctx.fillStyle = isSel ? "#086e60" : "#0f766e";
            ctx.fill();
          }
          if (isSel && drawn) {
            ctx.font = "700 11px ui-monospace, monospace";
            ctx.fillStyle = "#064e44";
            ctx.fillText(`转轴: ${j.name}`, drawn.s1.x + 8, drawn.s1.y - 5);
          }
        }
      }

      // 3) Model-designed frame (site) coordinate axes (read-only visual references)
      if (this.showFrames && this.scene.sites) {
        for (const s of this.scene.sites) {
          if (this.hideClosingSites && s.name.startsWith("closing_")) continue;
          const sp = this._sitePose(s.name);
          if (!sp) continue;
          const display = s.alias ? `${s.alias} (${s.name})` : s.name;
          const isRef = this.refAxisKey.startsWith(`site:${s.name}:`);
          this._drawTriad(ctx, sp.pos, sp.quat, isRef ? 0.14 : 0.11, display, {
            width: isRef ? 2.5 : 2.1,
            head: isRef ? 8 : 6.5,
            dotRadius: isRef ? 4.2 : 3.4,
            dotFill: isRef ? "#0284c7" : "#0f766e",
            bold: isRef,
            axisLabels: { X: "X", Y: "Y", Z: "Z" },
          });
        }
      }

      // 4) Rotating arm axis (perp to joint axis), selected reference axis, current arc & goal ray
      const meas = this.computeMeasurement();
      if (meas.ref) {
        const tEnd = V3.add(meas.ref.origin, V3.scale(meas.ref.dir, 0.26));
        const drawn = this._drawArrow(ctx, meas.ref.origin, tEnd, "#0284c7", 3.8, 11);
        if (drawn) {
          ctx.font = "700 11px ui-monospace, monospace";
          const txt = `参考: ${meas.ref.label}`;
          const tw = ctx.measureText(txt).width;
          ctx.fillStyle = "rgba(2, 132, 199, 0.92)";
          ctx.fillRect(drawn.s1.x + 8, drawn.s1.y + 4, tw + 10, 18);
          ctx.fillStyle = "#fff";
          ctx.fillText(txt, drawn.s1.x + 13, drawn.s1.y + 17);
        }
      }

      if (meas.arm?.dir) {
        const c = meas.arm.origin;
        // Faint rotation-plane circle around the joint anchor to make perpendicular rotation crystal clear
        if (meas.refProj && meas.axis) {
          const rRing = 0.15;
          const b1 = meas.refProj;
          const b2 = V3.cross(meas.axis, b1);
          ctx.save();
          ctx.beginPath();
          let started = false;
          for (let i = 0; i <= 48; i++) {
            const a = (i / 48) * Math.PI * 2;
            const pt = V3.add(c, V3.scale(V3.add(V3.scale(b1, Math.cos(a)), V3.scale(b2, Math.sin(a))), rRing));
            const sp = this._project(pt);
            if (!sp) continue;
            if (!started) { ctx.moveTo(sp.x, sp.y); started = true; }
            else ctx.lineTo(sp.x, sp.y);
          }
          ctx.strokeStyle = "rgba(8, 110, 96, 0.26)";
          ctx.lineWidth = 1.4;
          ctx.setLineDash([4, 4]);
          ctx.stroke();
          ctx.restore();
        }

        // Parallel-transported reference projection ray at joint anchor
        if (meas.refProj) {
          this._drawArrow(ctx, c, V3.add(c, V3.scale(meas.refProj, 0.21)), "rgba(2, 132, 199, 0.78)", 2.2, 8, true);
        }

        // Goal direction preview ray (dashed emerald) when different from current arm
        if (meas.valid && meas.goalDirVec) {
          const diffAng = Math.abs(Math.atan2(
            Math.sin(meas.signedGoalRad - meas.phiRad),
            Math.cos(meas.signedGoalRad - meas.phiRad),
          ));
          if (diffAng > 0.015) {
            const gEnd = V3.add(c, V3.scale(meas.goalDirVec, 0.2));
            const gDrawn = this._drawArrow(ctx, c, gEnd, "rgba(16, 185, 129, 0.85)", 2.2, 8, true);
            if (gDrawn) {
              ctx.font = "700 10.5px ui-monospace, monospace";
              ctx.fillStyle = "#047857";
              ctx.fillText(`目标 ${meas.signedGoalDeg >= 0 ? "+" : ""}${meas.signedGoalDeg.toFixed(1)}°`, gDrawn.s1.x + 6, gDrawn.s1.y + 4);
            }
          }
        }

        // Rotating arm axis (bright orange)
        const sEnd = V3.add(c, V3.scale(meas.arm.dir, 0.23));
        const drawn = this._drawArrow(ctx, c, sEnd, "#ea580c", 4.0, 12);
        if (drawn) {
          ctx.font = "700 11px ui-monospace, monospace";
          const txt = "旋转轴线";
          const tw = ctx.measureText(txt).width;
          ctx.fillStyle = "rgba(234, 88, 12, 0.94)";
          ctx.fillRect(drawn.s1.x + 8, drawn.s1.y - 16, tw + 10, 18);
          ctx.fillStyle = "#fff";
          ctx.fillText(txt, drawn.s1.x + 13, drawn.s1.y - 3);
        }

        // Current signed arc from reference projection to rotating arm around +joint axis
        if (meas.valid && meas.refProj && meas.axis) {
          const rArc = 0.13;
          const b1 = meas.refProj;
          const b2 = V3.cross(meas.axis, b1);
          const phi = meas.phiRad;
          if (Math.abs(phi) > 0.015) {
            ctx.save();
            ctx.beginPath();
            let started = false;
            const steps = 28;
            for (let i = 0; i <= steps; i++) {
              const a = (i / steps) * phi;
              const d = V3.add(V3.scale(b1, Math.cos(a)), V3.scale(b2, Math.sin(a)));
              const sp = this._project(V3.add(c, V3.scale(d, rArc)));
              if (!sp) continue;
              if (!started) { ctx.moveTo(sp.x, sp.y); started = true; }
              else ctx.lineTo(sp.x, sp.y);
            }
            ctx.strokeStyle = "#086e60";
            ctx.lineWidth = 2.6;
            ctx.stroke();
            const midA = phi * 0.5;
            const midD = V3.add(V3.scale(b1, Math.cos(midA)), V3.scale(b2, Math.sin(midA)));
            const lbl = this._project(V3.add(c, V3.scale(midD, rArc * 1.25)));
            if (lbl) {
              const txt = `${meas.phiDeg >= 0 ? "+" : ""}${meas.phiDeg.toFixed(2)}°`;
              ctx.font = "700 11.5px ui-monospace, monospace";
              const tw = ctx.measureText(txt).width;
              ctx.fillStyle = "rgba(8, 110, 96, 0.94)";
              ctx.fillRect(lbl.x - tw / 2 - 5, lbl.y - 10, tw + 10, 20);
              ctx.fillStyle = "#fff";
              ctx.fillText(txt, lbl.x - tw / 2, lbl.y + 4);
            }
            ctx.restore();
          }
        }
      }
    }
  }

  class ScenePlacementViewer {
    constructor(stageEl, callbacks = {}) {
      this.stage = stageEl;
      this.callbacks = callbacks;
      this.glCanvas = document.createElement("canvas");
      this.glCanvas.className = "viewer-gl";
      this.ovCanvas = document.createElement("canvas");
      this.ovCanvas.className = "viewer-overlay";
      this.stage.replaceChildren(this.glCanvas, this.ovCanvas);

      this.gl = this.glCanvas.getContext("webgl", { antialias: true, alpha: false });
      this.ctx2d = this.ovCanvas.getContext("2d");
      this.width = 640;
      this.height = 380;
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);

      this.yaw = -2.25;
      this.pitch = 0.48;
      this.distance = 3.2;
      this.target = [0.6, 0.0, 0.45];

      this.robotScene = null;
      this.robotLabel = "";
      this.robotPoseOverride = null; // optional {deltaPos, deltaYawRad}
      this.robotMeshBuffers = new Map();
      this.robotMeshKey = "";
      this.robotLoadToken = 0;

      this.worldScene = null;
      this.worldSceneLabel = "";
      this.worldMeshBuffers = new Map();
      this.worldMeshKey = "";
      this.worldLoadToken = 0;

      this.envPos = [0, 0, 0];
      this.envRpyDeg = [0, 0, 0];

      this.showGrid = true;
      this.showAxes = true;
      this.showDistance = true;

      this.pointerDown = null;
      this.rafPending = false;
      this.lastVP = null;
      this._hasFittedOnce = false;

      if (this.gl) this._initGL();
      this._bindEvents();
      this.resize();
      if (window.ResizeObserver) {
        this._ro = new ResizeObserver(() => this.resize());
        this._ro.observe(this.stage);
      }
      this.requestRender();
    }

    _initGL() {
      const gl = this.gl;
      this.meshProg = createProgram(gl, MESH_VS, MESH_FS);
      this.meshLoc = {
        aPos: gl.getAttribLocation(this.meshProg, "aPos"),
        aNorm: gl.getAttribLocation(this.meshProg, "aNorm"),
        uMVP: gl.getUniformLocation(this.meshProg, "uMVP"),
        uModel: gl.getUniformLocation(this.meshProg, "uModel"),
        uColor: gl.getUniformLocation(this.meshProg, "uColor"),
        uHighlight: gl.getUniformLocation(this.meshProg, "uHighlight"),
      };
      this.lineProg = createProgram(gl, LINE_VS, LINE_FS);
      this.lineLoc = {
        aPos: gl.getAttribLocation(this.lineProg, "aPos"),
        aColor: gl.getAttribLocation(this.lineProg, "aColor"),
        uVP: gl.getUniformLocation(this.lineProg, "uVP"),
      };

      // World-scale 10m x 10m ground grid (0.5 m minor, 1.0 m major)
      const gPos = [], gCol = [];
      const half = 5.0, step = 0.5;
      for (let i = -10; i <= 10; i++) {
        const v = i * step;
        const maj = i === 0 ? [0.58, 0.70, 0.67] : (i % 2 === 0 ? [0.75, 0.82, 0.80] : [0.85, 0.89, 0.88]);
        gPos.push(v, -half, 0, v, half, 0);
        gCol.push(...maj, ...maj);
        gPos.push(-half, v, 0, half, v, 0);
        gCol.push(...maj, ...maj);
      }
      this.gridCount = gPos.length / 3;
      this.gridPosBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.gridPosBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(gPos), gl.STATIC_DRAW);
      this.gridColBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.gridColBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(gCol), gl.STATIC_DRAW);

      this.primitives = {
        box: this._uploadGeom(makeBoxGeom()),
        sphere: this._uploadGeom(makeSphereGeom()),
        cylinder: this._uploadGeom(makeCylinderGeom()),
      };
      gl.enable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.clearColor(0.933, 0.953, 0.949, 1.0);
    }

    _uploadGeom(geom) {
      const gl = this.gl;
      const posBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
      gl.bufferData(gl.ARRAY_BUFFER, geom.pos, gl.STATIC_DRAW);
      const normBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, normBuf);
      gl.bufferData(gl.ARRAY_BUFFER, geom.norm, gl.STATIC_DRAW);
      return { posBuf, normBuf, count: geom.pos.length / 3 };
    }

    _clearBufferMap(map) {
      if (!this.gl) return;
      for (const entry of map.values()) {
        this.gl.deleteBuffer(entry.posBuf);
        this.gl.deleteBuffer(entry.normBuf);
      }
      map.clear();
    }

    _bindEvents() {
      const el = this.ovCanvas;
      el.addEventListener("contextmenu", (e) => e.preventDefault());
      el.addEventListener("pointerdown", (e) => {
        el.setPointerCapture(e.pointerId);
        this.pointerDown = { x: e.clientX, y: e.clientY, button: e.button, shift: e.shiftKey };
      });
      el.addEventListener("pointermove", (e) => {
        if (!this.pointerDown) return;
        const dx = e.clientX - this.pointerDown.x;
        const dy = e.clientY - this.pointerDown.y;
        this.pointerDown.x = e.clientX;
        this.pointerDown.y = e.clientY;
        if (this.pointerDown.button === 0 && !this.pointerDown.shift) {
          this.yaw -= dx * 0.0085;
          this.pitch = Math.max(-1.52, Math.min(1.52, this.pitch + dy * 0.0085));
        } else {
          this._pan(dx, dy);
        }
        this.requestRender();
      });
      el.addEventListener("pointerup", () => { this.pointerDown = null; });
      el.addEventListener("wheel", (e) => {
        e.preventDefault();
        const factor = Math.exp(e.deltaY * 0.0012);
        this.distance = Math.max(0.25, Math.min(25.0, this.distance * factor));
        this.requestRender();
      }, { passive: false });
    }

    _pan(dx, dy) {
      const eye = this._eyePos();
      const forward = V3.norm(V3.sub(this.target, eye));
      let right = V3.cross(forward, [0, 0, 1]);
      if (V3.len(right) < 1e-5) right = [1, 0, 0];
      right = V3.norm(right);
      const up = V3.norm(V3.cross(right, forward));
      const scale = this.distance * 0.0016;
      this.target = V3.add(this.target, V3.add(V3.scale(right, -dx * scale), V3.scale(up, dy * scale)));
    }

    _eyePos() {
      const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
      return [
        this.target[0] + this.distance * cp * Math.cos(this.yaw),
        this.target[1] + this.distance * cp * Math.sin(this.yaw),
        this.target[2] + this.distance * sp,
      ];
    }

    resize() {
      const rect = this.stage.getBoundingClientRect();
      if (rect.width < 10 || rect.height < 10) return;
      this.width = Math.max(200, Math.round(rect.width));
      this.height = Math.max(200, Math.round(rect.height));
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);
      for (const c of [this.glCanvas, this.ovCanvas]) {
        c.width = Math.round(this.width * this.dpr);
        c.height = Math.round(this.height * this.dpr);
      }
      if (this.gl) this.gl.viewport(0, 0, this.glCanvas.width, this.glCanvas.height);
      this.requestRender();
    }

    setRobotScene(scene, label = "", poseOverride = null) {
      this.robotScene = scene;
      this.robotLabel = label;
      this.robotPoseOverride = poseOverride;
      const newKey = scene ? `${scene.config}:${scene.modelRevision}` : "";
      if (newKey !== this.robotMeshKey) {
        this._clearBufferMap(this.robotMeshBuffers);
        this.robotMeshKey = newKey;
        if (scene) {
          this._loadMeshes(
            Object.keys(scene.meshes || {}),
            (name) => `/api/viewer/mesh?config=${encodeURIComponent(scene.config)}&mesh=${encodeURIComponent(name)}&quality=preview&rev=${encodeURIComponent(scene.modelRevision)}`,
            this.robotMeshBuffers,
            "robot",
          );
        }
      }
      if (!this._hasFittedOnce && scene) {
        this.fitView();
        this._hasFittedOnce = true;
      }
      this.requestRender();
    }

    setRobotPoseOverride(poseOverride) {
      this.robotPoseOverride = poseOverride;
      this.requestRender();
    }

    setWorldScene(worldScene, label = "") {
      const prevKey = this.worldMeshKey;
      this.worldScene = worldScene;
      this.worldSceneLabel = label;
      const newKey = worldScene ? `${worldScene.path}` : "";
      if (newKey !== prevKey) {
        this._clearBufferMap(this.worldMeshBuffers);
        this.worldMeshKey = newKey;
        if (worldScene && Object.keys(worldScene.meshes || {}).length) {
          this._loadMeshes(
            Object.keys(worldScene.meshes || {}),
            (name) => `/api/viewer/world_scene_mesh?path=${encodeURIComponent(worldScene.path)}&mesh=${encodeURIComponent(name)}&quality=preview`,
            this.worldMeshBuffers,
            "world",
          );
        }
        this.fitView();
      }
      this.requestRender();
    }

    setWorldSceneTransform(pos, rpyDeg) {
      this.envPos = [
        Number.isFinite(pos?.[0]) ? pos[0] : 0,
        Number.isFinite(pos?.[1]) ? pos[1] : 0,
        Number.isFinite(pos?.[2]) ? pos[2] : 0,
      ];
      this.envRpyDeg = [
        Number.isFinite(rpyDeg?.[0]) ? rpyDeg[0] : 0,
        Number.isFinite(rpyDeg?.[1]) ? rpyDeg[1] : 0,
        Number.isFinite(rpyDeg?.[2]) ? rpyDeg[2] : 0,
      ];
      this.requestRender();
    }

    async _loadMeshes(names, urlBuilder, targetMap, kind) {
      const token = kind === "robot" ? ++this.robotLoadToken : ++this.worldLoadToken;
      const isCurrent = () => token === (kind === "robot" ? this.robotLoadToken : this.worldLoadToken);
      const total = names.length;
      if (!total) return;
      let done = 0;
      this.callbacks.onProgress?.(0, total);
      const queue = [...names];
      const concurrency = 6;
      const worker = async () => {
        while (queue.length && isCurrent()) {
          const name = queue.shift();
          try {
            const resp = await fetch(urlBuilder(name));
            if (!resp.ok || !isCurrent()) continue;
            const buf = await resp.arrayBuffer();
            if (!isCurrent() || buf.byteLength < 12) continue;
            const dv = new DataView(buf);
            const nVerts = dv.getUint32(4, true);
            if (nVerts === 0) continue;
            const posOff = 12;
            const normOff = posOff + nVerts * 12;
            const pos = new Float32Array(buf, posOff, nVerts * 3);
            const norm = new Float32Array(buf, normOff, nVerts * 3);
            targetMap.set(name, this._uploadGeom({ pos, norm }));
            this.requestRender();
          } catch (_) {
            // Skip failed mesh cleanly
          } finally {
            done++;
            if (isCurrent()) this.callbacks.onProgress?.(done, total);
          }
        }
      };
      await Promise.all(Array.from({ length: Math.min(concurrency, total) }, worker));
      if (isCurrent()) this.callbacks.onProgress?.(total, total);
    }

    _robotBodyWorldPose(bp) {
      if (!bp) return null;
      const ov = this.robotPoseOverride;
      if (!ov) return bp;
      const pivot = ov.pivot || [0, 0, 0];
      const dPos = ov.deltaPos || [0, 0, 0];
      const qYaw = ov.deltaYawQuat || [1, 0, 0, 0];
      const rel = V3.sub(bp.pos, pivot);
      const pos = V3.add(V3.add(pivot, dPos), V3.rotQuat(qYaw, rel));
      const quat = quatMul(qYaw, bp.quat);
      return { pos, quat };
    }

    _robotAnchorPose() {
      if (!this.robotScene?.pose) return null;
      const bodySite = this.robotScene.bodySite;
      if (bodySite && this.robotScene.pose.sites?.[bodySite]) {
        return this._robotBodyWorldPose(this.robotScene.pose.sites[bodySite]);
      }
      const firstBody = this.robotScene.bodies?.find((b) => b.name !== "world");
      if (firstBody && this.robotScene.pose.bodies?.[firstBody.name]) {
        return this._robotBodyWorldPose(this.robotScene.pose.bodies[firstBody.name]);
      }
      return { pos: [0, 0, 0], quat: [1, 0, 0, 0] };
    }

    fitView() {
      const pts = [];
      if (this.robotScene?.pose?.bodies) {
        for (const [name, bp] of Object.entries(this.robotScene.pose.bodies)) {
          if (name === "world") continue;
          const wp = this._robotBodyWorldPose(bp);
          if (wp?.pos) pts.push(wp.pos);
        }
      }
      if (this.worldScene) {
        const envQ = quatFromZyxDeg(this.envRpyDeg);
        pts.push(this.envPos);
        for (const body of this.worldScene.bodies || []) {
          const bPos = V3.add(this.envPos, V3.rotQuat(envQ, body.scenePos || [0, 0, 0]));
          const bQuat = quatMul(envQ, body.sceneQuat || [1, 0, 0, 0]);
          pts.push(bPos);
          for (const g of body.geoms || []) {
            const gPos = V3.add(bPos, V3.rotQuat(bQuat, g.pos || [0, 0, 0]));
            const pad = g.size?.length ? Math.max(...g.size.slice(0, 3)) : 0.15;
            pts.push([gPos[0] - pad, gPos[1] - pad, gPos[2] - pad]);
            pts.push([gPos[0] + pad, gPos[1] + pad, gPos[2] + pad]);
          }
        }
      }
      if (!pts.length) {
        this.target = [0.5, 0, 0.4];
        this.distance = 2.6;
        this.requestRender();
        return;
      }
      let min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
      for (const p of pts) {
        for (let k = 0; k < 3; k++) {
          min[k] = Math.min(min[k], p[k]);
          max[k] = Math.max(max[k], p[k]);
        }
      }
      this.target = [(min[0] + max[0]) / 2, (min[1] + max[1]) / 2, (min[2] + max[2]) / 2];
      const span = Math.max(0.5, V3.len(V3.sub(max, min)));
      this.distance = Math.max(1.2, span * 1.45);
      this.requestRender();
    }

    setViewPreset(name) {
      if (name === "iso") { this.yaw = -2.25; this.pitch = 0.48; }
      else if (name === "top") { this.yaw = -Math.PI / 2; this.pitch = 1.51; }
      else if (name === "side") { this.yaw = -Math.PI / 2; this.pitch = 0.04; }
      else if (name === "front") { this.yaw = Math.PI; this.pitch = 0.04; }
      else if (name === "fit") { this.yaw = -2.25; this.pitch = 0.48; this.fitView(); return; }
      this.requestRender();
    }

    requestRender() {
      if (this.rafPending) return;
      this.rafPending = true;
      requestAnimationFrame(() => {
        this.rafPending = false;
        this.render();
      });
    }

    _project(world) {
      if (!this.lastVP) return null;
      const v = mat4MulVec4(this.lastVP, [world[0], world[1], world[2], 1]);
      if (v[3] <= 1e-4) return null;
      const nx = v[0] / v[3], ny = v[1] / v[3], nz = v[2] / v[3];
      if (nz < -1 || nz > 1) return null;
      return {
        x: (nx * 0.5 + 0.5) * this.width,
        y: (0.5 - ny * 0.5) * this.height,
        z: nz,
      };
    }

    _drawArrow(ctx, p0, p1, color, width = 2, headLen = 7, dashed = false) {
      const s0 = this._project(p0);
      const s1 = this._project(p1);
      if (!s0 || !s1) return null;
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(s0.x, s0.y);
      ctx.lineTo(s1.x, s1.y);
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      if (dashed) ctx.setLineDash([5, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
      if (headLen > 0 && Math.hypot(s1.x - s0.x, s1.y - s0.y) > 4) {
        const ang = Math.atan2(s1.y - s0.y, s1.x - s0.x);
        ctx.beginPath();
        ctx.moveTo(s1.x, s1.y);
        ctx.lineTo(s1.x - headLen * Math.cos(ang - 0.38), s1.y - headLen * Math.sin(ang - 0.38));
        ctx.lineTo(s1.x - headLen * Math.cos(ang + 0.38), s1.y - headLen * Math.sin(ang + 0.38));
        ctx.closePath();
        ctx.fillStyle = color;
        ctx.fill();
      }
      ctx.restore();
      return { s0, s1 };
    }

    _drawTriad(ctx, origin, quat, len, label, opts = {}) {
      const axes = [
        ["X", [1, 0, 0], "#dc2626"],
        ["Y", [0, 1, 0], "#16a34a"],
        ["Z", [0, 0, 1], "#2563eb"],
      ];
      const w = opts.width ?? 2.2;
      const head = opts.head ?? 7;
      for (const [axisName, localDir, color] of axes) {
        const dir = quat ? V3.rotQuat(quat, localDir) : localDir;
        const end = V3.add(origin, V3.scale(dir, len));
        const drawn = this._drawArrow(ctx, origin, end, color, w, head);
        if (drawn && opts.axisLabels) {
          ctx.font = "700 10.5px ui-monospace, monospace";
          ctx.fillStyle = color;
          ctx.fillText(opts.axisLabels[axisName] ?? axisName, drawn.s1.x + 3, drawn.s1.y - 3);
        }
      }
      const pc = this._project(origin);
      if (pc) {
        ctx.beginPath();
        ctx.arc(pc.x, pc.y, opts.dotRadius ?? 4, 0, Math.PI * 2);
        ctx.fillStyle = opts.dotFill ?? "#13473f";
        ctx.fill();
        ctx.lineWidth = 1.4;
        ctx.strokeStyle = "#fff";
        ctx.stroke();
        if (label) {
          ctx.font = "700 11px ui-monospace, monospace";
          const tw = ctx.measureText(label).width;
          const bx = pc.x + 7;
          const by = pc.y + (opts.labelDy ?? 4);
          ctx.fillStyle = opts.labelBg ?? "rgba(255,255,255,0.92)";
          ctx.fillRect(bx, by, tw + 10, 18);
          ctx.strokeStyle = opts.labelBorder ?? "rgba(19, 71, 63, 0.3)";
          ctx.lineWidth = 1;
          ctx.strokeRect(bx, by, tw + 10, 18);
          ctx.fillStyle = opts.labelColor ?? "#12322f";
          ctx.fillText(label, bx + 5, by + 13);
        }
      }
    }

    _drawGeoms(bodyMat, geoms, meshMap, highlight = 0.0) {
      const gl = this.gl;
      for (const geom of geoms || []) {
        let buf = null;
        let scale = [1, 1, 1];
        if (geom.type === "mesh") {
          buf = meshMap.get(geom.meshName);
          scale = geom.scale || [1, 1, 1];
        } else if (geom.type === "box" && geom.size?.length >= 3) {
          buf = this.primitives.box;
          scale = geom.size.slice(0, 3);
        } else if (geom.type === "sphere" && geom.size?.length >= 1) {
          buf = this.primitives.sphere;
          scale = [geom.size[0], geom.size[0], geom.size[0]];
        } else if ((geom.type === "cylinder" || geom.type === "capsule") && geom.size?.length >= 2) {
          buf = this.primitives.cylinder;
          scale = [geom.size[0], geom.size[0], geom.size[1]];
        }
        if (!buf) continue;
        const modelMat = mat4Mul(bodyMat, mat4TRS(geom.pos || [0, 0, 0], geom.quat || [1, 0, 0, 0], scale));
        gl.uniformMatrix4fv(this.meshLoc.uModel, false, modelMat);
        const rgba = geom.rgba || [0.68, 0.72, 0.74, 1.0];
        gl.uniform4f(this.meshLoc.uColor, rgba[0], rgba[1], rgba[2], rgba[3] ?? 1.0);
        gl.uniform1f(this.meshLoc.uHighlight, highlight);
        gl.bindBuffer(gl.ARRAY_BUFFER, buf.posBuf);
        gl.vertexAttribPointer(this.meshLoc.aPos, 3, gl.FLOAT, false, 0, 0);
        gl.bindBuffer(gl.ARRAY_BUFFER, buf.normBuf);
        gl.vertexAttribPointer(this.meshLoc.aNorm, 3, gl.FLOAT, false, 0, 0);
        gl.drawArrays(gl.TRIANGLES, 0, buf.count);
      }
    }

    render() {
      const eye = this._eyePos();
      const aspect = this.width / Math.max(1, this.height);
      const proj = mat4Perspective((42 * Math.PI) / 180, aspect, 0.02, 80.0);
      const view = mat4LookAt(eye, this.target, [0, 0, 1]);
      this.lastVP = mat4Mul(proj, view);

      if (this.gl) this._renderGL(this.lastVP);
      this._renderOverlay();
    }

    _renderGL(vp) {
      const gl = this.gl;
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

      if (this.showGrid) {
        gl.useProgram(this.lineProg);
        gl.uniformMatrix4fv(this.lineLoc.uVP, false, vp);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.gridPosBuf);
        gl.enableVertexAttribArray(this.lineLoc.aPos);
        gl.vertexAttribPointer(this.lineLoc.aPos, 3, gl.FLOAT, false, 0, 0);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.gridColBuf);
        gl.enableVertexAttribArray(this.lineLoc.aColor);
        gl.vertexAttribPointer(this.lineLoc.aColor, 3, gl.FLOAT, false, 0, 0);
        gl.drawArrays(gl.LINES, 0, this.gridCount);
      }

      gl.useProgram(this.meshProg);
      gl.uniformMatrix4fv(this.meshLoc.uMVP, false, vp);
      gl.enableVertexAttribArray(this.meshLoc.aPos);
      gl.enableVertexAttribArray(this.meshLoc.aNorm);

      // 1) Startup robot model at its actual initial pose
      if (this.robotScene?.pose?.bodies) {
        for (const body of this.robotScene.bodies || []) {
          if (body.name === "world") continue;
          const bp = this._robotBodyWorldPose(this.robotScene.pose.bodies[body.name]);
          if (!bp) continue;
          this._drawGeoms(quatToMat4(bp.quat, bp.pos), body.geoms, this.robotMeshBuffers, 0.0);
        }
      }

      // 2) Selected external world scene at (envPos, envRpyDeg)
      if (this.worldScene) {
        const envQ = quatFromZyxDeg(this.envRpyDeg);
        for (const body of this.worldScene.bodies || []) {
          const wPos = V3.add(this.envPos, V3.rotQuat(envQ, body.scenePos || [0, 0, 0]));
          const wQuat = quatMul(envQ, body.sceneQuat || [1, 0, 0, 0]);
          this._drawGeoms(quatToMat4(wQuat, wPos), body.geoms, this.worldMeshBuffers, 0.0);
        }
      }
    }

    _renderOverlay() {
      const ctx = this.ctx2d;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.clearRect(0, 0, this.width, this.height);

      const fmtP = (p) => `(${p[0].toFixed(2)}, ${p[1].toFixed(2)}, ${p[2].toFixed(2)})m`;
      const robotAnchor = this._robotAnchorPose();

      if (this.showAxes) {
        // World origin axes
        this._drawTriad(ctx, [0, 0, 0.002], null, 0.42, "world (0,0,0)", {
          width: 2.4,
          head: 8,
          dotRadius: 3.8,
          dotFill: "#111827",
          axisLabels: { X: "+X东", Y: "+Y北", Z: "+Z上" },
          labelDy: 8,
        });

        // Robot body pose triad
        if (robotAnchor) {
          const rLabel = `机型 ${this.robotLabel || ""} ${fmtP(robotAnchor.pos)}`.trim();
          this._drawTriad(ctx, robotAnchor.pos, robotAnchor.quat, 0.30, rLabel, {
            width: 2.3,
            head: 7.5,
            dotRadius: 4.5,
            dotFill: "#0284c7",
            labelBg: "rgba(224, 242, 254, 0.94)",
            labelBorder: "rgba(2, 132, 199, 0.45)",
            labelColor: "#075985",
            labelDy: -26,
          });
        }

        // World scene origin + scene sites
        if (this.worldScene) {
          const envQ = quatFromZyxDeg(this.envRpyDeg);
          const sLabel = `场景 ${this.worldSceneLabel || ""} ${fmtP(this.envPos)}`.trim();
          this._drawTriad(ctx, this.envPos, envQ, 0.34, sLabel, {
            width: 2.4,
            head: 8,
            dotRadius: 4.8,
            dotFill: "#d97706",
            labelBg: "rgba(254, 243, 199, 0.95)",
            labelBorder: "rgba(217, 119, 6, 0.5)",
            labelColor: "#92400e",
            labelDy: -26,
          });

          for (const site of this.worldScene.sites || []) {
            const sp = V3.add(this.envPos, V3.rotQuat(envQ, site.scenePos || [0, 0, 0]));
            const sq = quatMul(envQ, site.sceneQuat || [1, 0, 0, 0]);
            const distToOrigin = V3.len(V3.sub(sp, this.envPos));
            if (distToOrigin > 0.03) {
              this._drawTriad(ctx, sp, sq, 0.18, `site: ${site.name}`, {
                width: 1.8,
                head: 6,
                dotRadius: 3.5,
                dotFill: "#0f766e",
                labelDy: 8,
              });
            }
          }
        }
      }

      // Dashed relative distance vector from robot to scene origin
      if (this.showDistance && this.worldScene && robotAnchor) {
        const p0 = robotAnchor.pos;
        const p1 = this.envPos;
        const dVec = V3.sub(p1, p0);
        const dist = V3.len(dVec);
        const s0 = this._project(p0);
        const s1 = this._project(p1);
        if (s0 && s1 && dist > 0.01) {
          ctx.save();
          ctx.beginPath();
          ctx.moveTo(s0.x, s0.y);
          ctx.lineTo(s1.x, s1.y);
          ctx.strokeStyle = "#086e60";
          ctx.lineWidth = 2.0;
          ctx.setLineDash([6, 4]);
          ctx.stroke();
          ctx.setLineDash([]);
          const mid = this._project(V3.scale(V3.add(p0, p1), 0.5));
          if (mid) {
            const sign = (v) => (v >= 0 ? "+" : "") + v.toFixed(2);
            const txt = `距 ${dist.toFixed(2)}m · Δ(${sign(dVec[0])}, ${sign(dVec[1])}, ${sign(dVec[2])})m`;
            ctx.font = "700 11px ui-monospace, monospace";
            const tw = ctx.measureText(txt).width;
            ctx.fillStyle = "rgba(8, 110, 96, 0.92)";
            ctx.fillRect(mid.x - tw / 2 - 6, mid.y - 11, tw + 12, 20);
            ctx.fillStyle = "#fff";
            ctx.fillText(txt, mid.x - tw / 2, mid.y + 3);
          }
          ctx.restore();
        }
      }
    }
  }

  window.JointViewer = JointViewer;
  window.ScenePlacementViewer = ScenePlacementViewer;
})();
