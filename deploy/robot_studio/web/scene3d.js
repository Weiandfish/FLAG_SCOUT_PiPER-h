/* SCOUT MINI + PiPER-H. Local Three r147 and OrbitControls, no asset loader. */
(function (window) {
  'use strict';

  const PI = Math.PI, TAU = 2 * PI, DEG = PI / 180;
  const HALF_TRACK = 0.235, HALF_AXLE = 0.16, RADIUS = 0.105;
  const HOME = [0, 0, 0, 0, 0, 0];
  const SIDES = [-1, 1];
  const finite = Number.isFinite;
  const number = (x, fallback = 0) => finite(x) ? x : fallback;
  const vector = (a, n) => Array.isArray(a) && a.length === n && a.every(finite);
  const point = a => vector(a, 3);

  // Robot (+X forward, +Y left, +Z up) -> scene (+X forward, +Y up, +Z right).
  function robotMM(out, xyz) {
    return out.set(xyz[0] / 1000, xyz[2] / 1000, -xyz[1] / 1000);
  }

  function unavailable(container) {
    const hint = document.createElement('div');
    hint.setAttribute('role', 'status');
    hint.style.cssText = 'display:grid;place-items:center;height:100%;padding:1rem;box-sizing:border-box;color:#aeb6c2;background:#0f1217;font:14px system-ui';
    hint.textContent = '3D 视图不可用，请检查 WebGL 和本地 Three.js 资源。';
    container.appendChild(hint);
    return { isWebGL: false, update() {}, resize() {}, setCameraPreset() {}, dispose() { hint.remove(); } };
  }

  window.createAgilex3DScene = function createAgilex3DScene(container) {
    const T = window.THREE;
    if (!T || !T.OrbitControls) return unavailable(container);
    const canvas = document.createElement('canvas');
    let renderer;
    try {
      renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: false });
    } catch (error) {
      return unavailable(container);
    }
    canvas.style.cssText = 'display:block;width:100%;height:100%;touch-action:none';
    canvas.setAttribute('aria-label', 'SCOUT MINI 与 PiPER-H 三维视图');
    container.appendChild(canvas);
    renderer.outputEncoding = T.sRGBEncoding;
    renderer.toneMapping = T.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.06;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = T.PCFSoftShadowMap;
    renderer.setClearColor(0x0f1217);

    const scene = new T.Scene();
    const camera = new T.PerspectiveCamera(34, 1, 0.012, 100);
    const controls = new T.OrbitControls(camera, canvas);
    controls.minDistance = 0.25;
    controls.maxDistance = 24;
    controls.maxPolarAngle = PI * 0.493;
    const V = T.Vector3, Q = T.Quaternion;
    const X = new V(1, 0, 0), Y = new V(0, 1, 0), Z = new V(0, 0, 1);
    const color = hex => new T.Color(hex).convertSRGBToLinear();
    const paint = (hex, roughness = 0.46, metalness = 0.24) =>
      new T.MeshStandardMaterial({ color: color(hex), roughness, metalness });
    const solid = hex => new T.MeshBasicMaterial({ color: color(hex), toneMapped: false });
    const shell = paint(0xdde2e8, 0.35, 0.08), alloy = paint(0xaeb6c2, 0.32, 0.72);
    const black = paint(0x1a1d23), tube = paint(0x1c2026, 0.4, 0.46);
    const gun = paint(0x6c7480, 0.32, 0.65), slate = paint(0x343a44, 0.38, 0.48);
    const rubber = paint(0x191c22, 0.86, 0), tread = paint(0x22252b, 0.78, 0);
    const trim = paint(0xc23b3b, 0.42), hub = paint(0xb83232, 0.53, 0.22);
    const steel = paint(0xc5ccd4, 0.26, 0.82), lens = solid(0xe0f5ff);
    const tail = solid(0xf45049), signal = solid(0x79d9e4);
    const phantom = new T.MeshBasicMaterial({
      color: color(0x61e6ef), opacity: 0.22, transparent: true, depthWrite: false,
      toneMapped: false, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1
    });

    function put(parent, object, x = 0, y = 0, z = 0) {
      object.position.set(x, y, z);
      parent.add(object);
      return object;
    }
    const group = (parent, ...p) => put(parent, new T.Group(), ...p);
    const vehicle = group(scene);
    const mount = group(vehicle, 0.16, 0.29, 0);
    const cube = new T.BoxGeometry();
    const round = new T.CylinderGeometry(1, 1, 1, 40);
    const bolt = new T.CylinderGeometry(1, 1, 1, 6);

    function mesh(parent, geo, mat, ...p) {
      const m = put(parent, new T.Mesh(geo, mat), ...p);
      m.castShadow = m.receiveShadow = !!mat.isMeshStandardMaterial;
      return m;
    }
    function box(parent, mat, w, h, d, ...p) {
      const m = mesh(parent, cube, mat, ...p);
      m.scale.set(w, h, d);
      return m;
    }
    function cylinder(parent, mat, r, h, x, y, z, axis = Y, geo = round) {
      const m = mesh(parent, geo, mat, x, y, z);
      m.scale.set(r, h, r);
      m.quaternion.setFromUnitVectors(Y, axis);
      return m;
    }
    function rod(parent, mat, r, a, b) {
      const direction = b.clone().sub(a);
      const center = a.clone().lerp(b, 0.5);
      return cylinder(parent, mat, r, direction.length(), center.x, center.y, center.z, direction.normalize());
    }
    function pipe(parent, mat, r, points, steps) {
      const curve = new T.CatmullRomCurve3(points);
      return mesh(parent, new T.TubeGeometry(curve, steps, r, 8, false), mat);
    }
    function path(points, Path) {
      const p = new Path();
      points.forEach(([x, y], i) => i ? p.lineTo(x, y) : p.moveTo(x, y));
      p.closePath();
      return p;
    }
    // Profile in XY, extruded about Z. Bevels catch the two studio strip lights.
    function profile(parent, mat, outline, depth, bevel, holes = []) {
      const shape = path(outline, T.Shape);
      shape.holes = holes.map(h => path(h, T.Path));
      const geo = new T.ExtrudeGeometry(shape, {
        depth: depth - 2 * bevel, bevelEnabled: !!bevel, bevelThickness: bevel,
        bevelSize: bevel, bevelSegments: 3
      });
      geo.translate(0, 0, bevel - depth / 2);
      return mesh(parent, geo, mat);
    }
    function panel(parent, mat, w, h, d, b, x, y, z) {
      const a = w / 2 - b, c = h / 2 - b;
      const m = profile(parent, mat, [[-a,-c],[a,-c],[a,c],[-a,c]], d, b);
      m.position.set(x, y, z);
      return m;
    }
    // Repeated details share one draw call per rigid part.
    function instances(parent, geometry, material, count, place) {
      const batch = put(parent, new T.InstancedMesh(geometry, material, count));
      const temp = new T.Object3D();
      for (let i = 0; i < count; ++i) {
        place(temp, i);
        temp.updateMatrix();
        batch.setMatrixAt(i, temp.matrix);
      }
      batch.castShadow = batch.receiveShadow = true;
    }

    function chassis() {
      panel(vehicle, black, 0.51, 0.098, 0.282, 0.014, 0, 0.119, 0);
      const armor = [[-0.278,0.137],[-0.255,0.097],[0.246,0.097],[0.275,0.127],
        [0.251,0.175],[0.206,0.192],[-0.221,0.192],[-0.264,0.177]];
      profile(vehicle, shell, armor, 0.336, 0.009);
      panel(vehicle, slate, 0.426, 0.009, 0.282, 0.003, 0, 0.203, 0);
      const nose = group(vehicle, 0.272, 0.151, 0);
      nose.rotation.z = Math.atan(0.5);
      panel(nose, black, 0.012, 0.054, 0.296, 0.003, 0, 0, 0);
      box(nose, trim, 0.003, 0.003, 0.28, 0.006, -0.017, 0);
      for (const s of SIDES) {
        box(nose, lens, 0.003, 0.008, 0.046, 0.006, 0.008, 0.111*s);
        box(vehicle, tail, 0.005, 0.012, 0.046, -0.284, 0.149, 0.11*s);
        rod(vehicle, tube, 0.008, new V(0.245,0.103,0.106*s), new V(0.298,0.114,0.106*s));
        panel(vehicle, slate, 0.176, 0.034, 0.006, 0.002, 0, 0.149, 0.168*s);
        box(vehicle, trim, 0.154, 0.003, 0.002, 0, 0.139, 0.172*s);
      }
      pipe(vehicle, tube, 0.009, [
        [0.244,0.132,-0.17],[0.285,0.118,-0.16],[0.297,0.114,-0.138],
        [0.297,0.114,0.138],[0.285,0.118,0.16],[0.244,0.132,0.17]
      ].map(p => new V(...p)), 40);
      instances(nose, cube, slate, 15, (m, i) => {
        m.position.set(0.007, 0.002, (i-7)*0.01);
        m.scale.set(0.002, 0.022, 0.004);
        m.rotation.x = 0.25;
      });

      panel(vehicle, black, 0.324, 0.064, 0.205, 0.006, -0.018, 0.24, 0);
      panel(vehicle, slate, 0.105, 0.052, 0.218, 0.004, 0.129, 0.235, 0);
      box(vehicle, signal, 0.002, 0.005, 0.043, 0.182, 0.244, 0);
      for (const s of SIDES) {
        const windows = [];
        for (let i = 0; i < 4; ++i) {
          const x = -0.206 + 0.103*i;
          windows.push([[x,0.218],[x+0.076,0.218],[x+0.092,0.27],[x+0.016,0.27]]);
        }
        const bracket = profile(vehicle, alloy, [[-0.23,0.207],[0.222,0.207],
          [0.238,0.28],[-0.213,0.28]], 0.009, 0.0015, windows);
        bracket.position.z = s * 0.129;
        instances(vehicle, cube, gun, 14, (m, i) => {
          m.scale.set(0.004, 0.035, 0.003);
          m.position.set(-0.155+i*0.009, 0.24, s*0.103);
        });
      }
      const slots = [];
      for (const s of SIDES) {
        for (const x of [-0.18, -0.055]) {
          const y = s*0.062;
          slots.push([[x-0.006,y],[x,y-0.007],[x+0.086,y-0.007],
            [x+0.092,y],[x+0.086,y+0.007],[x,y+0.007]]);
        }
      }
      const plate = profile(vehicle, alloy, [[-0.232,-0.129],[-0.215,-0.146],[0.22,-0.146],
        [0.238,-0.128],[0.238,0.128],[0.22,0.146],[-0.215,0.146],[-0.232,0.129]], 0.01, 0.002, slots);
      plate.rotation.x = -PI / 2;
      plate.position.y = 0.285;
      instances(vehicle, bolt, tube, 24, (m, i) => {
        m.position.set(-0.204+(i%6)*0.081, 0.2902, [-0.126,-0.094,0.094,0.126][Math.floor(i/6)]);
        m.scale.set(0.0038, 0.001, 0.0038);
      });
    }

    function suspension(f, s) {
      const frame = group(vehicle, HALF_AXLE*f, RADIUS, 0);
      for (const h of [-0.045, -0.01]) {
        for (const sign of SIDES) {
          rod(frame, slate, 0.006, new V(0.05*sign,h,0.116*s), new V(0,h+0.009,0.2*s));
        }
      }
      cylinder(frame, black, 0.029, 0.046, 0, 0, 0.188*s, Z);
      const a = new V(-0.047*f,-0.041,0.184*s), b = new V(-0.113*f,0.069,0.177*s);
      rod(frame, steel, 0.005, a, b);
      rod(frame, tube, 0.008, a, new V(0, -0.036, 0.2*s));
      cylinder(frame, tube, 0.012, 0.026, b.x, b.y, 0.171*s, Z);
      const shock = group(frame, a.x, a.y, a.z);
      const axis = b.clone().sub(a);
      shock.quaternion.setFromUnitVectors(Y, axis.clone().normalize());
      const helix = [];
      for (let i = 0; i <= 84; i++) {
        const t = i/84;
        helix.push(new V(0.012*Math.cos(7*TAU*t), 0.009+(axis.length()-0.018)*t, 0.012*Math.sin(7*TAU*t)));
      }
      pipe(shock, trim, 0.0022, helix, 112);
    }

    function lathe(points) {
      return new T.LatheGeometry(points.map(p => new T.Vector2(...p)), 48);
    }
    const tire = lathe([[0.059,-0.046],[0.072,-0.05],[0.09,-0.048],[0.099,-0.035],
      [0.099,0.035],[0.09,0.048],[0.072,0.05],[0.059,0.046],[0.059,-0.046]]);
    const roller = lathe([[0,-0.041],[0.009,-0.041],[0.012,-0.034],[0.016,-0.018],
      [0.017,0],[0.016,0.018],[0.012,0.034],[0.009,0.041],[0,0.041]]);
    const bead = new T.TorusGeometry(0.063, 0.003, 8, 48);
    const wheels = [];
    function addWheel(f, s) {
      suspension(f, s);
      const spin = group(vehicle, HALF_AXLE*f, RADIUS, HALF_TRACK*s);
      const standard = group(spin), mecanum = group(spin);
      mesh(standard, tire, rubber).rotation.x = PI / 2;
      mesh(standard, bead, tread, 0, 0, s*0.048);
      instances(standard, cube, tread, 96, (m, i) => {
        const row = (i%3)-1, angle = (Math.floor(i/3)+Math.abs(row)*0.38)*TAU/32;
        m.position.set(-0.1*Math.sin(angle), 0.1*Math.cos(angle), row*0.03);
        m.rotation.set(0, row*0.34, angle, 'ZYX');
        m.scale.set(0.013, 0.009, 0.029);
      });
      cylinder(mecanum, tube, 0.072, 0.063, 0, 0, 0, Z);
      for (const sign of SIDES) {
        cylinder(mecanum, hub, 0.075, 0.005, 0, 0, sign*0.033, Z);
      }
      instances(mecanum, roller, rubber, 12, (m, i) => {
        const angle = i*TAU/12;
        m.position.set(-0.088*Math.sin(angle), 0.088*Math.cos(angle), 0);
        m.rotation.set(f*s*PI/4, 0, angle-PI/2, 'ZXY');
      });
      // Shared recessed hub, spokes, machined lip and six fasteners.
      cylinder(spin, hub, 0.061, 0.083, 0, 0, 0, Z);
      cylinder(spin, black, 0.051, 0.004, 0, 0, s*0.042, Z);
      instances(spin, cube, hub, 6, (m, i) => {
        const angle = i*TAU/6;
        m.rotation.z = angle+0.13;
        m.position.set(-0.036*Math.sin(angle), 0.036*Math.cos(angle), s*0.046);
        m.scale.set(0.015, 0.035, 0.009);
      });
      cylinder(spin, hub, 0.025, 0.011, 0, 0, 0.048*s, Z);
      cylinder(spin, tube, 0.012, 0.003, 0, 0, 0.054*s, Z, bolt);
      instances(spin, bolt, steel, 6, (m, i) => {
        const angle = i*TAU/6;
        m.position.set(0.019*Math.cos(angle), 0.019*Math.sin(angle), s*0.054);
        m.rotation.x = PI/2;
        m.scale.set(0.0026, 0.003, 0.0026);
      });
      wheels.push({ spin, standard, mecanum, f, s, rate: 0 });
    }
    chassis();
    for (const f of SIDES) for (const s of SIDES) addWheel(f, s);

    // Modified DH from robot_studio/kinematics.py: Tx(a) Rx(alpha) Rz(q+offset) Tz(d).
    // Keep all seven origins. Shoulder and wrist pairs coincide but their axes differ.
    const dh = [[0,0,0,123],[0,-90,-172,0],[285,0,-103,0],[-22,90,0,250],
      [0,-90,0,0],[0,90,0,91]].map(([a, alpha, offset, d]) => ({
        a: a/1000, twist: new Q().setFromAxisAngle(X, alpha*DEG), offset, d: d/1000
      }));
    const robotBasis = new Q().setFromAxisAngle(X, -PI/2);
    const delta = new V(), direction = new V(), turn = new Q(), euler = new T.Euler();
    function motor(parent, radius, length, ghost) {
      cylinder(parent, ghost ? phantom : black, radius, length, 0, 0, 0, Z);
      if (ghost) return;
      for (const s of SIDES) {
        const z = s*length/2;
        cylinder(parent, slate, radius*0.96, 0.003, 0, 0, z, Z);
        cylinder(parent, trim, radius*0.91, 0.002, 0, 0, z+s*0.002, Z);
        cylinder(parent, black, radius*0.865, 0.003, 0, 0, z+s*0.003, Z);
        cylinder(parent, tube, radius*0.61, 0.001, 0, 0, z+s*0.0045, Z);
        instances(parent, bolt, gun, 6, (m, i) => {
          const a = i*TAU/6;
          m.rotation.x = PI/2;
          m.position.set(radius*0.74*Math.cos(a), radius*0.74*Math.sin(a), z+s*0.005);
          m.scale.set(0.0017, 0.0015, 0.0017);
        });
      }
    }
    function link(parent, length, width, depth, ghost) {
      const h = width/2;
      profile(parent, ghost ? phantom : gun, [[0,-h],[length*0.76,-h*0.82],
        [length,-h*0.72],[length,h*0.72],[length*0.38,h],[0,h]], depth, 0.004);
      if (ghost) return;
      for (const s of SIDES) {
        const face = profile(parent, slate, [[0.032,-h*0.63],[length-0.041,-h*0.5],
          [length-0.029,h*0.21],[length-0.051,h*0.59],[0.048,h*0.72],[0.032,h*0.34]], 0.004, 0.0015);
        face.position.z = s*depth/2;
        box(parent, alloy, length*0.41, 0.0014, 0.001, length*0.48, h*0.35, s*(depth/2+0.002));
      }
    }

    function buildArm(ghost) {
      const root = group(mount);
      const frames = Array.from({length: 7}, () => group(root));
      const [origin, shoulder, pitch, elbow, roll, wrist, tcp] = frames;
      origin.quaternion.copy(robotBasis);
      const dark = ghost ? phantom : black;
      if (!ghost) {
        cylinder(origin, tube, 0.063, 0.009, 0, 0, 0.0045, Z);
        cylinder(origin, black, 0.051, 0.046, 0, 0, 0.029, Z);
        cylinder(origin, trim, 0.0512, 0.0016, 0, 0, 0.049, Z);
        instances(origin, bolt, steel, 8, (m, i) => {
          m.position.set(0.057*Math.cos(i*PI/4), 0.057*Math.sin(i*PI/4), 0.009);
          m.scale.set(0.0028, 0.003, 0.0028);
          m.rotation.x = PI/2;
        });
      }
      cylinder(shoulder, dark, 0.046, 0.053, 0, 0, -0.042, Z);
      panel(shoulder, ghost ? phantom : slate, 0.068, 0.064, 0.066, 0.009, 0, 0, -0.024);
      motor(pitch, 0.046, 0.108, ghost);
      motor(elbow, 0.041, 0.099, ghost);
      const upper = group(root), fore = group(root);
      link(group(upper, 0, 0, -0.027), 0.285, 0.052, 0.042, ghost);
      link(group(fore, 0, 0, 0.018), Math.hypot(0.022, 0.25), 0.042, 0.036, ghost);
      cylinder(roll, dark, 0.032, 0.078, 0, 0, -0.071, Z);
      if (!ghost) {
        cylinder(roll, gun, 0.0325, 0.009, 0, 0, -0.108, Z);
        cylinder(roll, trim, 0.0323, 0.0015, 0, 0, -0.04, Z);
      }
      motor(wrist, 0.031, 0.069, ghost);
      cylinder(tcp, dark, 0.028, 0.022, 0, 0, -0.059, Z);
      if (!ghost) {
        cylinder(tcp, trim, 0.0282, 0.0015, 0, 0, -0.05, Z);
        cylinder(tcp, gun, 0.027, 0.004, 0, 0, -0.047, Z);
      }
      panel(tcp, dark, 0.041, 0.111, 0.016, 0.004, 0, 0, -0.039);
      const jaws = SIDES.map(s => {
        const jaw = group(tcp);
        panel(jaw, dark, 0.026, 0.009, 0.039, 0.002, 0, s*0.0065, -0.015);
        box(jaw, ghost ? phantom : rubber, 0.023, 0.0025, 0.022, 0, s*0.00125, -0.007);
        return jaw;
      });
      if (!ghost) {
        [0xf76160,0x6ee793,0x549cff].forEach((hex, i) => {
          const axis = [X,Y,Z][i], mat = solid(hex);
          const p = axis.clone().multiplyScalar(0.029);
          cylinder(tcp, mat, 0.0011, 0.058, p.x, p.y, p.z, axis);
          const tip = mesh(tcp, new T.ConeGeometry(0.0032,0.009,12), mat);
          tip.position.copy(axis).multiplyScalar(0.061);
          tip.quaternion.setFromUnitVectors(Y, axis);
        });
      }
      function align(object, axis, from, to) {
        direction.copy(axis).applyQuaternion(object.quaternion);
        delta.subVectors(to.position, from.position);
        if (delta.lengthSq() > 1e-12) {
          object.quaternion.premultiply(turn.setFromUnitVectors(direction, delta.normalize()));
        }
      }
      function span(part, from, to, length) {
        part.position.copy(from.position);
        part.quaternion.copy(from.quaternion);
        align(part, X, from, to);
        part.scale.x = from.position.distanceTo(to.position)/length;
      }
      function pose(q, links, grip, rpy) {
        const measured = Array.isArray(links) && links.length === 7 && links.every(point);
        if (measured) robotMM(origin.position, links[0]);
        else origin.position.set(0, 0, 0);
        for (let i = 0; i < 6; ++i) {
          const prev = frames[i], next = frames[i+1], row = dh[i];
          next.quaternion.copy(prev.quaternion).multiply(row.twist)
            .multiply(turn.setFromAxisAngle(Z, ((q ? q[i] : 0)+row.offset)*DEG));
          if (measured) robotMM(next.position, links[i+1]);
          else next.position.copy(prev.position)
            .add(delta.set(row.a,0,0).applyQuaternion(prev.quaternion))
            .add(delta.set(0,0,row.d).applyQuaternion(next.quaternion));
        }
        if (measured && !q) {
          // Origins alone cannot encode tool roll. Prefer the SDK's ZYX orientation.
          direction.subVectors(elbow.position, pitch.position);
          turn.setFromAxisAngle(Y, Math.atan2(direction.z, -direction.x));
          shoulder.quaternion.premultiply(turn);
          pitch.quaternion.premultiply(turn);
          elbow.quaternion.premultiply(turn);
          align(roll, Z, elbow, roll);
          if (point(rpy)) {
            euler.set(rpy[0]*DEG, rpy[1]*DEG, rpy[2]*DEG, 'ZYX');
            tcp.quaternion.copy(robotBasis).multiply(turn.setFromEuler(euler));
          } else align(tcp, Z, wrist, tcp);
          wrist.quaternion.premultiply(turn.setFromUnitVectors(
            direction.copy(Z).applyQuaternion(wrist.quaternion),
            delta.copy(Y).applyQuaternion(tcp.quaternion)));
        }
        span(upper, pitch, elbow, 0.285);
        span(fore, elbow, roll, Math.hypot(0.022, 0.25));
        const gap = Math.min(100, Math.max(0, number(grip))) / 2000;
        jaws[0].position.y = -gap;
        jaws[1].position.y = gap;
      }
      return { root, frames, pose };
    }
    const actual = buildArm(false), target = buildArm(true);

    // The light rig follows translation only. Use local white cards as a reflection
    // source for brushed metal without an HDR file or a network request.
    const lights = group(scene);
    lights.add(new T.HemisphereLight(0xdceaff, 0x716960, 0.5));
    const key = put(lights, new T.DirectionalLight(0xfff5eb, 1.06), 1.5, 3, 1.8);
    const rim = put(lights, new T.DirectionalLight(0xbad7ff, 1.35), -2.6, 1.45, -0.94);
    lights.add(key.target, rim.target);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    Object.assign(key.shadow.camera, { left:-1.12, right:1.12, top:1.12, bottom:-1.12, near:0.1, far:7 });
    key.shadow.camera.updateProjectionMatrix();
    key.shadow.bias = -0.00022;
    key.shadow.normalBias = 0.002;
    function studioMap() {
      const studio = new T.Scene();
      const card = new T.PlaneGeometry(1, 1);
      const white = new T.MeshBasicMaterial({ color: new T.Color(2.2, 2.25, 2.4) });
      for (const [x,y,z,w,h] of [[0,4,0,5,3],[-4,1,0,1.6,5],[2,1,-3,4,1],[1,0,4,5,0.65]]) {
        const panel = mesh(studio, card, white, x, y, z);
        panel.scale.set(w, h, 1);
        panel.lookAt(0, 0, 0);
      }
      const pmrem = new T.PMREMGenerator(renderer);
      const map = pmrem.fromScene(studio, 0.025);
      pmrem.dispose();
      card.dispose();
      white.dispose();
      return map;
    }
    const environment = studioMap();
    scene.environment = environment.texture;

    // Analytic, pixel-width lines stay thin when zooming. The plane follows the
    // car while the phase of both grid levels stays fixed in the world.
    const ground = group(scene);
    const floor = new T.ShaderMaterial({
      extensions: { derivatives: true },
      uniforms: {
        phase: { value: new T.Vector2() }, heading: { value: new T.Vector2(1,0) },
        bg: { value: color(0x0f1217) }, fine: { value: color(0x181c23) }, major: { value: color(0x222732) }
      },
      vertexShader: `
        varying vec2 p;
        void main() {
          p = vec2(position.x, -position.y);
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.);
        }`,
      fragmentShader: `
        varying vec2 p;
        uniform vec2 phase, heading;
        uniform vec3 bg, fine, major;
        float grid(float stepSize) {
          vec2 cell = (p + phase) / stepSize;
          vec2 grad = max(fwidth(cell), vec2(0.00001));
          vec2 d = abs(fract(cell - 0.5) - 0.5) / grad;
          return (1. - smoothstep(0., 0.85, min(d.x, d.y))) *
                 (1. - smoothstep(0.08, 0.5, max(grad.x, grad.y)));
        }
        void main() {
          float r = length(p);
          vec3 c = mix(bg * (1. + 0.46 * exp(-r*r)), fine, grid(0.25));
          c = mix(c, major, grid(1.));
          c = mix(c, bg, smoothstep(1.8, 7., r));
          vec2 q = abs(mat2(heading.x, heading.y, -heading.y, heading.x) * p);
          vec2 body = q / vec2(0.31, 0.22);
          vec2 contact = (q - vec2(0.16, 0.235)) / vec2(0.065, 0.06);
          c *= 1. - 0.76*exp(-dot(body, body)) - 0.61*exp(-dot(contact, contact));
          gl_FragColor = vec4(c, 1.);
          #include <encodings_fragment>
        }`
    });
    mesh(ground, new T.PlaneGeometry(120,120), floor).rotation.x = -PI/2;
    const receiver = mesh(ground, new T.PlaneGeometry(4,4), new T.ShadowMaterial({ opacity:0.46 }), 0,0.0004,0);
    receiver.rotation.x = -PI/2;
    receiver.receiveShadow = true;

    const lineMat = (hex, opacity) => new T.LineBasicMaterial({
      color: color(hex), transparent: true, opacity, depthWrite: false, toneMapped: false
    });
    const trailCapacity = 120; // base_sdk._trail
    const history = new T.BufferAttribute(new Float32Array(3*trailCapacity), 3).setUsage(T.DynamicDrawUsage);
    const track = new T.BufferGeometry().setAttribute('position', history);
    const trail = put(scene, new T.Line(track, lineMat(0x49d8f8, 0.68)));
    trail.frustumCulled = false;
    function updateTrail(points) {
      let count = 0;
      if (Array.isArray(points)) {
        for (let i = Math.max(0, points.length-trailCapacity); i < points.length; ++i) {
          const p = points[i];
          if (p && finite(p[0]) && finite(p[1])) history.setXYZ(count++, p[0], 0.003, -p[1]);
        }
      }
      track.setDrawRange(0, count);
      trail.visible = count > 1;
      history.needsUpdate = true;
    }

    const orbit = group(vehicle);
    function ring(radius, dashed) {
      const points = [];
      for (let i = 0; i <= 256; ++i) {
        const a = i*TAU/256;
        points.push(new V(radius*Math.cos(a), 0, radius*Math.sin(a)));
      }
      const Line = dashed ? T.LineSegments : T.Line;
      return put(orbit, new Line(new T.BufferGeometry().setFromPoints(points), lineMat(0x5ad9eb, dashed ? 0.56 : 0.94)));
    }
    const circle = ring(1, true);
    ring(0.049, false);
    const cyan = solid(0x60deee);
    cylinder(orbit, cyan, 0.009, 0.002, 0, 0, 0);
    for (const s of SIDES) {
      box(orbit, cyan, 0.027, 0.002, 0.002, 0.05*s, 0, 0);
      box(orbit, cyan, 0.002, 0.002, 0.027, 0, 0, 0.05*s);
    }
    const velocity = group(vehicle, 0, 0.042, 0);
    const shaft = cylinder(velocity, cyan, 0.002, 1, 0, 0, 0, X);
    const head = mesh(velocity, new T.ConeGeometry(0.012,0.037,16), cyan);
    head.rotation.z = -PI/2;

    const presets = {
      iso: new V(0.78,0.56,1), side: new V(0,0,1), front: new V(1,0,0),
      top: new V(-0.0001,1,0), follow: new V(-1,0.64,0.39)
    };
    const right = new V(), up = new V(), back = new V(), sample = new V();
    let preset = 'iso', manual = false, initialized = false;
    let width = 0, height = 0, disposed = false, raf = 0, lastTime = 0;
    let loX, hiX, loY, hiY, tanX, tanY, minDepth, maxDepth;
    // Bound both sides of the perspective frustum, including depth. All samples
    // are relative to the base; the user's own orbit/pan/zoom takes precedence.
    function include(p, r) {
      const u = p.dot(right), v = p.dot(up), z = p.dot(back);
      const dx = z*tanX + r*Math.hypot(1,tanX), dy = z*tanY + r*Math.hypot(1,tanY);
      loX = Math.min(loX, u-dx);
      hiX = Math.max(hiX, u+dx);
      loY = Math.min(loY, v-dy);
      hiY = Math.max(hiY, v+dy);
      minDepth = Math.min(minDepth, z-r);
      maxDepth = Math.max(maxDepth, z+r);
    }
    function fit() {
      if (manual || !width || !height) return;
      right.crossVectors(Y, back).normalize();
      up.crossVectors(back, right);
      tanY = Math.tan(camera.fov*DEG/2)*0.84;
      tanX = tanY*camera.aspect;
      loX = loY = minDepth = Infinity;
      hiX = hiY = maxDepth = -Infinity;
      const orient = vehicle.quaternion;
      for (const f of SIDES) for (const s of SIDES) {
        include(sample.set(f*0.26,0,s*0.29).applyQuaternion(orient), 0);
        include(sample.set(f*0.27,0.2,s*0.29).applyQuaternion(orient), 0);
        include(sample.set(f*0.24,0.29,s*0.15).applyQuaternion(orient), 0);
      }
      for (const arm of arms) if (arm.root.visible) {
        for (const frame of arm.frames) {
          include(sample.copy(frame.position).add(mount.position).applyQuaternion(orient), 0.076);
        }
      }
      if (orbit.visible) {
        for (let i = 0; i < 32; ++i) {
          const a = i*TAU/32;
          include(sample.set(Math.cos(a),0,Math.sin(a)).multiplyScalar(circle.scale.x)
            .add(orbit.position).applyQuaternion(orient), 0.015);
        }
      }
      if (velocity.visible) {
        include(sample.copy(head.position).applyQuaternion(velocity.quaternion)
          .add(velocity.position).applyQuaternion(orient), 0.024);
      }
      const depth = (minDepth+maxDepth)/2;
      const distance = Math.max((hiX-loX)/(2*tanX), (hiY-loY)/(2*tanY)) - depth;
      controls.target.copy(vehicle.position).addScaledVector(right, (hiX+loX)/2)
        .addScaledVector(up, (hiY+loY)/2).addScaledVector(back, depth);
      camera.position.copy(controls.target).addScaledVector(back, distance);
      controls.update();
    }
    const arms = [actual, target];
    function setCameraPreset(name) {
      if (disposed || !Object.prototype.hasOwnProperty.call(presets, name)) return;
      manual = false;
      preset = name;
      back.copy(presets[name]).normalize().applyQuaternion(vehicle.quaternion);
      fit();
      requestDraw();
    }
    function resize() {
      if (disposed) return;
      width = container.clientWidth;
      height = container.clientHeight;
      if (!width || !height) return;
      renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
      renderer.setSize(width, height, false);
      camera.aspect = width/height;
      camera.updateProjectionMatrix();
      fit();
      requestDraw();
    }
    function requestDraw() {
      if (!disposed && !raf && width && height) raf = window.requestAnimationFrame(render);
    }
    function render(now) {
      raf = 0;
      if (disposed || !width || !height) return;
      const dt = lastTime ? Math.min(0.1, (now-lastTime)/1000) : 0;
      let moving = false;
      for (const wheel of wheels) {
        if (wheel.rate) {
          wheel.spin.rotation.z = (wheel.spin.rotation.z - wheel.rate*dt) % TAU;
          moving = true;
        }
      }
      lastTime = moving ? now : 0;
      renderer.render(scene, camera);
      if (moving) requestDraw();
    }
    function update({ arm, base, unitLabel, estopActive } = {}) {
      if (disposed) return;
      arm = arm || {};
      base = base || {};
      const q = vector(arm.joints_deg, 6) ? arm.joints_deg : null;
      const goal = arm.target_joints_deg;
      actual.pose(q, arm.fk_links_mm, arm.gripper_mm, arm.end_pose && arm.end_pose.rpy_deg);
      target.root.visible = !!q && vector(goal, 6) && goal.some((value, i) => Math.abs(value-q[i]) > 0.5);
      if (target.root.visible) target.pose(goal, null, number(arm.target_gripper_mm, arm.gripper_mm));

      const pose = base.pose || {};
      const yaw = number(pose.yaw), change = yaw - vehicle.rotation.y;
      const center = vehicle.position;
      const next = delta.set(number(pose.x), 0, -number(pose.y));
      if (manual) {
        camera.position.sub(center);
        controls.target.sub(center);
        if (preset === 'follow') {
          camera.position.applyAxisAngle(Y, change);
          controls.target.applyAxisAngle(Y, change);
        }
        camera.position.add(next);
        controls.target.add(next);
        controls.update();
      }
      center.copy(next);
      vehicle.rotation.y = yaw;
      ground.position.copy(center);
      lights.position.copy(center);
      floor.uniforms.phase.value.set(center.x%1, center.z%1);
      floor.uniforms.heading.value.set(Math.cos(yaw), Math.sin(yaw));
      const stopped = !!(estopActive || base.estop_active || arm.estop_active);
      signal.color.copy(stopped ? tail.color : cyan.color);
      const unit = unitLabel == null ? '' : String(unitLabel);
      if (canvas.dataset.unit !== unit) {
        canvas.dataset.unit = unit;
        canvas.setAttribute('aria-label', (unit ? unit+' · ' : '') + 'SCOUT MINI 与 PiPER-H 三维视图');
      }
      const vel = stopped ? {} : base.cmd_vel || {};
      const vx = number(vel.vx), vy = number(vel.vy), wz = number(vel.wz);
      const mecanum = base.wheels === 'mecanum';
      for (const w of wheels) {
        w.standard.visible = !mecanum;
        w.mecanum.visible = mecanum;
        const sideSpeed = w.s*wz*(HALF_TRACK + (mecanum ? HALF_AXLE : 0));
        w.rate = (vx + sideSpeed + (mecanum ? w.f*w.s*vy : 0))/RADIUS;
      }
      updateTrail(base.trail);
      const radius = number(base.orbit_params && base.orbit_params.radius_m, 0.8);
      orbit.visible = base.drive_mode === 'orbit_target' && radius > 0;
      orbit.position.set(radius, 0.005, 0);
      circle.scale.setScalar(radius);
      const speed = Math.hypot(vx, vy);
      velocity.visible = speed > 0;
      if (velocity.visible) {
        velocity.rotation.y = Math.atan2(vy, vx);
        shaft.scale.y = 0.425 + Math.min(0.35, speed*0.38);
        shaft.position.x = shaft.scale.y/2;
        head.position.x = shaft.scale.y+0.018;
      }
      if (!initialized || preset === 'follow') {
        back.copy(presets[preset]).normalize().applyQuaternion(vehicle.quaternion);
      }
      initialized = true;
      fit();
      requestDraw();
    }
    function onStart() { manual = true; }
    controls.addEventListener('start', onStart);
    controls.addEventListener('change', requestDraw);
    const observer = window.ResizeObserver ? new window.ResizeObserver(resize) : null;
    if (observer) observer.observe(container);
    window.addEventListener('resize', resize);
    canvas.addEventListener('webglcontextrestored', requestDraw);
    function dispose() {
      if (disposed) return;
      disposed = true;
      if (raf) window.cancelAnimationFrame(raf);
      if (observer) observer.disconnect();
      window.removeEventListener('resize', resize);
      canvas.removeEventListener('webglcontextrestored', requestDraw);
      controls.removeEventListener('start', onStart);
      controls.removeEventListener('change', requestDraw);
      controls.dispose();
      const resources = new Set();
      scene.traverse(obj => {
        if (obj.geometry) resources.add(obj.geometry);
        if (obj.material) resources.add(obj.material);
        if (obj.isInstancedMesh || obj.isLight) resources.add(obj);
      });
      resources.forEach(obj => obj.dispose());
      environment.dispose();
      renderer.dispose();
      renderer.forceContextLoss();
      canvas.remove();
    }

    update({ arm: { joints_deg: HOME } });
    initialized = false;
    resize();
    return { update, setCameraPreset, resize, dispose, isWebGL: true };
  };
})(window);
