/* Light Arm Studio — URDF viewer and joint control demo.
 * Renders light_urdf/robot.urdf with its STL meshes (embedded, gzip+base64)
 * using three.js r147, and drives the revolute joints from the UI.
 */
(function () {
  'use strict';

  if (!window.THREE) {
    const loader = document.getElementById('loader');
    const status = document.getElementById('loadStatus');
    if (loader && status) {
      loader.classList.add('is-error');
      status.textContent = 'The 3D engine could not be loaded. Check the connection, then reload.';
    }
    return;
  }

  const DEG = Math.PI / 180;
  const RAD = 180 / Math.PI;
  const DATA = window.ROBOT_DATA;

  const dom = {
    stage: document.getElementById('stage'),
    canvas: document.getElementById('scene'),
    gizmo: document.getElementById('gizmo'),
    loader: document.getElementById('loader'),
    loadBar: document.getElementById('loadBar'),
    loadStatus: document.getElementById('loadStatus'),
    joints: document.getElementById('joints'),
    gripSlider: document.getElementById('gripSlider'),
    gripValue: document.getElementById('gripValue'),
    gripJoints: document.getElementById('gripJoints'),
    tcpX: document.getElementById('tcpX'),
    tcpY: document.getElementById('tcpY'),
    tcpZ: document.getElementById('tcpZ'),
    homeBtn: document.getElementById('homeBtn'),
    axesBtn: document.getElementById('axesBtn'),
    runBtn: document.getElementById('runBtn'),
    runLabel: document.getElementById('runLabel'),
    motionState: document.getElementById('motionState'),
    presets: document.getElementById('presets'),
    themeBtn: document.getElementById('themeBtn'),
    modelMeta: document.getElementById('modelMeta'),
    meshMeta: document.getElementById('meshMeta'),
    stagePill: document.getElementById('stagePill'),
    stagePillText: document.getElementById('stagePillText'),
    sourceTabs: document.getElementById('sourceTabs'),
    sourceState: document.getElementById('sourceState'),
    liveConfig: document.getElementById('liveConfig'),
    liveMotors: document.getElementById('liveMotors'),
    liveMotorRows: document.getElementById('liveMotorRows'),
    liveEndpoint: document.getElementById('liveEndpoint'),
    liveConnectBtn: document.getElementById('liveConnectBtn'),
    liveRate: document.getElementById('liveRate'),
    liveAge: document.getElementById('liveAge'),
    liveHint: document.getElementById('liveHint'),
  };

  const JOINT_LABELS = [
    'Base yaw',
    'Shoulder',
    'Elbow',
    'Wrist pitch',
    'Wrist roll',
    'Auxiliary',
  ];

  // Gripper mapping: percent 0 = closed, 100 = open. Degrees per finger joint.
  // The two fingers are mirrored, so they rotate in opposite directions.
  const GRIPPER_MAP = {
    Joint_6: { closed: 0, open: -55 },
    Joint_7: { closed: 0, open: 55 },
  };
  const GRIPPER_FALLBACK = [
    { closed: 0, open: -55 },
    { closed: 0, open: 55 },
  ];

  const POSES = {
    ready: { arm: [10, 20, -65, 45, 35], grip: 42, label: 'Ready' },
    reach: { arm: [-24, 48, -34, 2, 30], grip: 100, label: 'Reach' },
    tuck: { arm: [0, -26, 62, -52, 8], grip: 0, label: 'Tuck' },
    wave: { arm: [18, 8, -78, 60, 32], grip: 84, label: 'Wave' },
    home: { arm: [0, 0, 0, 0, 0], grip: 50, label: 'Home' },
  };

  // Looping pick-and-place routine. Times are seconds; the last key matches
  // the first so the loop closes without a jump.
  const DEMO_KEYS = [
    { t: 0.0, arm: [10, 20, -65, 45, 35], grip: 42 },
    { t: 1.1, arm: [10, 20, -65, 45, 35], grip: 0 },
    { t: 2.3, arm: [30, 34, -46, 24, 26], grip: 0 },
    { t: 3.7, arm: [-26, 50, -28, -4, 34], grip: 0 },
    { t: 5.1, arm: [-30, 56, -20, -16, 24], grip: 0 },
    { t: 6.1, arm: [-30, 56, -20, -16, 24], grip: 100 },
    { t: 7.4, arm: [10, 20, -65, 45, 35], grip: 30 },
    { t: 8.6, arm: [10, 20, -65, 45, 35], grip: 42 },
  ];
  const DEMO_INTRO_MS = 850;

  let renderer, scene, camera, controls, robotRoot = null;
  let model = null;
  let tcpAnchor = null;
  let jointNodes = new Map();
  let armJoints = [];
  let fingerJoints = [];
  let jointRows = new Map();
  let axesOn = false;
  let needReadout = true;
  let gripPercent = 42;
  let poseTween = null;
  let demo = null;
  let camTween = null;
  let currentView = 'iso';
  let disposed = false;
  let lastTickTime = 0;

  const LIVE_POLL_MS = 100;
  const LIVE_RETRY_MS = 1000;
  const LIVE_TIMEOUT_MS = 1500;
  const LIVE_STALE_MS = 1600;

  const live = {
    mode: 'local',
    polling: false,
    connected: false,
    endpoint: '',
    timer: null,
    abort: null,
    targets: new Map(),
    lastOk: 0,
    ratioStart: 0,
    frames: 0,
    rate: 0,
    error: '',
    failures: 0,
    lastUiAt: 0,
  };

  const VIEWS = {
    iso: {
      pos: new THREE.Vector3(0.5, -0.62, 0.44),
      target: new THREE.Vector3(-0.01, 0, 0.155),
    },
    front: {
      pos: new THREE.Vector3(0.02, -0.8, 0.31),
      target: new THREE.Vector3(-0.015, 0, 0.15),
    },
    top: {
      pos: new THREE.Vector3(0.03, -0.24, 0.86),
      target: new THREE.Vector3(-0.01, -0.01, 0.12),
    },
  };

  // ---------------------------------------------------------------- helpers

  function clamp(v, lo, hi) {
    return v < lo ? lo : v > hi ? hi : v;
  }

  function lerp(a, b, t) {
    return a + (b - a) * t;
  }

  function easeInOutCubic(t) {
    return t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
  }

  function smoothstep(t) {
    t = clamp(t, 0, 1);
    return t * t * (3 - 2 * t);
  }

  function nextPaint() {
    return new Promise(resolve => {
      requestAnimationFrame(() => setTimeout(resolve, 0));
    });
  }

  function formatDeg(rad) {
    const deg = rad * RAD;
    const rounded = Math.abs(deg) < 0.05 ? 0 : deg;
    return (rounded < 0 ? '−' : '') + Math.abs(rounded).toFixed(1) + '°';
  }

  function formatCm(meters) {
    const cm = meters * 100;
    const rounded = Math.abs(cm) < 0.05 ? 0 : cm;
    return (rounded < 0 ? '−' : '') + Math.abs(rounded).toFixed(1);
  }

  function childTags(el, tag) {
    return Array.from(el.children).filter(c => c.tagName === tag);
  }

  function childTag(el, tag) {
    return childTags(el, tag)[0] || null;
  }

  function readVec(str, fallback) {
    if (!str) return fallback.slice();
    const arr = str.trim().split(/\s+/).map(Number);
    return arr.length === 3 && arr.every(Number.isFinite) ? arr : fallback.slice();
  }

  function readOrigin(el) {
    return {
      xyz: readVec(el && el.getAttribute('xyz'), [0, 0, 0]),
      rpy: readVec(el && el.getAttribute('rpy'), [0, 0, 0]),
    };
  }

  function originQuaternion(origin) {
    return new THREE.Quaternion().setFromEuler(
      new THREE.Euler(origin.rpy[0], origin.rpy[1], origin.rpy[2], 'ZYX')
    );
  }

  function meshFilename(visualEl) {
    const geometry = childTag(visualEl, 'geometry');
    const mesh = geometry && childTag(geometry, 'mesh');
    return mesh ? mesh.getAttribute('filename') : null;
  }

  // --------------------------------------------------------------- URDF data

  function parseUrdf(text) {
    const doc = new DOMParser().parseFromString(text, 'application/xml');
    if (doc.querySelector('parsererror')) {
      throw new Error('robot.urdf could not be parsed as XML.');
    }

    const robotEl = doc.documentElement && doc.documentElement.tagName === 'robot'
      ? doc.documentElement
      : doc.querySelector('robot');
    if (!robotEl) throw new Error('The URDF has no <robot> element.');

    const links = childTags(robotEl, 'link').map(el => ({
      name: el.getAttribute('name'),
      visuals: childTags(el, 'visual').map(visual => ({
        origin: readOrigin(childTag(visual, 'origin')),
        filename: meshFilename(visual),
      })),
    }));

    const joints = childTags(robotEl, 'joint').map(el => {
      const parentEl = childTag(el, 'parent');
      const childEl = childTag(el, 'child');
      const originEl = childTag(el, 'origin');
      const axisEl = childTag(el, 'axis');
      const limitEl = childTag(el, 'limit');
      const axis = new THREE.Vector3().fromArray(readVec(axisEl && axisEl.getAttribute('xyz'), [0, 0, 1]));
      if (axis.lengthSq() === 0) axis.set(0, 0, 1);
      axis.normalize();
      const type = el.getAttribute('type') || 'fixed';
      const lower = limitEl && limitEl.getAttribute('lower') != null
        ? parseFloat(limitEl.getAttribute('lower')) : -Math.PI;
      const upper = limitEl && limitEl.getAttribute('upper') != null
        ? parseFloat(limitEl.getAttribute('upper')) : Math.PI;
      return {
        name: el.getAttribute('name'),
        type,
        parent: parentEl ? parentEl.getAttribute('link') : null,
        child: childEl ? childEl.getAttribute('link') : null,
        origin: readOrigin(originEl),
        axis,
        lower: Number.isFinite(lower) ? lower : -Math.PI,
        upper: Number.isFinite(upper) ? upper : Math.PI,
      };
    }).filter(j => j.parent && j.child);

    const linksByName = new Map(links.map(l => [l.name, l]));
    const jointsByParent = new Map();
    for (const joint of joints) {
      if (!jointsByParent.has(joint.parent)) jointsByParent.set(joint.parent, []);
      jointsByParent.get(joint.parent).push(joint);
    }

    const childNames = new Set(joints.map(j => j.child));
    const root = links.find(l => !childNames.has(l.name));
    if (!root) throw new Error('No root link found in robot.urdf.');

    const revolute = joints.filter(j => j.type === 'revolute' || j.type === 'continuous');

    // A pair of revolute joints sharing a parent is the two-finger gripper.
    let fingers = [];
    const byParent = new Map();
    for (const joint of revolute) {
      if (!byParent.has(joint.parent)) byParent.set(joint.parent, []);
      byParent.get(joint.parent).push(joint);
    }
    for (const group of byParent.values()) {
      if (group.length >= 2) { fingers = group; break; }
    }
    const fingerNames = new Set(fingers.map(j => j.name));

    const armChain = [];
    (function walk(linkName) {
      for (const joint of jointsByParent.get(linkName) || []) {
        if ((joint.type === 'revolute' || joint.type === 'continuous') && !fingerNames.has(joint.name)) {
          armChain.push(joint);
        }
        walk(joint.child);
      }
    })(root.name);

    return {
      name: robotEl.getAttribute('name') || 'robot',
      links,
      joints,
      linksByName,
      jointsByParent,
      rootLink: root.name,
      armJoints: armChain,
      fingerJoints: fingers,
      revoluteJoints: revolute,
      meshPaths: [...new Set(links.flatMap(l => l.visuals.map(v => v.filename)).filter(Boolean))],
    };
  }

  // ------------------------------------------------------------------- theme

  function setupTheme() {
    const mq = window.matchMedia('(prefers-color-scheme: dark)');
    const button = dom.themeBtn;

    function effectiveTheme() {
      const explicit = document.documentElement.getAttribute('data-theme');
      if (explicit === 'light' || explicit === 'dark') return explicit;
      return mq.matches ? 'dark' : 'light';
    }

    function reflect() {
      const mode = effectiveTheme();
      document.documentElement.setAttribute('data-effective', mode);
      button.setAttribute('aria-label', mode === 'dark' ? 'Switch to light theme' : 'Switch to dark theme');
      button.setAttribute('title', mode === 'dark' ? 'Switch to light theme' : 'Switch to dark theme');
    }

    let stored = null;
    try { stored = localStorage.getItem('light-arm-theme'); } catch (e) { /* ignore */ }
    if (stored === 'light' || stored === 'dark') {
      document.documentElement.setAttribute('data-theme', stored);
    }
    reflect();

    button.addEventListener('click', () => {
      const next = effectiveTheme() === 'dark' ? 'light' : 'dark';
      document.documentElement.setAttribute('data-theme', next);
      try { localStorage.setItem('light-arm-theme', next); } catch (e) { /* ignore */ }
      reflect();
    });

    if (mq.addEventListener) mq.addEventListener('change', reflect);
    else if (mq.addListener) mq.addListener(reflect);
  }

  // ------------------------------------------------------------------- scene

  function makeEnvironment(rendererRef) {
    const canvas = document.createElement('canvas');
    canvas.width = 1024;
    canvas.height = 512;
    const ctx = canvas.getContext('2d');
    if (!ctx) return null;

    const sky = ctx.createLinearGradient(0, 0, 0, 512);
    sky.addColorStop(0, '#232a32');
    sky.addColorStop(0.45, '#0f1317');
    sky.addColorStop(1, '#040608');
    ctx.fillStyle = sky;
    ctx.fillRect(0, 0, 1024, 512);

    const softbox = (x, y, rx, ry, alpha, color) => {
      ctx.save();
      ctx.globalAlpha = alpha;
      ctx.filter = 'blur(30px)';
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.ellipse(x, y, rx, ry, 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    };
    softbox(245, 105, 235, 95, 0.62, '#ffffff');
    softbox(795, 150, 155, 80, 0.3, '#ffe2c8');
    softbox(520, 26, 280, 55, 0.28, '#cfe2ff');
    softbox(960, 300, 150, 85, 0.12, '#ff9a5c');
    softbox(70, 350, 140, 80, 0.1, '#8fb7e8');
    softbox(520, 260, 340, 120, 0.06, '#ffffff');

    const texture = new THREE.CanvasTexture(canvas);
    texture.mapping = THREE.EquirectangularReflectionMapping;
    texture.encoding = THREE.sRGBEncoding;

    const pmrem = new THREE.PMREMGenerator(rendererRef);
    const env = pmrem.fromEquirectangular(texture).texture;
    texture.dispose();
    pmrem.dispose();
    return env;
  }

  function makeRadialTexture(inner, outer) {
    const size = 256;
    const canvas = document.createElement('canvas');
    canvas.width = canvas.height = size;
    const ctx = canvas.getContext('2d');
    const g = ctx.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
    g.addColorStop(0, inner);
    g.addColorStop(0.55, outer);
    g.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, size, size);
    const texture = new THREE.CanvasTexture(canvas);
    texture.encoding = THREE.sRGBEncoding;
    return texture;
  }

  function makeTextSprite(text, color) {
    const canvas = document.createElement('canvas');
    canvas.width = 160;
    canvas.height = 80;
    const ctx = canvas.getContext('2d');
    const radius = 16;
    ctx.fillStyle = 'rgba(9,12,15,0.78)';
    ctx.beginPath();
    if (ctx.roundRect) {
      ctx.roundRect(8, 14, 144, 52, radius);
    } else {
      ctx.rect(8, 14, 144, 52);
    }
    ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,0.16)';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.font = '600 32px "Cascadia Mono", Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = color;
    ctx.fillText(text, 80, 41);

    const texture = new THREE.CanvasTexture(canvas);
    texture.encoding = THREE.sRGBEncoding;
    const material = new THREE.SpriteMaterial({
      map: texture,
      transparent: true,
      depthTest: false,
      depthWrite: false,
    });
    const sprite = new THREE.Sprite(material);
    sprite.scale.set(0.05, 0.025, 1);
    sprite.renderOrder = 20;
    return sprite;
  }

  function makeTcpSprite() {
    const size = 128;
    const canvas = document.createElement('canvas');
    canvas.width = canvas.height = size;
    const ctx = canvas.getContext('2d');
    const g = ctx.createRadialGradient(64, 64, 0, 64, 64, 62);
    g.addColorStop(0, 'rgba(255,166,102,1)');
    g.addColorStop(0.22, 'rgba(255,124,58,0.95)');
    g.addColorStop(0.5, 'rgba(255,110,45,0.22)');
    g.addColorStop(1, 'rgba(255,110,45,0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, size, size);
    ctx.strokeStyle = 'rgba(255,170,110,0.75)';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(64, 64, 34, 0, Math.PI * 2);
    ctx.stroke();

    const texture = new THREE.CanvasTexture(canvas);
    texture.encoding = THREE.sRGBEncoding;
    const material = new THREE.SpriteMaterial({
      map: texture,
      transparent: true,
      depthTest: false,
      depthWrite: false,
    });
    const sprite = new THREE.Sprite(material);
    sprite.scale.set(0.03, 0.03, 1);
    sprite.renderOrder = 15;
    return sprite;
  }

  function initScene() {
    try {
      renderer = new THREE.WebGLRenderer({
        canvas: dom.canvas,
        antialias: true,
        alpha: true,
        powerPreference: 'high-performance',
      });
    } catch (error) {
      throw new Error('WebGL could not start. Use a browser with hardware acceleration enabled.');
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.outputEncoding = THREE.sRGBEncoding;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.02;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    scene = new THREE.Scene();
    scene.fog = new THREE.Fog(0x0d1115, 1.2, 3.8);
    const env = makeEnvironment(renderer);
    if (env) scene.environment = env;

    camera = new THREE.PerspectiveCamera(34, 1, 0.005, 8);
    camera.up.set(0, 0, 1);
    camera.position.copy(VIEWS.iso.pos);

    controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.target.copy(VIEWS.iso.target);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.rotateSpeed = 0.72;
    controls.zoomSpeed = 0.9;
    controls.enablePan = false;
    controls.minDistance = 0.2;
    controls.maxDistance = 1.5;
    controls.minPolarAngle = 0.06;
    controls.maxPolarAngle = Math.PI / 2 - 0.025;
    controls.addEventListener('start', () => {
      camTween = null;
      setViewActive(null);
    });
    controls.update();

    scene.add(new THREE.HemisphereLight(0xdfe8f2, 0x0a0d10, 0.28));

    const key = new THREE.DirectionalLight(0xfff1e0, 1.75);
    key.position.set(0.62, -0.52, 0.95);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.near = 0.05;
    key.shadow.camera.far = 2.4;
    key.shadow.camera.left = -0.43;
    key.shadow.camera.right = 0.43;
    key.shadow.camera.top = 0.43;
    key.shadow.camera.bottom = -0.43;
    key.shadow.bias = -0.0004;
    key.shadow.normalBias = 0.0018;
    key.target.position.set(0, 0, 0.13);
    scene.add(key.target);
    scene.add(key);

    const rim = new THREE.DirectionalLight(0x9fc7ff, 0.7);
    rim.position.set(-0.8, 0.62, 0.5);
    scene.add(rim);

    const fill = new THREE.DirectionalLight(0xffd5b8, 0.16);
    fill.position.set(0.1, 0.9, 0.3);
    scene.add(fill);

    // Stage -----------------------------------------------------------------
    const stage = new THREE.Group();
    const contact = new THREE.Mesh(
      new THREE.PlaneGeometry(0.28, 0.28),
      new THREE.MeshBasicMaterial({
        map: makeRadialTexture('rgba(0,0,0,0.34)', 'rgba(0,0,0,0)'),
        transparent: true,
        depthWrite: false,
        opacity: 0.6,
      })
    );
    contact.position.z = 0.0009;
    contact.renderOrder = 1;
    stage.add(contact);

    scene.add(stage);

    robotRoot = new THREE.Group();
    robotRoot.name = 'robot';
    scene.add(robotRoot);

    setupResize();
  }

  function setupResize() {
    function resize() {
      const width = dom.stage.clientWidth;
      const height = dom.stage.clientHeight;
      if (!width || !height) return;
      renderer.setSize(width, height, false);
      camera.aspect = width / height;
      camera.updateProjectionMatrix();
    }
    if (window.ResizeObserver) {
      const observer = new ResizeObserver(resize);
      observer.observe(dom.stage);
    } else {
      window.addEventListener('resize', resize);
    }
    resize();
  }

  // ------------------------------------------------------------ robot build

  function materialFor(linkName) {
    const styles = {
      base_link: { color: 0x2b3037, metalness: 0.42, roughness: 0.44 },
      Link_1: { color: 0x87909a, metalness: 0.34, roughness: 0.4 },
      Link_2: { color: 0xd9d2c5, metalness: 0.18, roughness: 0.46 },
      Link_3: { color: 0xbfb7a9, metalness: 0.24, roughness: 0.44 },
      Link_4: { color: 0xd9d2c5, metalness: 0.18, roughness: 0.46 },
      Link_5: { color: 0x424a53, metalness: 0.4, roughness: 0.4 },
      Link_6: { color: 0xf07a3d, metalness: 0.22, roughness: 0.4 },
      Link_7: { color: 0xf07a3d, metalness: 0.22, roughness: 0.4 },
    };
    const style = styles[linkName] || {
      color: 0xccc5b9,
      metalness: 0.22,
      roughness: 0.46,
    };
    return new THREE.MeshStandardMaterial({
      color: style.color,
      metalness: style.metalness,
      roughness: style.roughness,
      envMapIntensity: 0.38,
      side: THREE.DoubleSide,
    });
  }

  function makeAxisGizmo(joint, isGripper) {
    const group = new THREE.Group();
    const color = isGripper ? 0xff9257 : 0x9cc3ee;
    const hex = isGripper ? '#ffb58a' : '#cfe4fb';
    const length = 0.03;
    const arrow = new THREE.ArrowHelper(
      joint.axis.clone(),
      new THREE.Vector3(0, 0, 0),
      length,
      color,
      length * 0.26,
      length * 0.15
    );
    arrow.line.material.depthTest = false;
    arrow.cone.material.depthTest = false;
    arrow.line.material.transparent = true;
    arrow.cone.material.transparent = true;
    arrow.line.material.opacity = 0.95;
    arrow.cone.material.opacity = 0.95;
    arrow.line.renderOrder = 18;
    arrow.cone.renderOrder = 18;
    group.add(arrow);

    const labelText = joint.name.replace(/^Joint_/i, 'J');
    const label = makeTextSprite(labelText, hex);
    label.position.copy(joint.axis.clone().multiplyScalar(length + 0.016));
    group.add(label);
    group.visible = false;
    return group;
  }

  function buildRobot() {
    const jointNodesLocal = new Map();
    const visuals = [];
    const fingerNames = new Set(model.fingerJoints.map(j => j.name));
    const materialCache = new Map();

    function getMaterial(linkName) {
      if (!materialCache.has(linkName)) materialCache.set(linkName, materialFor(linkName));
      return materialCache.get(linkName);
    }

    function buildLink(linkName) {
      const linkDef = model.linksByName.get(linkName);
      if (!linkDef) return new THREE.Group();
      const linkGroup = new THREE.Group();
      linkGroup.name = linkName;

      for (const visual of linkDef.visuals) {
        const holder = new THREE.Group();
        holder.name = linkName + ' visual';
        holder.position.fromArray(visual.origin.xyz);
        holder.quaternion.copy(originQuaternion(visual.origin));
        if (visual.filename) {
          visuals.push({
            holder,
            filename: visual.filename,
            material: getMaterial(linkName),
            linkName,
          });
        }
        linkGroup.add(holder);
      }

      for (const joint of model.jointsByParent.get(linkName) || []) {
        const pivot = new THREE.Group();
        pivot.name = joint.name + ' origin';
        pivot.position.fromArray(joint.origin.xyz);
        pivot.quaternion.copy(originQuaternion(joint.origin));

        const rotor = new THREE.Group();
        rotor.name = joint.name + ' axis';
        pivot.add(rotor);

        let gizmo = null;
        if (joint.type === 'revolute' || joint.type === 'continuous') {
          gizmo = makeAxisGizmo(joint, fingerNames.has(joint.name));
          pivot.add(gizmo);
          jointNodesLocal.set(joint.name, {
            def: joint,
            pivot,
            rotor,
            gizmo,
            angle: 0,
          });
        }

        rotor.add(buildLink(joint.child));
        linkGroup.add(pivot);
      }

      return linkGroup;
    }

    const rootGroup = buildLink(model.rootLink);
    robotRoot.add(rootGroup);
    jointNodes = jointNodesLocal;

    // TCP marker at the centre of the two finger mounts on the gripper base.
    let tcpParent = null;
    for (const [name, node] of jointNodes) {
      if (fingerNames.has(name) && node.def.parent) {
        tcpParent = robotRoot.getObjectByName(node.def.parent);
        break;
      }
    }
    if (!tcpParent) tcpParent = rootGroup;
    tcpAnchor = new THREE.Object3D();
    const fingerSample = model.fingerJoints[0];
    if (fingerSample) {
      tcpAnchor.position.fromArray(fingerSample.origin.xyz);
    }
    tcpAnchor.add(makeTcpSprite());
    tcpParent.add(tcpAnchor);

    return visuals;
  }

  // ------------------------------------------------------------- mesh loading

  function parseBinarySTL(buffer) {
    const view = new DataView(buffer);
    if (buffer.byteLength < 84) throw new Error('STL file is too small.');
    const count = view.getUint32(80, true);
    const expected = 84 + count * 50;
    if (buffer.byteLength < expected) throw new Error('STL data is truncated.');

    const positions = new Float32Array(count * 9);
    const normals = new Float32Array(count * 9);
    let offset = 84;

    for (let i = 0; i < count; i++) {
      const nx = view.getFloat32(offset, true);
      const ny = view.getFloat32(offset + 4, true);
      const nz = view.getFloat32(offset + 8, true);
      offset += 12;

      let hasNormal = nx * nx + ny * ny + nz * nz > 1e-12;
      const triBase = i * 9;
      for (let v = 0; v < 3; v++) {
        const px = view.getFloat32(offset, true);
        const py = view.getFloat32(offset + 4, true);
        const pz = view.getFloat32(offset + 8, true);
        offset += 12;
        const idx = triBase + v * 3;
        positions[idx] = px;
        positions[idx + 1] = py;
        positions[idx + 2] = pz;
      }
      offset += 2; // attribute byte count

      if (!hasNormal) {
        const ax = positions[triBase + 3] - positions[triBase];
        const ay = positions[triBase + 4] - positions[triBase + 1];
        const az = positions[triBase + 5] - positions[triBase + 2];
        const bx = positions[triBase + 6] - positions[triBase];
        const by = positions[triBase + 7] - positions[triBase + 1];
        const bz = positions[triBase + 8] - positions[triBase + 2];
        let cx = ay * bz - az * by;
        let cy = az * bx - ax * bz;
        let cz = ax * by - ay * bx;
        const len = Math.sqrt(cx * cx + cy * cy + cz * cz) || 1;
        cx /= len; cy /= len; cz /= len;
        normals[triBase] = normals[triBase + 3] = normals[triBase + 6] = cx;
        normals[triBase + 1] = normals[triBase + 4] = normals[triBase + 7] = cy;
        normals[triBase + 2] = normals[triBase + 5] = normals[triBase + 8] = cz;
        hasNormal = true;
      }
      if (hasNormal) {
        const len = Math.sqrt(nx * nx + ny * ny + nz * nz) || 1;
        const ux = nx / len, uy = ny / len, uz = nz / len;
        for (let v = 0; v < 3; v++) {
          const idx = triBase + v * 3;
          normals[idx] = ux;
          normals[idx + 1] = uy;
          normals[idx + 2] = uz;
        }
      }
    }

    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
    geometry.computeBoundingBox();
    geometry.computeBoundingSphere();
    return geometry;
  }

  async function inflateBase64(base64) {
    const binary = atob(base64);
    const bytes = new Uint8Array(binary.length);
    for (let i = 0; i < binary.length; i++) bytes[i] = binary.charCodeAt(i);
    const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'));
    return await new Response(stream).arrayBuffer();
  }

  function setProgress(fraction) {
    dom.loadBar.style.width = (clamp(fraction, 0, 1) * 100).toFixed(1) + '%';
  }

  async function loadMeshes(visuals) {
    if (typeof DecompressionStream === 'undefined') {
      throw new Error('This browser cannot decompress the embedded meshes. Use Chrome 80+, Edge 80+, or Safari 16.4+.');
    }
    if (!DATA || !DATA.meshes) throw new Error('Embedded mesh data is missing.');

    const jobs = visuals.slice();
    let done = 0;
    setProgress(0.02);
    dom.loadStatus.textContent = 'Reading embedded mesh data';
    await nextPaint();

    for (const job of jobs) {
      const entry = DATA.meshes[job.filename];
      const short = job.filename.split('/').pop();
      dom.loadStatus.textContent = 'Unpacking ' + short + ' (' + (done + 1) + '/' + jobs.length + ')';
      await nextPaint();

      if (!entry) throw new Error('Missing embedded mesh: ' + job.filename);
      const buffer = await inflateBase64(entry.data);
      const geometry = parseBinarySTL(buffer);
      const material = job.material;
      const mesh = new THREE.Mesh(geometry, material);
      mesh.name = short;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      job.holder.add(mesh);

      done++;
      setProgress(done / jobs.length);
      await nextPaint();
    }

    dom.loadStatus.textContent = 'Rig ready';
    setProgress(1);
    await new Promise(resolve => setTimeout(resolve, 180));
    dom.loader.classList.add('is-done');
    dom.loader.setAttribute('aria-hidden', 'true');
    dom.loader.setAttribute('aria-busy', 'false');
  }

  // ------------------------------------------------------------ joint control

  function jointNode(name) {
    return jointNodes.get(name) || null;
  }

  function applyJointAngle(node, radians) {
    if (!node) return;
    node.rotor.quaternion.setFromAxisAngle(node.def.axis, radians);
    node.angle = radians;
    needReadout = true;
  }

  function armAnglesRad() {
    return armJoints.map(j => {
      const node = jointNode(j.name);
      return node ? node.angle : 0;
    });
  }

  function applyArmAnglesRad(values) {
    for (let i = 0; i < armJoints.length; i++) {
      const node = jointNode(armJoints[i].name);
      if (node) applyJointAngle(node, values[i] || 0);
    }
    syncJointRows();
  }

  function applyGrip(percent) {
    gripPercent = clamp(percent, 0, 100);
    const t = gripPercent / 100;
    model.fingerJoints.forEach((joint, index) => {
      const map = GRIPPER_MAP[joint.name] || GRIPPER_FALLBACK[index % GRIPPER_FALLBACK.length];
      const degrees = lerp(map.closed, map.open, t);
      applyJointAngle(jointNode(joint.name), degrees * DEG);
    });
    syncGripUi();
    needReadout = true;
  }

  function setArmDegrees(degrees) {
    for (let i = 0; i < armJoints.length; i++) {
      const node = jointNode(armJoints[i].name);
      if (node) applyJointAngle(node, (degrees[i] || 0) * DEG);
    }
    syncJointRows();
  }

  function jointLimitsDegrees(joint) {
    let lower = joint.lower * RAD;
    let upper = joint.upper * RAD;
    if (!Number.isFinite(lower) || !Number.isFinite(upper) || upper - lower < 1) {
      lower = -180;
      upper = 180;
    }
    lower = Math.max(-360, lower);
    upper = Math.min(360, upper);
    return [Math.round(lower * 10) / 10, Math.round(upper * 10) / 10];
  }

  function makeJointRow(joint, index) {
    const row = document.createElement('div');
    row.className = 'joint';

    const top = document.createElement('div');
    top.className = 'joint__top';

    const id = document.createElement('span');
    id.className = 'joint__id';
    id.textContent = joint.name.replace(/^Joint_/i, 'J');

    const name = document.createElement('span');
    name.className = 'joint__name';
    name.textContent = JOINT_LABELS[index] || joint.name;

    const value = document.createElement('span');
    value.className = 'joint__val';

    top.appendChild(id);
    top.appendChild(name);
    top.appendChild(value);

    const wrap = document.createElement('div');
    wrap.className = 'slider-wrap';

    const zero = document.createElement('span');
    zero.className = 'slider-zero';
    zero.setAttribute('aria-hidden', 'true');

    const input = document.createElement('input');
    input.type = 'range';
    input.id = 'joint-' + joint.name;
    const [min, max] = jointLimitsDegrees(joint);
    input.min = String(min);
    input.max = String(max);
    input.step = '1';
    input.value = '0';
    input.setAttribute('aria-label', (JOINT_LABELS[index] || joint.name) + ' angle in degrees');

    wrap.appendChild(zero);
    wrap.appendChild(input);
    row.appendChild(top);
    row.appendChild(wrap);
    dom.joints.appendChild(row);

    const record = { joint, input, value, min, max, index };
    jointRows.set(joint.name, record);
    input.addEventListener('input', () => {
      stopAllMotion();
      clearPresetActive();
      const node = jointNode(joint.name);
      if (node) {
        applyJointAngle(node, parseFloat(input.value) * DEG);
        syncJointRow(record);
        setMotionState('Manual');
      }
    });

    return record;
  }

  function syncJointRow(record) {
    const node = jointNode(record.joint.name);
    if (!node) return;
    const deg = clamp(node.angle * RAD, record.min, record.max);
    if (document.activeElement !== record.input && Math.abs(parseFloat(record.input.value) - deg) > 0.01) {
      record.input.value = String(deg);
    }
    record.value.textContent = formatDeg(node.angle);
    updateFill(record.input, record.min, record.max, deg, true);
  }

  function syncJointRows() {
    for (const record of jointRows.values()) syncJointRow(record);
  }

  function updateFill(input, min, max, value, centered) {
    const span = max - min || 1;
    const pct = clamp(((value - min) / span) * 100, 0, 100);
    const anchor = centered ? clamp(((0 - min) / span) * 100, 0, 100) : 0;
    const from = Math.min(pct, anchor);
    const to = Math.max(pct, anchor);
    input.style.setProperty('--from', from.toFixed(2) + '%');
    input.style.setProperty('--to', to.toFixed(2) + '%');
  }

  function syncGripUi() {
    const rounded = Math.round(gripPercent);
    if (document.activeElement !== dom.gripSlider) {
      dom.gripSlider.value = String(rounded);
    }
    updateFill(dom.gripSlider, 0, 100, gripPercent, false);
    if (rounded <= 0) dom.gripValue.textContent = 'Closed';
    else if (rounded >= 100) dom.gripValue.textContent = 'Open';
    else dom.gripValue.textContent = rounded + '% open';

    const parts = model.fingerJoints.map(joint => {
      const node = jointNode(joint.name);
      const label = joint.name.replace(/^Joint_/i, 'J');
      return label + ' ' + formatDeg(node ? node.angle : 0);
    });
    dom.gripJoints.textContent = parts.join(' · ');

    for (const button of document.querySelectorAll('[data-grip]')) {
      const target = parseFloat(button.getAttribute('data-grip'));
      button.classList.toggle('is-active', Math.abs(gripPercent - target) < 0.5);
    }
  }

  // ------------------------------------------------------------- live source

  function setStageStatus(kind, text) {
    if (!dom.stagePill) return;
    dom.stagePill.classList.remove('is-live', 'is-connecting', 'is-error');
    if (kind === 'live' || kind === 'connecting' || kind === 'error') {
      dom.stagePill.classList.add('is-' + kind);
    }
    dom.stagePillText.textContent = text;
  }

  function setSourceStatus(kind, text) {
    if (!dom.sourceState) return;
    dom.sourceState.classList.remove('is-live', 'is-connecting', 'is-error');
    if (kind === 'live' || kind === 'connecting' || kind === 'error') {
      dom.sourceState.classList.add('is-' + kind);
    }
    dom.sourceState.textContent = text;
  }

  function setControlsLocked(locked) {
    if (window.__armCtrlMode) locked = false;
    for (const record of jointRows.values()) record.input.disabled = locked;
    dom.gripSlider.disabled = locked;
    dom.homeBtn.disabled = locked;
    if (dom.runBtn) dom.runBtn.disabled = locked;
    for (const button of dom.presets.querySelectorAll('[data-pose]')) button.disabled = locked;
    for (const button of document.querySelectorAll('[data-grip]')) button.disabled = locked;
    const panel = document.querySelector('.panel');
    if (panel) panel.classList.toggle('is-live', locked);
  }

  window.__viewerLock = {
    set: setControlsLocked,
    isLive: () => Boolean(live && live.polling)
  };

  function canonicalJointName(rawName) {
    if (rawName == null) return null;
    const raw = String(rawName).trim();
    if (jointNodes.has(raw)) return raw;
    const compact = raw.toLowerCase().replace(/[^a-z0-9]/g, '');
    for (const name of jointNodes.keys()) {
      if (compact === name.toLowerCase().replace(/[^a-z0-9]/g, '')) return name;
    }
    const match = compact.match(/^(?:joint|j|servo|motor)([1-7])$/);
    if (match) {
      const candidate = 'Joint_' + match[1];
      if (jointNodes.has(candidate)) return candidate;
    }
    if (/^[1-7]$/.test(compact)) {
      const candidate = 'Joint_' + compact;
      if (jointNodes.has(candidate)) return candidate;
    }
    return null;
  }

  function normalizeLiveJoints(payload) {
    if (!payload || typeof payload !== 'object') return null;
    const units = String(payload.units || payload.unit || 'deg').toLowerCase();
    const scale = units.indexOf('rad') === 0 ? 1 : DEG;
    const orderedNames = armJoints.concat(fingerJoints).map(j => j.name);
    let raw = null;

    if (payload.joints && typeof payload.joints === 'object') {
      if (Array.isArray(payload.joints)) {
        raw = {};
        const names = Array.isArray(payload.names) && payload.names.length ? payload.names : orderedNames;
        payload.joints.forEach((value, index) => {
          if (names[index]) raw[names[index]] = value;
        });
      } else {
        raw = payload.joints;
      }
    } else if (Array.isArray(payload.positions)) {
      raw = {};
      const names = Array.isArray(payload.names) && payload.names.length ? payload.names : orderedNames;
      payload.positions.forEach((value, index) => {
        if (names[index]) raw[names[index]] = value;
      });
    } else {
      raw = {};
      for (const key of Object.keys(payload)) {
        if (key === 'ok' || key === 'units' || key === 'unit' || key === 'error' ||
            key === 'source' || key === 'timestamp' || key === 'seq' || key === 'names') continue;
        if (canonicalJointName(key)) raw[key] = payload[key];
      }
    }

    if (!raw) return null;
    const result = new Map();
    for (const [key, value] of Object.entries(raw)) {
      const name = canonicalJointName(key);
      const number = Number(value);
      if (name && Number.isFinite(number)) result.set(name, number * scale);
    }
    return result.size ? result : null;
  }

  function schedulePoll(delay) {
    if (!live.polling) return;
    if (live.timer) clearTimeout(live.timer);
    live.timer = setTimeout(pollOnce, delay);
  }

  function renderLiveMotors(motors) {
    if (!dom.liveMotors || !dom.liveMotorRows || !Array.isArray(motors)) return;
    dom.liveMotors.hidden = false;
    dom.liveMotorRows.innerHTML = motors.map(m => {
      const name = 'M' + m.id;
      const ang = (m.deg == null) ? '—' : Number(m.deg).toFixed(1) + '°';
      const cur = (m.current_ma == null) ? '—' : Number(m.current_ma).toFixed(0) + 'mA';
      const tmp = (m.temp == null) ? '—' : m.temp + 'C';
      const off = m.online ? '' : ' opacity:.5';
      return '<div style="display:grid;grid-template-columns:52px 1fr 1fr 1fr;gap:6px;' + off + '">' +
        '<span>' + name + '</span><span>' + ang + '</span><span>' + cur + '</span><span>' + tmp + '</span></div>';
    }).join('');
  }

  function pollOnce() {
    if (!live.polling) return;
    const controller = new AbortController();
    live.abort = controller;
    let timedOut = false;
    const timeout = setTimeout(() => {
      timedOut = true;
      controller.abort();
    }, LIVE_TIMEOUT_MS);

    fetch(live.endpoint, {
      method: 'GET',
      mode: 'cors',
      credentials: 'omit',
      cache: 'no-store',
      signal: controller.signal,
      headers: { Accept: 'application/json' },
    })
      .then(response => {
        if (!response.ok) throw new Error('HTTP ' + response.status);
        return response.json();
      })
      .then(payload => {
        if (!live.polling) return;
        const joints = normalizeLiveJoints(payload);
        if (!joints) {
          live.connected = false;
          live.error = (payload && payload.error) ? String(payload.error) : 'Waiting for joint data';
          schedulePoll(LIVE_RETRY_MS);
          return;
        }
        live.connected = true;
        live.error = '';
        live.failures = 0;
        live.lastOk = performance.now();
        live.targets = joints;
        renderLiveMotors(payload.motors);
        live.frames++;
        if (!live.ratioStart) live.ratioStart = performance.now();
        const elapsed = performance.now() - live.ratioStart;
        if (elapsed >= 1000) {
          live.rate = live.frames * 1000 / elapsed;
          live.frames = 0;
          live.ratioStart = performance.now();
        }
        schedulePoll(LIVE_POLL_MS);
      })
      .catch(error => {
        if (!live.polling) return;
        live.connected = false;
        live.failures++;
        live.error = timedOut
          ? 'Request timed out'
          : (error && error.message ? error.message : 'Connection failed');
        schedulePoll(LIVE_RETRY_MS);
      })
      .finally(() => {
        clearTimeout(timeout);
        if (live.abort === controller) live.abort = null;
      });
  }

  function stopLivePolling() {
    live.polling = false;
    live.connected = false;
    live.error = '';
    live.failures = 0;
    live.targets.clear();
    if (live.timer) {
      clearTimeout(live.timer);
      live.timer = null;
    }
    if (live.abort) {
      try { live.abort.abort(); } catch (error) { /* ignore */ }
      live.abort = null;
    }
    if (dom.liveEndpoint) dom.liveEndpoint.disabled = false;
    if (dom.liveConnectBtn) dom.liveConnectBtn.textContent = 'Connect';
  }

  function connectLive() {
    if (live.polling) stopLivePolling();
    let url;
    try {
      url = new URL(dom.liveEndpoint.value.trim(), document.baseURI);
      if (url.protocol !== 'http:' && url.protocol !== 'https:') {
        throw new Error('Use an http:// or https:// endpoint.');
      }
    } catch (error) {
      live.polling = false;
      live.error = error && error.message ? error.message : 'Invalid endpoint URL.';
      setSourceStatus('error', 'Bad endpoint');
      setStageStatus('error', 'Live offline');
      dom.liveAge.textContent = 'Not connected';
      dom.liveHint.textContent = live.error;
      return;
    }

    live.endpoint = url.href;
    dom.liveEndpoint.value = live.endpoint;
    try { localStorage.setItem('light-arm-live-endpoint', live.endpoint); } catch (error) { /* ignore */ }
    live.polling = true;
    live.connected = false;
    live.error = '';
    live.failures = 0;
    live.targets.clear();
    live.lastOk = 0;
    live.rate = 0;
    live.frames = 0;
    live.ratioStart = performance.now();
    dom.liveEndpoint.disabled = true;
    dom.liveConnectBtn.textContent = 'Disconnect';
    dom.liveRate.textContent = '—';
    dom.liveAge.textContent = 'Connecting…';
    dom.liveHint.textContent = 'Waiting for the first joint-state frame…';
    setSourceStatus('connecting', 'Connecting…');
    setStageStatus('connecting', 'Connecting');
    pollOnce();
  }

  function setSourceMode(mode) {
    if (mode === live.mode) return;
    live.mode = mode;
    const isLive = mode === 'live';
    for (const button of dom.sourceTabs.querySelectorAll('[data-source]')) {
      const active = button.getAttribute('data-source') === mode;
      button.classList.toggle('is-active', active);
      button.setAttribute('aria-pressed', String(active));
    }
    dom.liveConfig.hidden = !isLive;

    if (isLive) {
      stopAllMotion();
      clearPresetActive();
      setControlsLocked(true);
      setMotionState('Live');
      setSourceStatus('', 'Not connected');
      setStageStatus('idle', 'Live ready');
      dom.liveEndpoint.disabled = false;
      dom.liveConnectBtn.textContent = 'Connect';
      dom.liveRate.textContent = '—';
      dom.liveAge.textContent = 'No data';
      dom.liveHint.textContent = 'HTTP JSON endpoint from the bridge. Manual controls lock while live.';
    } else {
      stopLivePolling();
      setControlsLocked(false);
      setMotionState('Manual');
      setSourceStatus('', 'Local demo');
      setStageStatus('local', 'Local demo');
      syncJointRows();
      syncGripUi();
    }
  }

  function probeLiveEndpoint(url) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 1200);
    return fetch(url, {
      method: 'GET',
      mode: 'cors',
      credentials: 'omit',
      cache: 'no-store',
      signal: controller.signal,
    })
      .then(response => response.ok)
      .catch(() => false)
      .finally(() => clearTimeout(timer));
  }

  function setupLive() {
    if (!dom.sourceTabs) return;
    if (window.LIGHT_ARM_ARTIFACT) {
      const sourceSection = dom.sourceTabs.closest('.source');
      if (sourceSection) sourceSection.hidden = true;
      return;
    }

    const httpPage = location.protocol === 'http:' || location.protocol === 'https:';
    let stored = null;
    try { stored = localStorage.getItem('light-arm-live-endpoint'); } catch (error) { /* ignore */ }
    const fallback = httpPage
      ? new URL('api/joints', location.origin + '/').href
      : 'http://192.168.127.10:8080/api/joints';
    live.endpoint = stored || fallback;
    dom.liveEndpoint.value = live.endpoint;

    // 打开即探测一次：板端在线就自动进入实时模式；离线则留在本地演示，不锁控件
    probeLiveEndpoint(live.endpoint).then(ok => {
      if (!ok || live.polling) return;
      setSourceMode('live');
      connectLive();
    });

    for (const button of dom.sourceTabs.querySelectorAll('[data-source]')) {
      button.addEventListener('click', () => setSourceMode(button.getAttribute('data-source')));
    }

    dom.liveConnectBtn.addEventListener('click', () => {
      if (live.polling) {
        stopLivePolling();
        setSourceStatus('', 'Not connected');
        setStageStatus('idle', 'Live ready');
        dom.liveRate.textContent = '—';
        dom.liveAge.textContent = 'No data';
        dom.liveHint.textContent = 'HTTP JSON endpoint from the bridge. Manual controls lock while live.';
      } else {
        connectLive();
      }
    });

    dom.liveEndpoint.addEventListener('keydown', event => {
      if (event.key === 'Enter' && !live.polling) {
        event.preventDefault();
        connectLive();
      }
    });

    setSourceStatus('', 'Local demo');
    setStageStatus('local', 'Local demo');
  }

  function deriveGripFromLive() {
    let sum = 0;
    let count = 0;
    fingerJoints.forEach((joint, index) => {
      if (!live.targets.has(joint.name)) return;
      const map = GRIPPER_MAP[joint.name] || GRIPPER_FALLBACK[index % GRIPPER_FALLBACK.length];
      const node = jointNode(joint.name);
      if (!map || !node) return;
      const span = map.open - map.closed;
      if (Math.abs(span) < 0.001) return;
      const percent = (node.angle * RAD - map.closed) / span * 100;
      sum += clamp(percent, 0, 100);
      count++;
    });
    if (count > 0) {
      gripPercent = sum / count;
      syncGripUi();
    }
  }

  function updateLivePose(dt) {
    if (live.mode !== 'live' || !live.targets.size) return;
    const easing = 1 - Math.exp(-dt * 16);
    for (const [name, target] of live.targets) {
      const node = jointNode(name);
      if (!node) continue;
      const delta = Math.atan2(Math.sin(target - node.angle), Math.cos(target - node.angle));
      if (Math.abs(delta) > 0.0008) {
        applyJointAngle(node, node.angle + delta * easing);
      } else if (node.angle !== target) {
        applyJointAngle(node, target);
      }
    }
    syncJointRows();
    deriveGripFromLive();
    needReadout = true;
  }

  function updateLiveUi(now) {
    if (live.mode !== 'live' || now - live.lastUiAt < 250) return;
    live.lastUiAt = now;
    const age = live.lastOk ? (now - live.lastOk) / 1000 : null;
    const stale = age == null || age * 1000 > LIVE_STALE_MS;

    if (!live.polling) {
      if (live.error) {
        setSourceStatus('error', 'Not connected');
        setStageStatus('error', 'Live offline');
        dom.liveAge.textContent = 'Not connected';
        dom.liveHint.textContent = live.error;
      } else {
        setSourceStatus('', 'Not connected');
        setStageStatus('idle', 'Live ready');
        dom.liveAge.textContent = 'Not connected';
      }
      return;
    }

    if (live.connected && !stale) {
      const rateText = live.rate > 0 ? live.rate.toFixed(1) + ' Hz' : 'Live';
      setSourceStatus('live', 'Live · ' + rateText);
      setStageStatus('live', 'Live · ' + rateText);
      dom.liveRate.textContent = live.rate > 0 ? '≈ ' + live.rate.toFixed(1) + ' Hz' : 'Live';
      dom.liveAge.textContent = age < 0.06 ? 'just now' : age.toFixed(1) + ' s ago';
      dom.liveHint.textContent = 'Mirroring live joint states. Manual controls are locked.';
    } else if (live.error) {
      setSourceStatus('error', 'Offline · retrying');
      setStageStatus('error', 'Live offline');
      dom.liveRate.textContent = '—';
      dom.liveAge.textContent = 'Waiting for data';
      dom.liveHint.textContent = live.error + ' Check the bridge and endpoint; retrying…';
    } else if (live.connected && stale) {
      setSourceStatus('connecting', 'Live · stale');
      setStageStatus('connecting', 'Live stale');
      dom.liveRate.textContent = '—';
      dom.liveAge.textContent = age == null ? 'No data' : age.toFixed(1) + ' s ago';
      dom.liveHint.textContent = 'The live stream has gone quiet. Waiting for new joint states…';
    } else {
      setSourceStatus('connecting', 'Connecting…');
      setStageStatus('connecting', 'Connecting');
      dom.liveRate.textContent = '—';
      dom.liveAge.textContent = 'Waiting for data';
      dom.liveHint.textContent = 'Waiting for the first joint-state frame…';
    }
  }

  function buildControls() {
    dom.joints.textContent = '';
    if (model.fingerJoints.length !== 2) {
      // No paired gripper detected; expose every revolute joint instead.
      for (const joint of model.armJoints.concat(model.fingerJoints)) {
        makeJointRow(joint, model.armJoints.indexOf(joint));
      }
    } else {
      model.armJoints.forEach((joint, index) => makeJointRow(joint, index));
    }

    dom.gripSlider.addEventListener('input', () => {
      stopAllMotion();
      clearPresetActive();
      applyGrip(parseFloat(dom.gripSlider.value));
      setMotionState('Manual');
    });

    for (const button of document.querySelectorAll('[data-grip]')) {
      button.addEventListener('click', () => {
        stopAllMotion();
        clearPresetActive();
        const target = parseFloat(button.getAttribute('data-grip'));
        animatePose(armAnglesRad().map(v => v * RAD), target, 420);
        setMotionState('Manual');
      });
    }

    dom.homeBtn.addEventListener('click', () => {
      stopAllMotion();
      clearPresetActive();
      animatePose(POSES.home.arm, POSES.home.grip, 700);
      setMotionState('Manual');
    });

    for (const button of dom.presets.querySelectorAll('[data-pose]')) {
      button.addEventListener('click', () => {
        const key = button.getAttribute('data-pose');
        const pose = POSES[key];
        if (!pose) return;
        stopAllMotion();
        clearPresetActive();
        button.classList.add('is-active');
        animatePose(pose.arm, pose.grip, 680);
        setMotionState('Manual');
      });
    }

    dom.runBtn.addEventListener('click', () => {
      if (demo) {
        stopDemo();
        setMotionState('Manual');
      } else {
        startDemo();
      }
    });

    dom.gripSlider.value = String(Math.round(gripPercent));
    syncGripUi();
    syncJointRows();

    const meta = (DATA && DATA.meta) || {};
    const linkCount = model.links.length;
    const jointCount = model.joints.length;
    dom.modelMeta.textContent = 'robot.urdf · ' + linkCount + ' links · ' + jointCount + ' joints';
    dom.meshMeta.textContent = (meta.meshCount || model.meshPaths.length) + ' STL · ' +
      Math.round((meta.triangles || 0) / 1000) + 'k tris';
  }

  // ----------------------------------------------------------------- motion

  function clearPresetActive() {
    for (const button of dom.presets.querySelectorAll('[data-pose]')) {
      button.classList.remove('is-active');
    }
  }

  function setActivePreset(name) {
    clearPresetActive();
    const button = dom.presets.querySelector('[data-pose="' + name + '"]');
    if (button) button.classList.add('is-active');
  }

  function setMotionState(label) {
    dom.motionState.textContent = label;
  }

  function stopPoseTween() {
    poseTween = null;
  }

  function stopDemo() {
    if (!demo) return;
    demo = null;
    dom.runBtn.classList.remove('is-running');
    dom.runBtn.setAttribute('aria-pressed', 'false');
    dom.runLabel.textContent = 'Run demo loop';
    const iconPlay = dom.runBtn.querySelector('.i-play');
    const iconStop = dom.runBtn.querySelector('.i-stop');
    if (iconPlay) iconPlay.hidden = false;
    if (iconStop) iconStop.hidden = true;
  }

  function stopAllMotion() {
    stopPoseTween();
    stopDemo();
  }

  function startDemo() {
    stopPoseTween();
    clearPresetActive();
    demo = {
      start: performance.now(),
      from: armAnglesRad().slice(),
      fromGrip: gripPercent,
    };
    dom.runBtn.classList.add('is-running');
    dom.runBtn.setAttribute('aria-pressed', 'true');
    dom.runLabel.textContent = 'Stop demo';
    const iconPlay = dom.runBtn.querySelector('.i-play');
    const iconStop = dom.runBtn.querySelector('.i-stop');
    if (iconPlay) iconPlay.hidden = true;
    if (iconStop) iconStop.hidden = false;
    setMotionState('Demo loop');
  }

  function updateDemo(now) {
    if (!demo) return;
    const elapsed = now - demo.start;
    const first = DEMO_KEYS[0];
    const last = DEMO_KEYS[DEMO_KEYS.length - 1];

    if (elapsed < DEMO_INTRO_MS) {
      const t = smoothstep(elapsed / DEMO_INTRO_MS);
      for (let i = 0; i < armJoints.length; i++) {
        const node = jointNode(armJoints[i].name);
        if (node) {
          const fromRad = demo.from[i] || 0;
          const toRad = (first.arm[i] || 0) * DEG;
          applyJointAngle(node, lerp(fromRad, toRad, t));
        }
      }
      applyGrip(lerp(demo.fromGrip, first.grip, t));
      syncJointRows();
      return;
    }

    const cycle = last.t || 1;
    let t = ((elapsed - DEMO_INTRO_MS) / 1000) % cycle;
    if (t < 0) t += cycle;

    let i = 0;
    while (i < DEMO_KEYS.length - 1 && t >= DEMO_KEYS[i + 1].t) i++;
    const a = DEMO_KEYS[i];
    const b = DEMO_KEYS[Math.min(i + 1, DEMO_KEYS.length - 1)];
    const span = Math.max(0.0001, b.t - a.t);
    const u = smoothstep((t - a.t) / span);

    for (let k = 0; k < armJoints.length; k++) {
      const node = jointNode(armJoints[k].name);
      if (node) {
        const av = (a.arm[k] !== undefined ? a.arm[k] : 0) * DEG;
        const bv = (b.arm[k] !== undefined ? b.arm[k] : 0) * DEG;
        applyJointAngle(node, lerp(av, bv, u));
      }
    }
    applyGrip(lerp(a.grip, b.grip, u));
    syncJointRows();
  }

  function animatePose(armDegrees, gripTarget, duration) {
    stopDemo();
    poseTween = {
      start: performance.now(),
      duration: Math.max(1, duration),
      fromArm: armAnglesRad(),
      toArm: armDegrees.map(v => v * DEG),
      fromGrip: gripPercent,
      toGrip: gripTarget,
    };
  }

  function updatePoseTween(now) {
    if (!poseTween) return;
    const t = clamp((now - poseTween.start) / poseTween.duration, 0, 1);
    const u = easeInOutCubic(t);
    for (let i = 0; i < armJoints.length; i++) {
      const node = jointNode(armJoints[i].name);
      if (node) {
        const from = poseTween.fromArm[i] || 0;
        const to = poseTween.toArm[i] !== undefined ? poseTween.toArm[i] : from;
        applyJointAngle(node, lerp(from, to, u));
      }
    }
    applyGrip(lerp(poseTween.fromGrip, poseTween.toGrip, u));
    syncJointRows();
    if (t >= 1) poseTween = null;
  }

  // ---------------------------------------------------------------- readout

  function updateReadout() {
    if (!tcpAnchor || !robotRoot) return;
    robotRoot.updateMatrixWorld(true);
    const world = new THREE.Vector3();
    tcpAnchor.getWorldPosition(world);
    dom.tcpX.textContent = formatCm(world.x);
    dom.tcpY.textContent = formatCm(world.y);
    dom.tcpZ.textContent = formatCm(world.z);
    needReadout = false;
  }

  // -------------------------------------------------------------- camera UI

  function setViewActive(view) {
    currentView = view;
    for (const button of document.querySelectorAll('[data-view]')) {
      button.classList.toggle('is-active', button.getAttribute('data-view') === view);
    }
  }

  function flyToView(viewName) {
    const view = VIEWS[viewName];
    if (!view) return;
    setViewActive(viewName);
    camTween = {
      start: performance.now(),
      duration: 650,
      fromPos: camera.position.clone(),
      toPos: view.pos.clone(),
      fromTarget: controls.target.clone(),
      toTarget: view.target.clone(),
    };
  }

  function updateCameraTween(now) {
    if (!camTween) return;
    const t = clamp((now - camTween.start) / camTween.duration, 0, 1);
    const u = easeInOutCubic(t);
    camera.position.lerpVectors(camTween.fromPos, camTween.toPos, u);
    controls.target.lerpVectors(camTween.fromTarget, camTween.toTarget, u);
    if (t >= 1) camTween = null;
  }

  function setupViewButtons() {
    for (const button of document.querySelectorAll('[data-view]')) {
      button.addEventListener('click', () => flyToView(button.getAttribute('data-view')));
    }
    dom.axesBtn.addEventListener('click', () => {
      axesOn = !axesOn;
      dom.axesBtn.setAttribute('aria-pressed', String(axesOn));
      for (const node of jointNodes.values()) {
        if (node.gizmo) node.gizmo.visible = axesOn;
      }
    });
    dom.stage.addEventListener('dblclick', event => {
      if (event.target === dom.canvas) flyToView('iso');
    });
    setViewActive('iso');
  }

  function drawGizmo() {
    const canvas = dom.gizmo;
    if (!canvas) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const size = 88;
    if (canvas.width !== Math.round(size * dpr)) {
      canvas.width = Math.round(size * dpr);
      canvas.height = Math.round(size * dpr);
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, size, size);

    const cx = size / 2;
    const cy = size / 2;
    const radius = 27;

    ctx.beginPath();
    ctx.arc(cx, cy, 35, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(9,12,15,0.32)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,0.1)';
    ctx.lineWidth = 1;
    ctx.stroke();

    camera.updateMatrixWorld();
    const m = camera.matrixWorldInverse.elements;
    const axes = [
      { v: [1, 0, 0], color: '#e0795f', label: 'X' },
      { v: [0, 1, 0], color: '#7ab88d', label: 'Y' },
      { v: [0, 0, 1], color: '#7ea6d6', label: 'Z' },
    ];
    const projected = axes.map(axis => {
      const [x, y, z] = axis.v;
      const vx = m[0] * x + m[4] * y + m[8] * z;
      const vy = m[1] * x + m[5] * y + m[9] * z;
      const vz = m[2] * x + m[6] * y + m[10] * z;
      return {
        x: cx + vx * radius,
        y: cy - vy * radius,
        z: vz,
        color: axis.color,
        label: axis.label,
      };
    }).sort((a, b) => a.z - b.z);

    ctx.lineCap = 'round';
    for (const point of projected) {
      const negative = point.z < -0.05;
      ctx.globalAlpha = negative ? 0.35 : 0.95;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(point.x, point.y);
      ctx.strokeStyle = point.color;
      ctx.lineWidth = 1.8;
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(point.x, point.y, 2.2, 0, Math.PI * 2);
      ctx.fillStyle = point.color;
      ctx.fill();

      const dx = point.x - cx;
      const dy = point.y - cy;
      const len = Math.hypot(dx, dy) || 1;
      const lx = cx + (dx / len) * (radius + 8);
      const ly = cy + (dy / len) * (radius + 8);
      ctx.font = '600 10px "Cascadia Mono", Consolas, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillStyle = point.color;
      ctx.fillText(point.label, lx, ly);
    }
    ctx.globalAlpha = 1;
  }

  // ------------------------------------------------------------------- loop

  function tick(now) {
    if (disposed) return;
    requestAnimationFrame(tick);
    const dt = lastTickTime ? Math.min(0.1, (now - lastTickTime) / 1000) : 0.016;
    lastTickTime = now;
    updatePoseTween(now);
    updateDemo(now);
    if (live.mode === 'live') updateLivePose(dt);
    updateCameraTween(now);
    controls.update();
    if (needReadout) updateReadout();
    if (live.mode === 'live') updateLiveUi(now);
    drawGizmo();
    renderer.render(scene, camera);
  }

  // ------------------------------------------------------------------- errors

  function showFatal(message) {
    if (!dom.loader) return;
    dom.loader.classList.remove('is-done');
    dom.loader.classList.add('is-error');
    dom.loader.setAttribute('aria-hidden', 'false');
    dom.loadStatus.textContent = message;
    dom.loadBar.style.width = '100%';
    dom.loadBar.style.background = '#e2603f';
    const title = dom.loader.querySelector('.load-title');
    if (title) title.textContent = 'Could not start the viewer';
  }

  // -------------------------------------------------------------------- boot

  function applyInitialPose() {
    setArmDegrees(POSES.ready.arm);
    applyGrip(POSES.ready.grip);
    setActivePreset('ready');
    setMotionState('Manual');
    updateReadout();
  }

  async function init() {
    setupTheme();
    if (!DATA) throw new Error('robot_data.js is missing. Run build_assets.js, then reload.');
    model = parseUrdf(DATA.urdf);
    armJoints = model.armJoints;
    fingerJoints = model.fingerJoints;
    initScene();
    const visuals = buildRobot();
    buildControls();
    setupLive();
    setupViewButtons();
    applyInitialPose();
    requestAnimationFrame(tick);
    await loadMeshes(visuals);

    // Debug / automation hook (used by the screenshot harness).
    window.__lightArm = {
      setJointDegrees(name, deg) {
        const node = jointNode(name);
        if (node) {
          applyJointAngle(node, deg * DEG);
          if (jointRows.has(name)) syncJointRow(jointRows.get(name));
          if (model.fingerJoints.some(j => j.name === name)) syncGripUi();
          setMotionState('Manual');
        }
      },
      setArm(degrees) { setArmDegrees(degrees); },
      setGrip: applyGrip,
      setPose(name) {
        const pose = POSES[name];
        if (pose) { stopAllMotion(); setArmDegrees(pose.arm); applyGrip(pose.grip); setMotionState('Manual'); }
      },
      setView: flyToView,
      toggleAxes() {
        axesOn = !axesOn;
        dom.axesBtn.setAttribute('aria-pressed', String(axesOn));
        for (const node of jointNodes.values()) if (node.gizmo) node.gizmo.visible = axesOn;
      },
      camera,
      controls,
      scene,
      model,
      ready: true,
    };
    document.documentElement.setAttribute('data-ready', 'true');
  }

  init().catch(error => {
    console.error(error);
    showFatal(error && error.message ? error.message : String(error));
  });
})();

/* 关节控制模式 — 松开滑块后由 arm_ctrl 服务按七段插值下发目标角 */
(function () {
  'use strict';

  const ARM = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4', 'Joint_5'];
  const IDS = [1, 2, 3, 4, 5];
  const el = id => document.getElementById(id);
  const toggle = el('ctrlToggle');
  const jointsBox = el('joints');
  const stateEl = el('ctrlState');
  const cfgEl = el('ctrlConfig');
  const statusEl = el('ctrlStatus');
  if (!toggle || !jointsBox || !statusEl) return;

  const ctrl = { on: false, timer: null };

  function base() {
    const raw = el('liveEndpoint') && el('liveEndpoint').value.trim();
    if (raw) {
      try { return new URL(raw, document.baseURI).origin; } catch (error) { /* fall through */ }
    }
    return location.origin;
  }

  async function call(path, payload) {
    const options = { cache: 'no-store' };
    if (payload !== undefined) {
      options.method = 'POST';
      options.headers = { 'Content-Type': 'application/json' };
      options.body = JSON.stringify(payload);
    }
    const res = await fetch(base() + path, options);
    const text = await res.text();
    let data = null;
    try { data = JSON.parse(text); } catch (error) { /* ignore */ }
    if (!res.ok) throw new Error((data && data.error) || ('HTTP ' + res.status));
    return data;
  }

  function render(st) {
    if (!st) return;
    const enabled = st.enabled || {};
    const on = IDS.filter(i => enabled[String(i)]).length;
    const parts = ['使能 ' + on + '/5'];
    if (st.moving) {
      parts.push('运动中 ' + (st.joint || '') + ' → ' + (st.target_deg != null ? Number(st.target_deg).toFixed(2) : '?'));
    } else if (st.joint) {
      parts.push('空闲 上次 ' + st.joint + ' ' + (st.target_deg != null ? Number(st.target_deg).toFixed(2) : ''));
    }
    parts.push('pts ' + (st.sent || 0) + '/' + (st.samples || 0));
    if (st.error) parts.push('错误: ' + st.error);
    if (st.params) {
      parts.push('mode=' + st.params.mode + ' acc=' + st.params.acc + ' speed=' + st.params.speed + ' 力矩=' + st.params.torque_limit);
    }
    statusEl.textContent = parts.join(' · ');
  }

  async function refresh() {
    try { render(await call('/arm_ctrl/state')); } catch (error) {
      statusEl.textContent = '状态读取失败: ' + error.message;
    }
  }

  async function act(path, payload, label) {
    try { await call(path, payload); await refresh(); } catch (error) {
      statusEl.textContent = label + '失败: ' + error.message;
    }
  }

  function setOn(on) {
    ctrl.on = on;
    window.__armCtrlMode = on;
    for (const button of toggle.querySelectorAll('[data-ctrl]')) {
      const active = (button.getAttribute('data-ctrl') === 'on') === on;
      button.classList.toggle('is-active', active);
      button.setAttribute('aria-pressed', String(active));
    }
    stateEl.textContent = on ? '开启' : '关闭';
    cfgEl.hidden = !on;
    if (window.__viewerLock) window.__viewerLock.set(on ? false : window.__viewerLock.isLive());
    if (ctrl.timer) { clearInterval(ctrl.timer); ctrl.timer = null; }
    if (on) { refresh(); ctrl.timer = setInterval(refresh, 700); }
  }

  toggle.addEventListener('click', event => {
    const button = event.target.closest('[data-ctrl]');
    if (button) setOn(button.getAttribute('data-ctrl') === 'on');
  });

  el('ctrlEnableBtn').addEventListener('click', () => act('/arm_ctrl/enable', { ids: IDS, on: true }, '使能'));
  el('ctrlDisableBtn').addEventListener('click', () => act('/arm_ctrl/enable', { ids: IDS, on: false }, '去使能'));
  el('ctrlStopBtn').addEventListener('click', () => act('/arm_ctrl/stop', {}, '停止'));

  // 只在松开滑块（change）时下发运动指令，拖动过程仅改预览
  jointsBox.addEventListener('change', event => {
    const input = event.target;
    if (!ctrl.on || !input || input.type !== 'range') return;
    const match = /^joint-(Joint_\d+)$/.exec(input.id || '');
    if (!match || ARM.indexOf(match[1]) < 0) return;
    const deg = parseFloat(input.value);
    if (!Number.isFinite(deg)) return;
    act('/arm_ctrl/move', { joint: match[1], deg: deg }, '运动');
  });
})();
