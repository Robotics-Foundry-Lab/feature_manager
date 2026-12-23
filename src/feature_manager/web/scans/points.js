// Point clouds for the 3D Scans tab: reads the binary PLY of the PC pipeline (NVBLOX dots) and
// draws it as round dots of a size in metres, coloured by photo, height or plain, with Eye-Dome
// Lighting: a screen pass that darkens each pixel by how much its neighbours are in front of it,
// so surfaces and edges read without normals. Also picks the point under the mouse.

import * as THREE from 'three';

const PLY_SIZES = {
  char: 1, uchar: 1, int8: 1, uint8: 1, short: 2, ushort: 2, int16: 2, uint16: 2,
  int: 4, uint: 4, int32: 4, uint32: 4, float: 4, float32: 4, double: 8, float64: 8,
};
const PLY_READ = {
  char: 'getInt8', int8: 'getInt8', uchar: 'getUint8', uint8: 'getUint8',
  short: 'getInt16', int16: 'getInt16', ushort: 'getUint16', uint16: 'getUint16',
  int: 'getInt32', int32: 'getInt32', uint: 'getUint32', uint32: 'getUint32',
  float: 'getFloat32', float32: 'getFloat32', double: 'getFloat64', float64: 'getFloat64',
};

// Binary little-endian PLY with a vertex element: x y z (float or double) and optionally
// red green blue (uchar, or float 0..1). Returns positions (Float32Array) and colours (Uint8Array).
export function parsePly(bytes) {
  const head = new TextDecoder().decode(bytes.subarray(0, Math.min(bytes.length, 65536)));
  const end = head.indexOf('end_header');
  if (!head.startsWith('ply') || end < 0) throw new Error('Not a PLY file');
  const dataStart = head.indexOf('\n', end) + 1;
  let element = null;
  let count = 0;
  const props = [];
  let before = 0; // bytes of elements before the vertices: not supported, only counted to refuse
  for (const raw of head.slice(0, end).split('\n')) {
    const w = raw.trim().split(/\s+/);
    if (w[0] === 'format' && w[1] !== 'binary_little_endian') throw new Error(`PLY format ${w[1]} is not supported`);
    if (w[0] === 'element') {
      element = w[1];
      if (element === 'vertex') count = Number(w[2]);
      else if (!props.length) before += Number(w[2]);
    }
    if (w[0] === 'property' && element === 'vertex') {
      if (w[1] === 'list') throw new Error('PLY vertex lists are not supported');
      props.push({ type: w[1], name: w[2] });
    }
  }
  if (before) throw new Error('PLY files with other elements before the vertices are not supported');
  let stride = 0;
  for (const p of props) {
    if (!PLY_SIZES[p.type]) throw new Error(`PLY type ${p.type} is not supported`);
    p.offset = stride;
    stride += PLY_SIZES[p.type];
  }
  const find = (name) => props.find((p) => p.name === name);
  const [px, py, pz] = ['x', 'y', 'z'].map(find);
  if (!px || !py || !pz) throw new Error('The PLY file has no x y z');
  if (bytes.length < dataStart + count * stride) throw new Error('The PLY file is cut off');
  const view = new DataView(bytes.buffer, bytes.byteOffset + dataStart, count * stride);
  const positions = new Float32Array(count * 3);
  const colors = new Uint8Array(count * 3);
  const rgb = ['red', 'green', 'blue'].map(find);
  const fast = stride === 15 && px.type === 'float' && px.offset === 0 && py.offset === 4 && pz.offset === 8
    && rgb.every((c, i) => c && c.type === 'uchar' && c.offset === 12 + i);
  if (fast) {
    // the pipeline's layout: float x y z, uchar r g b
    for (let i = 0, o = 0; i < count; i++, o += 15) {
      positions[3 * i] = view.getFloat32(o, true);
      positions[3 * i + 1] = view.getFloat32(o + 4, true);
      positions[3 * i + 2] = view.getFloat32(o + 8, true);
      colors[3 * i] = view.getUint8(o + 12);
      colors[3 * i + 1] = view.getUint8(o + 13);
      colors[3 * i + 2] = view.getUint8(o + 14);
    }
  } else {
    const get = (p) => {
      const fn = view[PLY_READ[p.type]].bind(view);
      return (o) => fn(o + p.offset, true);
    };
    const [gx, gy, gz] = [px, py, pz].map(get);
    const gc = rgb.every(Boolean) ? rgb.map(get) : null;
    const scale = gc && rgb[0].type.startsWith('float') ? 255 : 1;
    for (let i = 0, o = 0; i < count; i++, o += stride) {
      positions[3 * i] = gx(o);
      positions[3 * i + 1] = gy(o);
      positions[3 * i + 2] = gz(o);
      for (let c = 0; c < 3; c++) colors[3 * i + c] = gc ? gc[c](o) * scale : 200;
    }
  }
  return { positions, colors, count };
}

// Random order, so that "points shown" below 100 % thins out the whole model evenly
export function shuffle({ positions, colors, count }) {
  let s = 0x9e3779b9;
  const random = () => {
    s ^= s << 13; s ^= s >>> 17; s ^= s << 5;
    return (s >>> 0) / 4294967296;
  };
  for (let i = count - 1; i > 0; i--) {
    const j = Math.floor(random() * (i + 1));
    for (let c = 0; c < 3; c++) {
      const a = 3 * i + c;
      const b = 3 * j + c;
      const p = positions[a]; positions[a] = positions[b]; positions[b] = p;
      const q = colors[a]; colors[a] = colors[b]; colors[b] = q;
    }
  }
}

export const COLOR_MODES = { photo: 0, height: 1, plain: 2 };

const POINT_VERTEX = /* glsl */ `
  attribute vec3 rgb;
  uniform float uSize;     // dot diameter in m
  uniform float uScale;    // pixels per m at 1 m distance
  uniform float uMinPx;
  uniform int uMode;       // 0 photo, 1 height, 2 plain
  uniform vec2 uRamp;      // heights of the colour ramp
  uniform vec2 uClip;      // visible heights
  varying vec3 vColor;

  // Turbo colour map (Google), polynomial approximation
  vec3 turbo(float x) {
    x = clamp(x, 0.0, 1.0);
    vec4 v4 = vec4(1.0, x, x * x, x * x * x);
    vec2 v2 = v4.zw * v4.z;
    return vec3(
      dot(v4, vec4(0.13572138, 4.61539260, -42.66032258, 132.13108234)) + dot(v2, vec2(-152.94239396, 59.28637943)),
      dot(v4, vec4(0.09140261, 2.19418839, 4.84296658, -14.18503333)) + dot(v2, vec2(4.27729857, 2.82956604)),
      dot(v4, vec4(0.10667330, 12.64194608, -60.58204836, 110.36276771)) + dot(v2, vec2(-89.90310912, 27.34824973)));
  }

  void main() {
    vec4 world = modelMatrix * vec4(position, 1.0);
    if (world.z < uClip.x || world.z > uClip.y) {
      gl_Position = vec4(2.0, 2.0, 2.0, 1.0);  // outside the view: dropped
      gl_PointSize = 0.0;
      return;
    }
    vec4 mv = viewMatrix * world;
    gl_Position = projectionMatrix * mv;
    gl_PointSize = clamp(uSize * uScale / max(-mv.z, 1e-3), uMinPx, 96.0);
    if (uMode == 1) vColor = turbo((world.z - uRamp.x) / max(uRamp.y - uRamp.x, 1e-3));
    else if (uMode == 2) vColor = vec3(0.86);
    else vColor = rgb;
  }`;

const POINT_FRAGMENT = /* glsl */ `
  varying vec3 vColor;
  void main() {
    vec2 c = gl_PointCoord * 2.0 - 1.0;
    if (dot(c, c) > 1.0) discard;
    gl_FragColor = vec4(vColor, 1.0);
  }`;

const EDL_FRAGMENT = /* glsl */ `
  uniform sampler2D tColor;
  uniform sampler2D tDepth;
  uniform vec2 uTexel;
  uniform float uNear;
  uniform float uFar;
  uniform float uStrength;
  uniform float uRadius;
  uniform float uDot;      // dot size in m: depth steps smaller than this are the dots themselves
  uniform vec3 uBackground;
  varying vec2 vUv;

  float linearDepth(float d) {
    float z = d * 2.0 - 1.0;
    return 2.0 * uNear * uFar / (uFar + uNear - z * (uFar - uNear));
  }

  float logDepth(vec2 uv) {
    float d = texture2D(tDepth, uv).x;
    if (d >= 1.0) return log2(uFar);  // background counts as far away: outlines the silhouette
    return log2(linearDepth(d));
  }

  void main() {
    float d = texture2D(tDepth, vUv).x;
    if (d >= 1.0) {
      gl_FragColor = vec4(uBackground, 1.0);
      return;
    }
    float center = logDepth(vUv);
    // Overlapping dots of one surface lie up to about a dot apart in depth: without this margin
    // every dot gets its own outline. log2(1 + s / z) is about 1.44 s / z.
    float margin = 1.44 * 1.5 * uDot / linearDepth(d);
    float sum = 0.0;
    for (int i = 0; i < 8; i++) {
      float a = float(i) * 0.78539816;
      vec2 offset = vec2(cos(a), sin(a)) * uRadius * uTexel;
      sum += max(0.0, center - logDepth(vUv + offset) - margin);
    }
    float shade = exp(-sum / 8.0 * 300.0 * uStrength);
    gl_FragColor = vec4(texture2D(tColor, vUv).rgb * shade, 1.0);
  }`;

export class PointCloud {
  constructor({ positions, colors, count }) {
    this.positions = positions;
    this.count = count;
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute('rgb', new THREE.BufferAttribute(colors, 3, true));
    geometry.computeBoundingBox();
    geometry.computeBoundingSphere();
    this.material = new THREE.ShaderMaterial({
      vertexShader: POINT_VERTEX,
      fragmentShader: POINT_FRAGMENT,
      uniforms: {
        uSize: { value: 0.025 },
        uScale: { value: 500 },
        uMinPx: { value: 1.5 },
        uMode: { value: 0 },
        uRamp: { value: new THREE.Vector2(0, 2.5) },
        uClip: { value: new THREE.Vector2(-1e9, 1e9) },
      },
    });
    this.object = new THREE.Points(geometry, this.material);
    this.object.frustumCulled = false;
    this.shown = count;
  }

  get box() { return this.object.geometry.boundingBox; }

  set size(m) { this.material.uniforms.uSize.value = m; }
  get size() { return this.material.uniforms.uSize.value; }
  set mode(name) { this.material.uniforms.uMode.value = COLOR_MODES[name] ?? 0; }
  setRamp(lo, hi) { this.material.uniforms.uRamp.value.set(lo, hi); }
  setClip(lo, hi) { this.material.uniforms.uClip.value.set(lo, hi); }
  get clip() { return this.material.uniforms.uClip.value; }

  // fraction of the (shuffled) points to draw
  setShown(fraction) {
    this.shown = Math.max(1, Math.round(this.count * fraction));
    this.object.geometry.setDrawRange(0, this.shown);
  }

  // per frame: dot size in pixels depends on the canvas height and the field of view
  updateScale(camera, bufferHeight, pixelRatio) {
    this.material.uniforms.uScale.value = bufferHeight / (2 * Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2));
    this.material.uniforms.uMinPx.value = 1.5 * pixelRatio;
  }

  // The visible point closest to the camera within its own radius (at least minPx) of the
  // pixel (x, y) in CSS pixels of a canvas of width x height. null: none.
  pick(camera, x, y, width, height, minPx = 5) {
    camera.updateMatrixWorld();
    const m = new THREE.Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse).elements;
    const p = this.positions;
    const { x: lo, y: hi } = this.clip;
    const perMetre = height / (2 * Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2)) * this.size / 2;
    let best = -1;
    let bestW = Infinity;
    for (let i = 0; i < this.shown; i++) {
      const px = p[3 * i];
      const py = p[3 * i + 1];
      const pz = p[3 * i + 2];
      if (pz < lo || pz > hi) continue;
      const w = m[3] * px + m[7] * py + m[11] * pz + m[15];
      if (w < camera.near || w >= bestW) continue;
      const sx = ((m[0] * px + m[4] * py + m[8] * pz + m[12]) / w * 0.5 + 0.5) * width;
      const sy = (0.5 - (m[1] * px + m[5] * py + m[9] * pz + m[13]) / w * 0.5) * height;
      const r = Math.max(minPx, perMetre / w);
      const dx = sx - x;
      const dy = sy - y;
      if (dx * dx + dy * dy <= r * r) {
        best = i;
        bestW = w;
      }
    }
    return best < 0 ? null : new THREE.Vector3(p[3 * best], p[3 * best + 1], p[3 * best + 2]);
  }

  dispose() {
    this.object.geometry.dispose();
    this.material.dispose();
  }
}

// Draws a scene into a target with a depth texture, then onto the screen with EDL shading.
// Colours pass through unchanged: the photo colours are sRGB bytes already.
export class EdlPass {
  constructor(renderer) {
    this.renderer = renderer;
    this.target = new THREE.WebGLRenderTarget(1, 1, {
      minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter,
      depthTexture: new THREE.DepthTexture(1, 1),
    });
    this.material = new THREE.ShaderMaterial({
      vertexShader: 'varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }',
      fragmentShader: EDL_FRAGMENT,
      uniforms: {
        tColor: { value: this.target.texture },
        tDepth: { value: this.target.depthTexture },
        uTexel: { value: new THREE.Vector2(1, 1) },
        uNear: { value: 0.02 },
        uFar: { value: 500 },
        uStrength: { value: 1 },
        uRadius: { value: 1.4 },
        uDot: { value: 0.02 },
        uBackground: { value: new THREE.Vector3() },
      },
      depthTest: false,
      depthWrite: false,
    });
    this.quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), this.material);
    this.quad.frustumCulled = false;
    this.quadScene = new THREE.Scene();
    this.quadScene.add(this.quad);
    this.quadCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
    this.size = new THREE.Vector2();
  }

  set strength(value) { this.material.uniforms.uStrength.value = value; }
  set dotSize(m) { this.material.uniforms.uDot.value = m; }

  // background as sRGB hex, written as it is (no colour management in this pass)
  set background(hex) {
    this.material.uniforms.uBackground.value.set(((hex >> 16) & 255) / 255, ((hex >> 8) & 255) / 255, (hex & 255) / 255);
  }

  render(scene, camera) {
    const r = this.renderer;
    r.getDrawingBufferSize(this.size);
    if (this.target.width !== this.size.x || this.target.height !== this.size.y) {
      this.target.setSize(this.size.x, this.size.y);
    }
    const u = this.material.uniforms;
    u.uTexel.value.set(1 / this.size.x, 1 / this.size.y);
    u.uNear.value = camera.near;
    u.uFar.value = camera.far;
    // the radius in pixels grows with the pixel ratio, so outlines look alike on all screens
    u.uRadius.value = 1.4 * Math.max(1, r.getPixelRatio());
    r.setRenderTarget(this.target);
    r.render(scene, camera);
    r.setRenderTarget(null);
    r.render(this.quadScene, this.quadCamera);
  }

  dispose() {
    this.target.dispose();
    this.material.dispose();
    this.quad.geometry.dispose();
  }
}
