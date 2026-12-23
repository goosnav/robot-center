import * as T from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import {
  $,
  input,
  pressed,
  show,
  set,
  num,
  type Profile,
  type ModelKey,
  type Frame,
  type Pose,
  type Side,
  type World,
  type Obstacle,
  type Page,
  type Body,
} from "./model";

type Part = T.Mesh<T.BufferGeometry, T.MeshStandardMaterial>;
const trailSize = 300;
function marker(driven: boolean, position: T.Vector3, axis: T.Vector3) {
  const joint = new T.Mesh(
    new T.CylinderGeometry(0.004, 0.004, 0.024, 20),
    new T.MeshBasicMaterial({
      color: driven ? 0xe55322 : 0x1485bb,
      depthTest: false,
      transparent: true,
      opacity: 0.88,
    }),
  );
  joint.renderOrder = 4;
  joint.position.copy(position);
  joint.quaternion.setFromUnitVectors(new T.Vector3(0, 1, 0), axis.normalize());
  joint.userData.joint = true;
  return joint;
}
const Z = new T.Vector3(0, 0, 1);
const viewPositions: Record<string, number[]> = {
  orbit: [0.78, -1, 0.49],
  left: [0, 1, 0.02],
  right: [0, -1, 0.02],
  front: [1, 0, 0.02],
  top: [0, -0.0001, 1],
};
export function applyPose(part: T.Object3D, [x, y, z, w, i, j, k]: Pose) {
  part.position.set(x, y, z);
  part.quaternion.set(i, j, k, w);
}
export function clearGroup(group: T.Object3D) {
  group.traverse((obj) => {
    if (obj instanceof T.Mesh || obj instanceof T.Line) {
      obj.geometry.dispose();
      for (const material of [obj.material].flat()) material.dispose();
    }
  });
  group.clear();
}
function flatGrid() {
  const geometry = new T.PlaneGeometry(50, 50);
  const material = new T.ShaderMaterial({
    transparent: true,
    depthWrite: false,
    uniforms: { origin: { value: new T.Vector2() }, extent: { value: 1 } },
    vertexShader: `varying vec2 ground;void main(){ground=position.xy;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}`,
    fragmentShader: `varying vec2 ground;uniform vec2 origin;uniform float extent;
 float grid(float size) {
 vec2 coord=ground/size;
 vec2 edge=abs(fract(coord-.5)-.5)/fwidth(coord);
 return 1.-min(min(edge.x,edge.y),1.);
 }
 void main(){
 float shade=grid(.05)*.16+grid(.25)*.21;
 shade*=1.-smoothstep(.20,1.18,length(ground-origin)/extent);
 gl_FragColor=vec4(.38,.49,.51,shade);
 }`,
  });
  const mesh = new T.Mesh(geometry, material);
  mesh.position.z = 0.00015;
  return mesh;
}
function obstacleMesh(o: Obstacle, i: number) {
  const geometry = new T.BoxGeometry(o.w, o.d, o.h);
  const coords = geometry.attributes.position;
  if (o.kind === "ramp") {
    for (let v = 0; v < coords.count; v++) if (coords.getX(v) < 0) coords.setZ(v, -o.h * 0.5);
    geometry.computeVertexNormals();
  }
  const mesh = new T.Mesh(
    geometry,
    new T.MeshStandardMaterial({
      color: o.kind === "ramp" ? 0xa47b43 : 0x6294af,
      metalness: 0.1,
      roughness: 0.72,
    }),
  );
  mesh.position.set(o.x, o.y, o.h * 0.5);
  mesh.rotation.z = o.yaw;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  mesh.add(
    new T.LineSegments(new T.EdgesGeometry(geometry), new T.LineBasicMaterial({ color: 0x25323a })),
  );
  mesh.userData.index = i;
  return mesh;
}
export class Viewport {
  scene = new T.Scene();
  floor = flatGrid();
  camera = new T.OrthographicCamera(-0.5, 0.5, 0.5, -0.5, 0.002, 80);
  renderer = new T.WebGLRenderer({ antialias: true, alpha: false });
  controls: OrbitControls;
  group = new T.Group();
  obstacles = new T.Group();
  parts = new Map<string, Part>();
  profile?: Profile;
  side: Side = "center";
  page: Page | "design" = "home";
  exploded = 0;
  selected = -1;
  spin = false;
  wire = false;
  follow = true;
  showJoints = true;
  yaw = 0;
  designBounds?: T.Box3;
  scaleUnit: "mm" | "in" = "mm";
  beforeRender?: (time: number) => void;
  onRender?: () => void;
  onDesignDisplay?: () => void;
  showPaths = true;
  private paths = new Map<string, T.Line<T.BufferGeometry, T.LineBasicMaterial>>();
  direction = new T.Vector3().fromArray(viewPositions.orbit).normalize();
  size = 0.5;
  anchor = new T.Vector3();
  lastAnchor = new T.Vector3();
  initialCenter = new T.Vector3();
  highlight = "";
  sun = new T.DirectionalLight(0xfffaed, 2.25);
  renderPending = true;
  private age = 0;
  private lastTime = 0;
  private drag?: { id: number; x: number; y: number; offset: T.Vector3 };
  onPick: (body: string) => void = () => {};
  onObstacle: (i: number, x: number, y: number, last: boolean) => void = () => {};
  onCamera: () => void = () => {};
  constructor() {
    const holder = $("viewport");
    const { renderer, camera, scene, sun } = this;
    scene.background = new T.Color(0xfafaf8);
    renderer.shadowMap.enabled = true;
    // Orbiting the camera leaves the light, assembly and floor in place.
    renderer.shadowMap.autoUpdate = false;
    renderer.shadowMap.type = T.PCFSoftShadowMap;
    renderer.domElement.ariaLabel = "3D robot assembly";
    renderer.domElement.tabIndex = 0;
    holder.prepend(renderer.domElement);
    camera.up.copy(Z);
    this.controls = new OrbitControls(camera, renderer.domElement);
    this.controls.enableDamping = false;
    this.controls.minZoom = 0.06;
    this.controls.maxZoom = 18;
    this.controls.zoomToCursor = true;
    this.controls.addEventListener("start", () => {
      this.rotate(false);
      this.onCamera();
    });
    this.controls.addEventListener("change", () => (this.renderPending = true));
    new ResizeObserver(() => this.resize()).observe(holder);
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    scene.add(this.group, this.obstacles, this.floor);
    const ground = new T.Mesh(
      new T.PlaneGeometry(50, 50),
      new T.ShadowMaterial({
        opacity: 0.19,
        depthWrite: false,
        polygonOffset: true,
        polygonOffsetFactor: 2,
        polygonOffsetUnits: 2,
      }),
    );
    ground.receiveShadow = true;
    ground.renderOrder = 1;
    scene.add(ground);
    const ambient = new T.HemisphereLight(0xeaf2ff, 0xd1c9be, 1.63);
    ambient.position.set(0, 0, 1);
    const fill = new T.DirectionalLight(0xf0f7ff, 1.12);
    fill.position.set(-1, -2, 1.1);
    const rim = new T.DirectionalLight(0xfffffc, 1.55);
    rim.position.set(-2, 1, 1.1);
    sun.position.set(1.6, 1.2, 3);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, {
      near: 0.1,
      far: 8,
      left: -0.63,
      right: 0.63,
      top: 0.63,
      bottom: -0.63,
    });
    sun.shadow.bias = -0.00022;
    sun.shadow.normalBias = 0.00045;
    scene.add(sun, sun.target, ambient, fill, rim);
    this.events();
    this.resize();
    requestAnimationFrame(this.animate);
  }
  private resize() {
    const w = $("viewport").clientWidth,
      h = $("viewport").clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h);
    const height = this.size * Math.max(1, h / w);
    const width = (height * w) / h;
    Object.assign(this.camera, {
      left: -width / 2,
      right: width / 2,
      top: height / 2,
      bottom: -height / 2,
    });
    this.camera.updateProjectionMatrix();
    this.renderPending = true;
  }
  private animate = (time: number) => {
    requestAnimationFrame(this.animate);
    if (document.hidden) return;
    this.beforeRender?.(time);
    const dt = Math.min((time - this.lastTime) / 1000, 0.05);
    this.lastTime = time;
    if (this.spin) {
      const p = this.camera.position,
        target = this.controls.target;
      p.sub(target)
        .applyAxisAngle(Z, dt * 0.205)
        .add(target);
      this.controls.update();
      this.renderPending = true;
    }
    if (!this.renderPending) return;
    this.renderPending = false;
    this.floor.material.uniforms.origin.value.set(this.controls.target.x, this.controls.target.y);
    this.floor.material.uniforms.extent.value = this.size / this.camera.zoom;
    this.renderer.render(this.scene, this.camera);
    this.updateGuides();
    this.onRender?.();
  };
  private updateGuides() {
    const projected = new T.Quaternion().copy(this.camera.quaternion).invert();
    // Project the chassis forward vector into screen coordinates as the user orbits.
    const fwd = new T.Vector3(Math.cos(this.yaw), Math.sin(this.yaw), 0).applyQuaternion(projected);
    const headOn = Math.hypot(fwd.x, fwd.y) < 0.1;
    if ($("heading-pointer")) {
      const arrow = $("heading-pointer");
      arrow.style.transform = "rotate(" + Math.atan2(-fwd.y, fwd.x) + "rad)";
      arrow.toggleAttribute("hidden", headOn);
      $("heading-axis").toggleAttribute("hidden", !headOn);
      $("heading-in").toggleAttribute("hidden", fwd.z <= 0);
      $("heading-out").toggleAttribute("hidden", fwd.z > 0);
      set(
        "heading-label",
        this.page === "simulate" ? num((this.yaw * 180) / Math.PI, 0) + "°" : "Forward",
      );
    }
    const axes = [
      ["X", 0xad4936],
      ["Y", 0x167252],
      ["Z", 0x26569e],
    ] as const;
    $("axes").innerHTML = `<svg viewBox="0 0 84 84" width="84" height="84">${axes
      .map(([name, color], i) => {
        const vec = new T.Vector3().setComponent(i, 1).applyQuaternion(projected);
        const c = "#" + color.toString(16);
        return Math.hypot(vec.x, vec.y) < 0.12
          ? ""
          : `<g fill="${c}"><path d="M42 42 l${vec.x * 27} ${-vec.y * 27}" stroke="${c}" stroke-width="2"/><circle cx="${42 + vec.x * 27}" cy="${42 - vec.y * 27}" r="2"/><text text-anchor="middle" x="${42 + vec.x * 36}" y="${46 - vec.y * 36}">${name}</text></g>`;
      })
      .join("")}<circle cx="42" cy="42" r="2" fill="#292929"/></svg>`;
    const unit = this.scaleUnit === "in" ? 0.0254 : 0.001;
    const step =
      (this.camera.right - this.camera.left) /
      unit /
      this.camera.zoom /
      this.renderer.domElement.clientWidth;
    const d = 10 ** Math.floor(Math.log10(step * 105));
    const v = [5, 2, 1].map((n) => n * d).find((n) => n / step <= 105) ?? d;
    $("scale").style.width = v / step + "px";
    set("scale", +v.toPrecision(3) + " " + this.scaleUnit);
  }
  async load(profile: Profile, key: ModelKey) {
    this.profile = profile;
    this.age++;
    const age = this.age;
    clearGroup(this.group);
    this.parts.clear();
    this.paths.clear();
    const loader = new STLLoader();
    let count = 0;
    await Promise.all(
      profile.bodies.map(async (body) => {
        const geometry = await loader.loadAsync("/robots/" + key + "/" + body.mesh);
        if (age !== this.age) {
          geometry.dispose();
          return;
        }
        if (!geometry.hasAttribute("normal")) geometry.computeVertexNormals();
        geometry.computeBoundingBox();
        const metal = /shaft|motor|bolt|servo|bearing|screw|spring/i.test(body.name);
        if (body.materials?.length) {
          const vertices = geometry.attributes.position.count;
          const colors = new Float32Array(vertices * 3);
          const parts = [{ start: 0, count: vertices, color: body.color }, ...body.materials];
          for (const { start, count, color } of parts) {
            const shade = new T.Color(color);
            for (let i = start; i < Math.min(vertices, start + count); i++)
              shade.toArray(colors, 3 * i);
          }
          geometry.setAttribute("color", new T.BufferAttribute(colors, 3));
        }
        const mesh = new T.Mesh(
          geometry,
          new T.MeshStandardMaterial({
            color: body.materials?.length ? 0xffffff : new T.Color(body.color),
            vertexColors: !!body.materials?.length,
            roughness: metal ? 0.42 : 0.72,
            metalness: metal ? 0.25 : 0.045,
            flatShading: true,
          }),
        );
        mesh.name = body.name;
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        mesh.userData.body = body;
        applyPose(mesh, body.pose);
        if (geometry.attributes.position.count < 72000) {
          const edges = new T.LineSegments(
            new T.EdgesGeometry(geometry, 32),
            new T.LineBasicMaterial({ color: 0x243039, transparent: true, opacity: 0.41 }),
          );
          mesh.add(edges);
        }
        if (body.joint) {
          const axis = new T.Vector3(...body.joint.axis).applyQuaternion(
            mesh.quaternion.clone().invert(),
          );
          mesh.add(
            marker(body.joint.driven, mesh.worldToLocal(new T.Vector3(...body.joint.anchor)), axis),
          );
        }
        for (const pair of profile.closures)
          if (pair.a === body.name) {
            // Loop pivots supplement the revolute joints in the URDF spanning tree.
            mesh.add(marker(false, new T.Vector3(...pair.pointA), new T.Vector3(0, 1, 0)));
          }
        if (body.sole) {
          const path = new T.BufferGeometry();
          path.setAttribute(
            "position",
            new T.BufferAttribute(new Float32Array(trailSize * 3), 3).setUsage(T.DynamicDrawUsage),
          );
          path.setDrawRange(0, 0);
          const line = new T.Line(
            path,
            new T.LineBasicMaterial({
              color: body.side === "left" ? 0x015245 : 0x9b3d06,
              transparent: true,
              depthTest: false,
            }),
          );
          line.frustumCulled = false;
          line.renderOrder = 5;
          this.paths.set(body.name, line);
          this.group.add(line);
        }
        this.parts.set(body.name, mesh);
        this.group.add(mesh);
        set("loader", `Loading assembly · ${++count} / ${profile.bodies.length}`);
      }),
    );
    if (age !== this.age) return;
    this.initialCenter.copy(new T.Box3().setFromObject(this.group).getCenter(new T.Vector3()));
    this.rest();
    this.display();
    this.fit("orbit");
    show("loader", false);
  }
  display() {
    this.onDesignDisplay?.();
    for (const [id, mesh] of this.parts) {
      const body = mesh.userData.body as Body;
      mesh.visible = this.page !== "mechanics" || this.side === "center" || body.side === this.side;
      mesh.material.wireframe = this.wire;
      mesh.material.emissive.setHex(this.highlight === id ? 0xb4550e : 0);
      for (const child of mesh.children)
        child.visible = child.userData.joint
          ? this.page === "mechanics" && this.showJoints
          : !this.wire;
    }
    for (const [id, path] of this.paths)
      path.visible = this.page === "mechanics" && this.showPaths && !!this.parts.get(id)?.visible;
    this.renderer.shadowMap.needsUpdate = true;
    this.obstacles.visible = ["simulate", "environment", "train"].includes(this.page);
    this.renderPending = true;
  }
  world(world: World, selected = -1) {
    this.renderer.shadowMap.needsUpdate = true;
    clearGroup(this.obstacles);
    this.selected = selected;
    world.obstacles.forEach((o, i) => {
      const mesh = obstacleMesh(o, i);
      if (i === selected) mesh.material.emissive.setHex(0x8a3708);
      this.obstacles.add(mesh);
    });
    this.renderPending = true;
  }
  rest() {
    this.yaw = 0;
    for (const mesh of this.parts.values()) {
      applyPose(mesh, mesh.userData.body.pose);
      if (this.exploded && this.page === "build") {
        const pos = mesh.geometry
          .boundingBox!.getCenter(new T.Vector3())
          .applyQuaternion(mesh.quaternion)
          .add(mesh.position);
        mesh.position.addScaledVector(pos.sub(this.initialCenter), this.exploded);
      }
    }
    this.lastAnchor.copy(this.initialCenter);
    this.moveLight(this.initialCenter);
    this.renderPending = true;
  }
  clearPaths() {
    for (const path of this.paths.values()) path.geometry.setDrawRange(0, 0);
    this.renderPending = true;
  }
  footHistory() {
    return [...this.paths]
      .filter(([, p]) => !!p.geometry.drawRange.count)
      .flatMap(([id, p]) => {
        const { side } = this.parts.get(id)!.userData.body as Body;
        if (this.side !== "center" && this.side !== side) return [];
        const coords = p.geometry.attributes.position;
        const points = Array.from({ length: p.geometry.drawRange.count }, (_, i) => ({
          x: coords.getX(i) * 1000,
          z: coords.getZ(i) * 1000,
        }));
        return [{ side, points }];
      });
  }
  private sampleFeet() {
    for (const [id, path] of this.paths) {
      const part = this.parts.get(id)!;
      const sole = part.userData.body.sole;
      const point = new T.Vector3(...sole.center).applyQuaternion(part.quaternion).add(part.position);
      const geo = path.geometry;
      const attr = geo.getAttribute("position") as T.BufferAttribute;
      let count = geo.drawRange.count;
      if (count === trailSize) {
        attr.array.copyWithin(0, 3);
        count--;
      }
      attr.setXYZ(count, point.x, point.y, point.z);
      attr.needsUpdate = true;
      geo.setDrawRange(0, count + 1);
    }
  }
  frame(frame: Frame) {
    this.yaw = frame.metrics.yaw;
    const root = this.profile?.bodies.find((b) => !b.parent) ?? this.profile?.bodies[0];
    if (!root) return;
    for (const [key, pose] of Object.entries(frame.poses)) {
      const part = this.parts.get(key);
      if (part) applyPose(part, pose);
    }
    if (this.page === "mechanics") this.sampleFeet();
    if (frame.poses[root.name]) {
      const [x, y, z] = frame.poses[root.name];
      this.anchor.set(x - root.pose[0], y - root.pose[1], z - root.pose[2]).add(this.initialCenter);
      if (this.follow && this.page === "simulate") {
        const delta = this.anchor.clone().sub(this.lastAnchor);
        delta.z = 0;
        this.camera.position.add(delta);
        this.controls.target.add(delta);
      }
      this.lastAnchor.copy(this.anchor);
      this.moveLight(this.anchor);
    }
    this.renderPending = true;
  }
  private moveLight(position: T.Vector3) {
    this.renderer.shadowMap.needsUpdate = true;
    this.sun.position.set(1.6, 1.2, 3).add(position);
    this.sun.target.position.copy(position);
  }
  rotate(value: boolean) {
    this.spin = value;
    pressed("spin", value);
    if (value) input("camera").value = "orbit";
  }
  fit(mode?: string) {
    if (mode) {
      this.direction.fromArray(viewPositions[mode]).normalize();
      input("camera").value = mode;
    } else this.direction.copy(this.camera.position).sub(this.controls.target).normalize();
    const bounds = this.designBounds?.clone() ?? new T.Box3();
    if (!this.designBounds)
      for (const part of this.parts.values())
        if (part.visible) {
          part.updateWorldMatrix(true, false);
          bounds.union(part.geometry.boundingBox!.clone().applyMatrix4(part.matrixWorld));
        }
    if (this.page === "environment" && this.obstacles.children.length)
      bounds.expandByObject(this.obstacles);
    if (bounds.isEmpty()) return;
    const span = bounds.getSize(new T.Vector3());
    const center = bounds.getCenter(new T.Vector3());
    const range = Math.max(span.x, span.y, span.z);
    this.size = Math.max(
      this.page === "environment" ? 1.25 : this.page === "simulate" ? 0.6 : 0.1,
      range * 1.5,
    );
    center.z += this.size * 0.025;
    this.controls.target.copy(center);
    this.camera.position.copy(center).addScaledVector(this.direction, Math.max(4, this.size * 2));
    this.camera.zoom = 1;
    this.camera.far = Math.max(80, this.size * 4);
    this.resize();
    this.controls.update();
    this.renderPending = true;
  }
  snapshot() {
    this.renderer.render(this.scene, this.camera);
    const a = document.createElement("a");
    a.href = this.renderer.domElement.toDataURL("image/png");
    a.download =
      this.page === "design"
        ? "robot-design.png"
        : `${this.profile?.revision ?? "robot"}-${this.page}.png`;
    a.click();
  }
  private events() {
    const canvas = this.renderer.domElement;
    const ray = new T.Raycaster();
    const pick = (e: PointerEvent) => {
      const b = canvas.getBoundingClientRect();
      ray.setFromCamera(
        new T.Vector2(
          ((e.clientX - b.left) / b.width) * 2 - 1,
          1 - ((e.clientY - b.top) / b.height) * 2,
        ),
        this.camera,
      );
    };
    const hitPlane = () => ray.ray.intersectPlane(new T.Plane(Z), new T.Vector3());
    let startX = 0,
      startY = 0;
    canvas.addEventListener(
      "pointerdown",
      (e) => {
        startX = e.clientX;
        startY = e.clientY;
        if (this.page !== "environment" || this.drag) return;
        pick(e);
        const hit = ray.intersectObjects(this.obstacles.children, false)[0];
        const loc = hitPlane();
        if (!hit || !loc) return;
        this.controls.enabled = false;
        canvas.setPointerCapture(e.pointerId);
        this.drag = {
          id: hit.object.userData.index,
          x: hit.object.position.x,
          y: hit.object.position.y,
          offset: hit.object.position.clone().sub(loc),
        };
      },
      true,
    );
    canvas.addEventListener("pointermove", (e) => {
      if (!this.drag) return;
      pick(e);
      const loc = hitPlane()?.add(this.drag.offset);
      if (!loc) return;
      this.drag.x = loc.x;
      this.drag.y = loc.y;
      this.onObstacle(this.drag.id, loc.x, loc.y, false);
    });
    const stop = (e: PointerEvent) => {
      if (this.drag) {
        this.onObstacle(this.drag.id, this.drag.x, this.drag.y, true);
        this.drag = undefined;
        this.controls.enabled = true;
        return;
      }
      if (
        e.type === "pointercancel" ||
        Math.hypot(e.clientX - startX, e.clientY - startY) > 4 ||
        !["mechanics", "build"].includes(this.page)
      )
        return;
      pick(e);
      const hit = ray.intersectObjects(
        [...this.parts.values()].filter((m) => m.visible),
        false,
      )[0];
      if (hit) this.onPick(hit.object.name);
    };
    canvas.addEventListener("pointerup", stop);
    canvas.addEventListener("pointercancel", stop);
  }
}
