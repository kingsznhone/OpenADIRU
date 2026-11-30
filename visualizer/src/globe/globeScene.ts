import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { AIRCRAFT_META, AircraftType, ROUTE_META, RouteType, type AircraftTelemetry } from '../types/telemetry';
import { buildWorldAtlasLines } from './worldMap';

const EARTH_R = 10.0;
const ALT_EXAGGERATION = 0.000018; // Refined realistic altitude lift above WGS-84 surface

interface RouteVisual {
  line: THREE.LineSegments;
  /** Normalized loop position u in [0, 1) for each vertex of the LineSegments geometry */
  vertexU: Float32Array;
  baseColor: THREE.Color;
}

interface AircraftVisual {
  group: THREE.Group;
  hit: THREE.Mesh;
  route: RouteVisual | null;
  basePos: THREE.Vector3;
  scaleMult: number;
}

export function latLonAltToVec3(latDeg: number, lonDeg: number, altM = 0): THREE.Vector3 {
  const lat = (latDeg * Math.PI) / 180;
  const lon = (lonDeg * Math.PI) / 180;
  const r = EARTH_R + Math.max(0, altM) * ALT_EXAGGERATION + 0.015;
  const cosLat = Math.cos(lat);
  return new THREE.Vector3(
    r * cosLat * Math.cos(lon),
    r * Math.sin(lat),
    -r * cosLat * Math.sin(lon)
  );
}

function aircraftQuaternionOnGlobe(
  latDeg: number,
  lonDeg: number,
  hdgDeg: number,
  pitchDeg: number,
  rollDeg: number
): THREE.Quaternion {
  const lat = (latDeg * Math.PI) / 180;
  const lon = (lonDeg * Math.PI) / 180;
  const up = new THREE.Vector3(Math.cos(lat) * Math.cos(lon), Math.sin(lat), -Math.cos(lat) * Math.sin(lon)).normalize();
  const north = new THREE.Vector3(-Math.sin(lat) * Math.cos(lon), Math.cos(lat), Math.sin(lat) * Math.sin(lon)).normalize();
  const east = new THREE.Vector3(-Math.sin(lon), 0, -Math.cos(lon)).normalize();
  const down = up.clone().negate();

  const nedToWorld = new THREE.Matrix4().makeBasis(north, east, down);

  const qNed = new THREE.Quaternion().setFromEuler(
    new THREE.Euler((rollDeg * Math.PI) / 180, (pitchDeg * Math.PI) / 180, (hdgDeg * Math.PI) / 180, 'ZYX')
  );
  const bodyToNed = new THREE.Matrix4().makeRotationFromQuaternion(qNed);

  // Model axes (+Z nose, +Y up, +X left) -> FRD (+X forward, +Y right, +Z down)
  const modelToBody = new THREE.Matrix4().makeBasis(
    new THREE.Vector3(0, -1, 0),
    new THREE.Vector3(0, 0, -1),
    new THREE.Vector3(1, 0, 0)
  );

  const worldMat = new THREE.Matrix4().multiplyMatrices(nedToWorld, bodyToNed).multiply(modelToBody);
  return new THREE.Quaternion().setFromRotationMatrix(worldMat);
}

/**
 * Shared sleek FlightRadar24-style flat solid silhouettes per aircraft class
 * (nose along +Z, wings along +/-X, thin extrusion along Y).
 */
const cachedAircraftGeos = new Map<AircraftType, THREE.BufferGeometry>();

function extrudeSilhouette(shape: THREE.Shape): THREE.BufferGeometry {
  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: 0.018,
    bevelEnabled: false,
    curveSegments: 8,
  });
  geo.rotateX(Math.PI / 2);
  geo.translate(0, 0.009, 0);
  return geo;
}

function buildSymmetricShape(halfPts: readonly [number, number][]): THREE.Shape {
  const shape = new THREE.Shape();
  shape.moveTo(halfPts[0][0], halfPts[0][1]);
  for (let i = 1; i < halfPts.length; i++) {
    shape.lineTo(halfPts[i][0], halfPts[i][1]);
  }
  for (let i = halfPts.length - 2; i >= 0; i--) {
    shape.lineTo(-halfPts[i][0], halfPts[i][1]);
  }
  return shape;
}

function getAircraftIconGeometry(acType: AircraftType): THREE.BufferGeometry {
  const existing = cachedAircraftGeos.get(acType);
  if (existing) return existing;

  let shape: THREE.Shape;
  if (acType === AircraftType.C172) {
    // Cessna 172 Skyhawk: straight rectangular high-wing + slim fuselage + prop nose
    shape = buildSymmetricShape([
      [0.0, 0.44],
      [0.036, 0.36],
      [0.042, 0.20],
      [0.48, 0.18],
      [0.48, 0.04],
      [0.036, 0.02],
      [0.022, -0.34],
      [0.17, -0.36],
      [0.17, -0.44],
      [0.018, -0.44],
      [0.0, -0.47],
    ]);
  } else if (acType === AircraftType.KingAir) {
    // Beechcraft King Air 350: straight tapered wings with twin turboprop nacelles + T-tail
    shape = buildSymmetricShape([
      [0.0, 0.48],
      [0.038, 0.35],
      [0.044, 0.14],
      [0.12, 0.13],
      [0.135, 0.24], // Right engine nacelle nose
      [0.165, 0.24],
      [0.175, 0.12],
      [0.50, 0.04],  // Straight tapered wingtip
      [0.50, -0.04],
      [0.175, -0.05],
      [0.165, -0.10],
      [0.125, -0.10],
      [0.115, -0.05],
      [0.038, -0.05],
      [0.028, -0.35],
      [0.19, -0.41], // T-tail
      [0.19, -0.47],
      [0.02, -0.45],
      [0.0, -0.48],
    ]);
  } else if (acType === AircraftType.SR71) {
    // Lockheed SR-71 Blackbird: long chined needle nose, twin inboard J58 nacelles, sleek delta wing
    shape = buildSymmetricShape([
      [0.0, 0.62],
      [0.024, 0.44],
      [0.048, 0.24], // Forward fuselage chine
      [0.068, 0.02],
      [0.145, 0.02],
      [0.165, 0.12], // Right J58 shock cone
      [0.195, 0.02],
      [0.21, -0.12],
      [0.37, -0.36], // Outer delta wingtip
      [0.35, -0.46],
      [0.21, -0.44],
      [0.195, -0.51], // J58 exhaust nozzle
      [0.135, -0.51],
      [0.12, -0.43],
      [0.045, -0.45],
      [0.0, -0.54],  // Tail sting
    ]);
  } else if (acType === AircraftType.B777) {
    // Boeing 777-300ER: wide-body fuselage & long swept high-aspect wings
    shape = buildSymmetricShape([
      [0.0, 0.56],
      [0.052, 0.44],
      [0.056, 0.16],
      [0.54, -0.10],
      [0.54, -0.16],
      [0.054, -0.02],
      [0.042, -0.36],
      [0.21, -0.48],
      [0.21, -0.53],
      [0.028, -0.46],
      [0.0, -0.55],
    ]);
  } else {
    // Boeing 737-800: crisp narrow-body swept-wing jetliner
    shape = buildSymmetricShape([
      [0.0, 0.50],
      [0.040, 0.39],
      [0.044, 0.14],
      [0.46, -0.08],
      [0.46, -0.14],
      [0.040, -0.02],
      [0.030, -0.31],
      [0.17, -0.42],
      [0.17, -0.47],
      [0.020, -0.41],
      [0.0, -0.49],
    ]);
  }

  const geo = extrudeSilhouette(shape);
  cachedAircraftGeos.set(acType, geo);
  return geo;
}

function createJetMesh(acType: AircraftType, hexColor: number): { group: THREE.Group; hit: THREE.Mesh } {
  const group = new THREE.Group();
  const geo = getAircraftIconGeometry(acType);
  const mat = new THREE.MeshBasicMaterial({
    color: hexColor,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  const icon = new THREE.Mesh(geo, mat);
  icon.renderOrder = 10;
  group.add(icon);

  // Subtle dark outline halo cleanly separated underneath to eliminate Z-fighting at all zooms
  const outlineMat = new THREE.MeshBasicMaterial({
    color: 0x020617,
    polygonOffset: true,
    polygonOffsetFactor: 2,
    polygonOffsetUnits: 2,
  });
  const outline = new THREE.Mesh(geo, outlineMat);
  outline.scale.set(1.14, 0.5, 1.1);
  outline.position.y = -0.024;
  outline.renderOrder = 9;
  group.add(outline);

  // Generous invisible hit sphere (scales with aircraft so clicking stays effortless at all zooms)
  const hit = new THREE.Mesh(
    new THREE.SphereGeometry(0.65, 8, 8),
    new THREE.MeshBasicMaterial({ visible: false })
  );
  group.add(hit);
  return { group, hit };
}

export class GlobeScene {
  private readonly scene = new THREE.Scene();
  private readonly camera: THREE.PerspectiveCamera;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly controls: OrbitControls;
  private readonly visuals: AircraftVisual[] = [];
  private readonly pendingRoutes = new Map<number, { routeType: RouteType; points: Float64Array }>();
  private readonly iruMarker: THREE.Mesh;
  private readonly iruBasePos = new THREE.Vector3();
  private readonly tmpNormal = new THREE.Vector3();
  private readonly divergenceLine: THREE.Line;
  private readonly raycaster = new THREE.Raycaster();
  private readonly pointer = new THREE.Vector2();
  private downPos = { x: 0, y: 0 };
  private followEnabled = false;
  private followTarget: THREE.Vector3 | null = null;
  private selectedIdx = 0;

  constructor(container: HTMLElement, onSelectAircraft: (idx: number) => void) {
    // Tiny near clip (0.004) allows zooming right down to local Figure-8 / Orbit loops without clipping
    this.camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.004, 300);
    this.camera.position.set(-14, 15, -17);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(window.innerWidth, window.innerHeight);
    container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = EARTH_R + 0.018; // Deep close-up zoom (~11 km altitude for local C172 patterns)
    this.controls.maxDistance = 65;
    this.controls.zoomSpeed = 0.4;
    this.controls.rotateSpeed = 0.65;

    this.buildEnvironment();

    this.iruMarker = new THREE.Mesh(
      new THREE.OctahedronGeometry(0.16, 0),
      new THREE.MeshBasicMaterial({ color: 0xfbbf24, wireframe: true })
    );
    this.iruMarker.visible = false;
    this.scene.add(this.iruMarker);

    this.divergenceLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: 0xf87171 })
    );
    this.divergenceLine.visible = false;
    this.scene.add(this.divergenceLine);

    this.renderer.domElement.addEventListener('pointerdown', (e) => {
      this.downPos = { x: e.clientX, y: e.clientY };
    });

    this.renderer.domElement.addEventListener('pointerup', (e) => {
      if (Math.hypot(e.clientX - this.downPos.x, e.clientY - this.downPos.y) > 5) return;
      this.pointer.x = (e.clientX / window.innerWidth) * 2 - 1;
      this.pointer.y = -(e.clientY / window.innerHeight) * 2 + 1;
      this.raycaster.setFromCamera(this.pointer, this.camera);
      const hits = this.raycaster.intersectObjects(this.visuals.map((v) => v.hit), false);
      if (hits.length > 0) {
        const idx = hits[0].object.userData.acIndex as number;
        onSelectAircraft(idx);
      }
    });

    window.addEventListener('resize', () => {
      this.camera.aspect = window.innerWidth / window.innerHeight;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(window.innerWidth, window.innerHeight);
    });

    this.animate();
  }

  private buildEnvironment(): void {
    this.scene.add(new THREE.AmbientLight(0x94a3b8, 1.35));
    const sun = new THREE.DirectionalLight(0xf8fafc, 1.8);
    sun.position.set(30, 22, 25);
    this.scene.add(sun);

    // Starfield
    const pts: number[] = [];
    for (let i = 0; i < 900; i++) {
      const r = 90 + Math.random() * 60;
      const th = Math.random() * Math.PI * 2;
      const ph = Math.acos(2 * Math.random() - 1);
      pts.push(r * Math.sin(ph) * Math.cos(th), r * Math.cos(ph), r * Math.sin(ph) * Math.sin(th));
    }
    const starGeo = new THREE.BufferGeometry();
    starGeo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
    this.scene.add(new THREE.Points(starGeo, new THREE.PointsMaterial({ color: 0x64748b, size: 0.35 })));

    // Ocean Globe
    this.scene.add(
      new THREE.Mesh(
        new THREE.SphereGeometry(EARTH_R, 96, 64),
        new THREE.MeshPhongMaterial({
          color: 0x0a1c38,
          emissive: 0x040d1d,
          specular: 0x1e3a5f,
          shininess: 18,
        })
      )
    );

    // Fresnel Atmosphere Halo
    this.scene.add(
      new THREE.Mesh(
        new THREE.SphereGeometry(EARTH_R * 1.032, 64, 40),
        new THREE.ShaderMaterial({
          transparent: true,
          side: THREE.BackSide,
          blending: THREE.AdditiveBlending,
          depthWrite: false,
          vertexShader: `
            varying vec3 vNormal;
            void main() {
              vNormal = normalize(normalMatrix * normal);
              gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
            }
          `,
          fragmentShader: `
            varying vec3 vNormal;
            void main() {
              float intensity = pow(0.62 - dot(vNormal, vec3(0.0, 0.0, 1.0)), 2.8);
              gl_FragColor = vec4(0.22, 0.74, 0.97, 0.45) * intensity;
            }
          `,
        })
      )
    );

    // Graticule + Equator + Date Line + Arctic Blackout Zone Ring
    const addRing = (points: THREE.Vector3[], color: number, opacity: number) => {
      this.scene.add(
        new THREE.Line(
          new THREE.BufferGeometry().setFromPoints(points),
          new THREE.LineBasicMaterial({ color, transparent: true, opacity })
        )
      );
    };

    for (let lat = -60; lat <= 60; lat += 30) {
      const ring: THREE.Vector3[] = [];
      for (let lon = -180; lon <= 180; lon += 4) ring.push(latLonAltToVec3(lat, lon, -600));
      addRing(ring, lat === 0 ? 0x38bdf8 : 0x334155, lat === 0 ? 0.36 : 0.16);
    }
    for (let lon = -180; lon < 180; lon += 30) {
      const ring: THREE.Vector3[] = [];
      for (let lat = -88; lat <= 88; lat += 4) ring.push(latLonAltToVec3(lat, lon, -600));
      const special = lon === 0 || lon === -180;
      addRing(ring, lon === -180 ? 0xf59e0b : lon === 0 ? 0x38bdf8 : 0x334155, special ? 0.32 : 0.14);
    }
    const bozRing: THREE.Vector3[] = [];
    for (let lon = -180; lon <= 180; lon += 6) bozRing.push(latLonAltToVec3(82.0, lon, -500));
    addRing(bozRing, 0xf87171, 0.5);

    this.scene.add(buildWorldAtlasLines(latLonAltToVec3));
  }

  public setPlannedRoute(idx: number, routeType: RouteType, points: Float64Array): void {
    this.pendingRoutes.set(idx, { routeType, points });
    if (idx < this.visuals.length) {
      this.attachRouteVisual(idx, routeType, points);
      this.pendingRoutes.delete(idx);
    }
  }

  private attachRouteVisual(idx: number, routeType: RouteType, points: Float64Array): void {
    const vis = this.visuals[idx];
    if (!vis) return;
    if (vis.route) {
      this.scene.remove(vis.route.line);
      vis.route.line.geometry.dispose();
    }

    const n = Math.floor(points.length / 3);
    if (n < 2) return;

    const meta = ROUTE_META[routeType] ?? ROUTE_META[0];
    const baseColor = new THREE.Color(meta.color);

    const posArr: number[] = [];
    const uArr: number[] = [];

    for (let i = 0; i < n; i++) {
      const next = (i + 1) % n;
      const p1 = latLonAltToVec3(points[i * 3], points[i * 3 + 1], points[i * 3 + 2]);
      const p2 = latLonAltToVec3(points[next * 3], points[next * 3 + 1], points[next * 3 + 2]);
      // Skip huge jump if a trajectory ever had a pole discontinuity
      if (p1.distanceTo(p2) > 3.5) continue;

      posArr.push(p1.x, p1.y, p1.z, p2.x, p2.y, p2.z);
      uArr.push(i / n, next / n);
    }

    const vertCount = uArr.length;
    const colors = new Float32Array(vertCount * 3);
    for (let i = 0; i < vertCount; i++) {
      colors[i * 3 + 0] = baseColor.r * 0.25;
      colors[i * 3 + 1] = baseColor.g * 0.25;
      colors[i * 3 + 2] = baseColor.b * 0.25;
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(posArr, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));

    const line = new THREE.LineSegments(
      geo,
      new THREE.LineBasicMaterial({
        vertexColors: true,
        transparent: true,
        opacity: 0.95,
      })
    );
    this.scene.add(line);
    vis.route = { line, vertexU: new Float32Array(uArr), baseColor };
  }

  private updateRouteBrightness(route: RouteVisual, ac: AircraftTelemetry, isSelected: boolean): void {
    const colorAttr = route.line.geometry.getAttribute('color') as THREE.BufferAttribute;
    const arr = colorAttr.array as Float32Array;
    const uArr = route.vertexU;
    const uNow = ac.routeProgress;
    const hasCompletedLap = ac.lapsCompleted >= 1.0;
    const br = route.baseColor.r;
    const bg = route.baseColor.g;
    const bb = route.baseColor.b;
    const selBoost = isSelected ? 1.2 : 0.85;

    for (let i = 0; i < uArr.length; i++) {
      const u = uArr[i];
      let behind = uNow - u;
      if (behind < 0) behind += 1.0; // [0, 1): 0 = right behind tail, approaching 1 = ahead of nose

      let brightness: number;
      if (!hasCompletedLap && u > uNow) {
        // First lap: upcoming unflown planned path is dimly lit
        brightness = 0.22;
      } else if (behind <= 0.55) {
        // Flown path behind aircraft: bright glow right at tail, smoothly tapering along wake
        const t = behind / 0.55; // 0 at tail -> 1 at 55% behind
        brightness = 0.42 + 0.88 * Math.pow(1.0 - t, 1.35);
      } else {
        // Older flown / upcoming planned path ahead of aircraft (head-to-tail seamless dimming)
        const tAhead = (behind - 0.55) / 0.45; // 0 -> 1 approaching aircraft nose from ahead
        brightness = 0.22 + 0.16 * (1.0 - tAhead);
      }

      const s = Math.min(1.35, brightness * selBoost);
      arr[i * 3 + 0] = Math.min(1.0, br * s);
      arr[i * 3 + 1] = Math.min(1.0, bg * s);
      arr[i * 3 + 2] = Math.min(1.0, bb * s);
    }
    colorAttr.needsUpdate = true;
  }

  public setFollow(enabled: boolean): void {
    this.followEnabled = enabled;
  }

  public focusOn(ac: AircraftTelemetry): void {
    const p = latLonAltToVec3(ac.trueLat, ac.trueLon, ac.trueAlt);
    // Smart zoom altitude per aircraft class & route type so local C172 loops and global SR-71 arcs both frame cleanly
    let targetAlt = 8.0;
    if (ac.aircraftType === AircraftType.C172) {
      targetAlt = ac.routeType === RouteType.GreatCircle ? 5.0 : ac.routeType === RouteType.ClimbDescent ? 0.45 : 0.11;
    } else if (ac.aircraftType === AircraftType.SR71) {
      if (ac.routeType === RouteType.GreatCircle) targetAlt = 11.5;
      else if (ac.routeType === RouteType.ClimbDescent) targetAlt = 3.6;
      else targetAlt = 1.6;
    } else if (ac.routeType === RouteType.Figure8) {
      targetAlt = 0.45;
    } else if (ac.routeType === RouteType.Orbit) {
      targetAlt = 0.36;
    } else if (ac.routeType === RouteType.ClimbDescent) {
      targetAlt = 1.9;
    }

    const targetDist = EARTH_R + targetAlt;
    this.camera.position.copy(p.normalize().multiplyScalar(targetDist));
    this.controls.target.set(0, 0, 0);
  }

  public reset(): void {
    for (const vis of this.visuals) {
      this.scene.remove(vis.group);
      if (vis.route) {
        this.scene.remove(vis.route.line);
        vis.route.line.geometry.dispose();
      }
    }
    this.visuals.length = 0;
    this.pendingRoutes.clear();
    this.iruMarker.visible = false;
    this.divergenceLine.visible = false;
    this.followTarget = null;
  }

  public updateFleet(fleet: readonly AircraftTelemetry[], selectedIdx: number): void {
    this.selectedIdx = selectedIdx;

    while (this.visuals.length < fleet.length) {
      const idx = this.visuals.length;
      const ac = fleet[idx];
      const meta = ROUTE_META[ac.routeType] ?? ROUTE_META[0];
      const acMeta = AIRCRAFT_META[ac.aircraftType] ?? AIRCRAFT_META[AircraftType.B737];
      const iconColor = ac.aircraftType === AircraftType.SR71 ? 0xf43f5e : meta.color;
      const { group, hit } = createJetMesh(ac.aircraftType, iconColor);
      hit.userData.acIndex = idx;
      this.scene.add(group);
      this.visuals.push({ group, hit, route: null, basePos: new THREE.Vector3(), scaleMult: acMeta.scaleMult });

      const pending = this.pendingRoutes.get(idx);
      if (pending) {
        this.attachRouteVisual(idx, pending.routeType, pending.points);
        this.pendingRoutes.delete(idx);
      }
    }

    for (let i = 0; i < fleet.length; i++) {
      const ac = fleet[i];
      const vis = this.visuals[i];
      const pos = latLonAltToVec3(ac.trueLat, ac.trueLon, ac.trueAlt);
      vis.basePos.copy(pos);
      vis.group.quaternion.copy(
        aircraftQuaternionOnGlobe(ac.trueLat, ac.trueLon, ac.trueHdg, ac.truePitch, ac.trueRoll)
      );
      if (vis.route) {
        this.updateRouteBrightness(vis.route, ac, i === selectedIdx);
      }
    }

    const sel = fleet[selectedIdx];
    if (sel) {
      const pTrue = latLonAltToVec3(sel.trueLat, sel.trueLon, sel.trueAlt);
      const pIru = latLonAltToVec3(sel.iruLat, sel.iruLon, sel.iruAlt);
      this.iruBasePos.copy(pIru);
      this.iruMarker.visible = true;
      this.divergenceLine.geometry.setFromPoints([pTrue, pIru]);
      this.divergenceLine.visible = sel.posErr > 15.0;
      this.followTarget = pTrue;
    }
  }

  private animate = (): void => {
    requestAnimationFrame(this.animate);

    // 1. Zoom-adaptive drag/rotate, wheel sensitivity & dynamic near/far clip planes
    const camDist = this.camera.position.length();
    const camAlt = Math.max(0.03, camDist - EARTH_R);
    const altNorm = THREE.MathUtils.clamp(camAlt / 14.0, 0.004, 1.5);
    this.controls.rotateSpeed = THREE.MathUtils.clamp(altNorm * 0.65, 0.008, 0.72);
    this.controls.zoomSpeed = THREE.MathUtils.clamp(0.2 + altNorm * 0.32, 0.2, 0.52);

    // Keep depth buffer precision crisp at far zoom while preserving ultra-close-up inspection (including FL800 SR-71)
    const desiredNear = Math.max(0.004, Math.max(0, camAlt - 0.55) * 0.12);
    const desiredFar = camDist + EARTH_R * 2.5 + 160;
    if (
      Math.abs(desiredNear - this.camera.near) / this.camera.near > 0.02 ||
      Math.abs(desiredFar - this.camera.far) / this.camera.far > 0.02
    ) {
      this.camera.near = desiredNear;
      this.camera.far = desiredFar;
      this.camera.updateProjectionMatrix();
    }

    // 2. Zoom-adaptive FlightRadar24 icon scaling + radial surface clearance so banked wings never clip globe
    const iconScale = THREE.MathUtils.clamp(camAlt * 0.034, 0.008, 0.42);
    for (let i = 0; i < this.visuals.length; i++) {
      const vis = this.visuals[i];
      const s = (i === this.selectedIdx ? iconScale * 1.28 : iconScale) * vis.scaleMult;
      vis.group.scale.setScalar(s);
      if (vis.basePos.lengthSq() > 0) {
        this.tmpNormal.copy(vis.basePos).normalize();
        vis.group.position.copy(vis.basePos).addScaledVector(this.tmpNormal, s * 0.58);
      }
    }

    const iruScale = THREE.MathUtils.clamp(camAlt * 0.025, 0.01, 0.35);
    this.iruMarker.scale.setScalar(iruScale);
    if (this.iruMarker.visible && this.iruBasePos.lengthSq() > 0) {
      this.tmpNormal.copy(this.iruBasePos).normalize();
      this.iruMarker.position.copy(this.iruBasePos).addScaledVector(this.tmpNormal, iruScale * 0.75);
    }

    if (this.followEnabled && this.followTarget) {
      const desired = this.followTarget.clone().normalize().multiplyScalar(camDist);
      this.camera.position.lerp(desired, 0.08);
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  };
}
