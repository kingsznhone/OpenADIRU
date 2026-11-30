import * as THREE from 'three';
import { mesh } from 'topojson-client';
import type { Topology, GeometryCollection } from 'topojson-specification';
import countries110m from 'world-atlas/countries-110m.json';

type WorldTopology = Topology<{
  countries: GeometryCollection;
  land: GeometryCollection;
}>;

/**
 * Converts Natural Earth 110m TopoJSON coastlines & country borders into
 * high-efficiency Three.js LineSegments on the 3D globe surface.
 */
export function buildWorldAtlasLines(
  latLonToVec3: (latDeg: number, lonDeg: number, altM?: number) => THREE.Vector3
): THREE.Group {
  const group = new THREE.Group();
  const topo = countries110m as unknown as WorldTopology;

  const buildSegments = (
    multiLine: GeoJSON.MultiLineString,
    color: number,
    opacity: number,
    altOffset: number
  ): THREE.LineSegments => {
    const positions: number[] = [];
    for (const ring of multiLine.coordinates) {
      for (let i = 0; i + 1 < ring.length; i++) {
        const [lon1, lat1] = ring[i];
        const [lon2, lat2] = ring[i + 1];
        // Skip antimeridian wrap artifacts
        if (Math.abs(lon2 - lon1) > 120) continue;
        const p1 = latLonToVec3(lat1, lon1, altOffset);
        const p2 = latLonToVec3(lat2, lon2, altOffset);
        positions.push(p1.x, p1.y, p1.z, p2.x, p2.y, p2.z);
      }
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    return new THREE.LineSegments(
      geo,
      new THREE.LineBasicMaterial({ color, transparent: true, opacity })
    );
  };

  // Outer coastlines (brighter cyan)
  const landOutline = mesh(topo, topo.objects.land);
  group.add(buildSegments(landOutline, 0x38bdf8, 0.72, -800));

  // Internal country borders (subtle slate-blue)
  const borders = mesh(topo, topo.objects.countries, (a, b) => a !== b);
  group.add(buildSegments(borders, 0x38bdf8, 0.24, -1000));

  return group;
}
