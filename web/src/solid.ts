import * as T from "three";
import type { Geom } from "./design-model";
function geometry({ type, size: [x, y, z] }: Geom) {
  switch (type) {
    case "box":
      return new T.BoxGeometry(2 * x, 2 * y, 2 * z);
    case "capsule":
      return new T.CapsuleGeometry(x, 2 * y, 8, 24).rotateX(Math.PI / 2);
    case "cylinder":
      return new T.CylinderGeometry(x, x, 2 * y, 32).rotateX(Math.PI / 2);
    case "ellipsoid":
      return new T.SphereGeometry(1, 24, 16).scale(x, y, z);
    default:
      return new T.SphereGeometry(x, 24, 16);
  }
}
export function solid(g: Geom, i: number) {
  const shape = geometry(g);
  const [r, gc, b, a] = g.color;
  const shade = new T.Color().setRGB(r, gc, b, T.SRGBColorSpace);
  const material = new T.MeshStandardMaterial({
    color: shade,
    transparent: a < 1,
    opacity: a,
    metalness: 0.11,
    roughness: 0.65,
  });
  const part = new T.Mesh(shape, material);
  part.name = g.name;
  part.userData.i = i;
  part.castShadow = part.receiveShadow = true;
  part.add(
    new T.LineSegments(
      new T.EdgesGeometry(shape, 32),
      new T.LineBasicMaterial({ color: 0x192734, transparent: true, opacity: 0.43 }),
    ),
  );
  return part;
}
