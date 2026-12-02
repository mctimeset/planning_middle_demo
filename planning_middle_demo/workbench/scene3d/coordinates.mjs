// Native simulation poses are ENU metres; glTF uses Y up. No visual scaling.
export function worldToScene([x, y, z = 0]) {
  if (![x, y, z].every(Number.isFinite)) throw new TypeError('坐标必须是有限数字');
  return [x, z, -y];
}
export function sceneToWorld([x, y, z]) {
  if (![x, y, z].every(Number.isFinite)) throw new TypeError('坐标必须是有限数字');
  return [x, -z, y];
}
export function worldYawToScene(yaw) {
  if (!Number.isFinite(yaw)) throw new TypeError('朝向必须是有限弧度');
  return yaw;
}
