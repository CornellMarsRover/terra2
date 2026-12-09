const description = new URL('../rover_base_description/', import.meta.url);
const corners = {
  fl: ['Front left', 'front_left'],
  fr: ['Front right', 'front_right'],
  rl: ['Rear left', 'rear_left'],
  rr: ['Rear right', 'rear_right'],
};

// The rover exporter writes triangulated OBJ with positive, one-based indices.
export function parseSuspensionObj(source) {
  const vertices = [];
  const indices = [];
  for (const line of source.split('\n')) {
    if (!line.startsWith('v ') && !line.startsWith('f ')) continue;
    const values = line.trim().slice(2).split(/\s+/);
    if (values.length !== 3) throw new Error('Expected triangular suspension OBJ geometry.');
    if (line.startsWith('v ')) {
      const point = values.map(Number);
      if (!point.every(Number.isFinite)) throw new Error('Invalid suspension OBJ vertex.');
      vertices.push(...point);
    } else {
      const triangle = values.map(value => Number(value.split('/')[0]) - 1);
      if (!triangle.every(index => Number.isInteger(index) && index >= 0)) {
        throw new Error('Invalid suspension OBJ face.');
      }
      indices.push(...triangle);
    }
  }
  if (!vertices.length || !indices.length || indices.some(index => index >= vertices.length / 3)) {
    throw new Error('Suspension OBJ geometry is missing or incomplete.');
  }
  return { positions: new Float32Array(vertices), faces: new Uint32Array(indices) };
}

export async function loadDriveReference(fetchResource = fetch) {
  async function read(path, method) {
    const response = await fetchResource(new URL(path, description));
    if (!response.ok) throw new Error('Cannot load ' + path + ' (' + response.status + ').');
    return response[method]();
  }

  const [source, config] = await Promise.all([
    read('meshes/suspension.obj', 'text'),
    read('rover_base.json', 'json'),
  ]);
  const bearings = Object.fromEntries(Object.entries(corners).map(([id, [label, name]]) =>
    [id, [label, config.corners[name].bearing_seat]]
  ));
  return {
    ...parseSuspensionObj(source),
    bearings,
    centerSplit: config.body_boxes[0].xyz.slice(0, 2),
  };
}
