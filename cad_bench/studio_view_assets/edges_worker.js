// CAD edges off the main thread: a part's feature edges (faces meeting at more than the threshold angle), as
// three.js's EdgesGeometry finds them, from its positions (+ index). Posts back the line segments' positions.
import { BufferGeometry, BufferAttribute, EdgesGeometry } from './vendor/three.module.min.js';

self.onmessage = e => {
  const { id, position, index, angle } = e.data;
  try {
    const g = new BufferGeometry();
    g.setAttribute('position', new BufferAttribute(position, 3));
    if (index) g.setIndex(new BufferAttribute(index, 1));
    const eg = new EdgesGeometry(g, angle);
    const out = eg.attributes.position.array;
    self.postMessage({ id, edges: out }, [out.buffer]);
  } catch (err) {
    self.postMessage({ id, error: String(err) });
  }
};
