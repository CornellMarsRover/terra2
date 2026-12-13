// A partial joint packet is not a measurement of zero compression.
export function mergeSuspension(last, sample) {
  const q=sample?.travel_m;
  return Array.isArray(q)&&q.length===4&&q.every(Number.isFinite) ? sample : last;
}