const TRACE_FORMAT = 'microduck-coupled-trace';
const PERIOD = .02;
const MAX_GAP = .25;
const TO_DEGREES = 180 / Math.PI;

type Orientation = [number, number, number, number];
type Contact = [boolean, boolean];
interface Sample {
  time: number;
  q: number[];
  command: number[];
  orientation?: Orientation;
  support?: Contact;
}
interface Trace {
  jointNames: string[];
  source: 'simulation' | 'hardware';
  samples: Sample[];
}

function object(value: unknown): Record<string, unknown> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) throw Error('Expected a trace object.');
  return value as Record<string, unknown>;
}
function numericVector(value: unknown, length: number, field: string, row: number) {
  if (!Array.isArray(value) || value.length !== length || !value.every(x => typeof x === 'number' && Number.isFinite(x))) {
    throw Error('Sample ' + row + ' requires ' + length + ' finite ' + field + ' values.');
  }
  return value as number[];
}

export function parseTrace(value: unknown): Trace {
  const raw = object(value);
  if (raw.format !== TRACE_FORMAT || raw.version !== 1) throw Error('Use a version 1 Microduck coupled trace.');
  if (raw.source !== 'simulation' && raw.source !== 'hardware') throw Error('Trace source must be simulation or hardware.');
  const units = object(raw.units);
  if (units.time !== 's' || units.q !== 'rad' || units.command !== 'rad') throw Error('Use seconds and radians in the trace.');
  const names = raw.jointNames;
  if (!Array.isArray(names) || names.length < 1 || names.length > 40 ||
      !names.every(n => typeof n === 'string' && n.trim().length > 0) || new Set(names).size !== names.length) {
    throw Error('Trace joint names must be nonempty and unique.');
  }
  if (!Array.isArray(raw.samples) || raw.samples.length < 2 || raw.samples.length > 20000) {
    throw Error('A trace must have 2 to 20,000 samples.');
  }
  const first = object(raw.samples[0]);
  const imu = first.imu !== undefined;
  const contacts = first.support !== undefined;
  if (imu && raw.quaternionOrder !== 'w,x,y,z') throw Error('Use w,x,y,z quaternion order.');
  if (contacts && (!Array.isArray(raw.supportOrder) || raw.supportOrder.length !== 2 ||
      raw.supportOrder[0] !== 'left' || raw.supportOrder[1] !== 'right')) throw Error('Use left, right support order.');

  let previous = -Infinity;
  const samples = raw.samples.map((item, index): Sample => {
    const sample = object(item), row = index + 1, time = sample.time;
    if (typeof time !== 'number' || !Number.isFinite(time) || time <= previous) {
      throw Error('Sample ' + row + ' needs a finite timestamp later than the previous sample.');
    }
    previous = time;
    const q = numericVector(sample.q, names.length, 'joint position', row);
    const command = numericVector(sample.command, names.length, 'joint command', row);
    if ([...q, ...command].some(angle => Math.abs(angle) > 100)) throw Error('Sample ' + row + ' has an out-of-range joint angle.');
    if ((sample.imu !== undefined) !== imu || (sample.support !== undefined) !== contacts) {
      throw Error('Optional IMU and contact channels must be present throughout a trace.');
    }
    let orientation: Orientation | undefined;
    let support: Contact | undefined;
    if (imu) {
      const vector = numericVector(object(sample.imu).orientation, 4, 'quaternion', row);
      const norm = Math.hypot(...vector);
      if (Math.abs(norm - 1) > .01) throw Error('Sample ' + row + ' needs a unit quaternion.');
      orientation = vector.map(x => x / norm) as Orientation;
    }
    if (contacts) {
      const pair = sample.support;
      if (!Array.isArray(pair) || pair.length !== 2 || !pair.every(x => typeof x === 'boolean')) {
        throw Error('Sample ' + row + ' needs a pair of boolean contacts.');
      }
      support = pair as Contact;
    }
    return {time: time - (first.time as number), q, command, orientation, support};
  });
  if (samples.at(-1)!.time > 300) throw Error('Compare clips no longer than five minutes.');
  return {jointNames: names as string[], source: raw.source, samples};
}

const dot = (a: Orientation, b: Orientation) => a.reduce((sum, v, i) => sum + v * b[i], 0);

function interpolateOrientation(a: Orientation, b: Orientation, alpha: number): Orientation {
  const cosine = dot(a, b);
  const sign = cosine < 0 ? -1 : 1;
  const halfAngle = Math.acos(Math.min(1, Math.abs(cosine)));
  const s = Math.sin(halfAngle);
  const first = s > 1e-6 ? Math.sin((1 - alpha) * halfAngle) / s : 1 - alpha;
  const second = s > 1e-6 ? Math.sin(alpha * halfAngle) / s : alpha;
  const q = a.map((v, i) => first * v + sign * second * b[i]);
  const norm = Math.hypot(...q);
  return q.map(v => v / norm) as Orientation;
}

function sampler(trace: Trace) {
  let index = 0;
  return (time: number): Sample | undefined => {
    const samples = trace.samples;
    while (index + 1 < samples.length && samples[index + 1].time <= time + 1e-9) index++;
    const a = samples[index], b = samples[index + 1];
    if (Math.abs(time - a.time) < 1e-9) return a;
    if (!b || time < a.time || time > b.time || b.time - a.time > MAX_GAP) return undefined;
    const alpha = (time - a.time) / (b.time - a.time);
    return {
      time,
      q: a.q.map((v, i) => v + alpha * (b.q[i] - v)),
      command: a.command,
      orientation: a.orientation && b.orientation ? interpolateOrientation(a.orientation, b.orientation, alpha) : undefined,
      support: a.support,
    };
  };
}

function changes(trace: Trace, foot: number, offset: number, start: number, end: number) {
  const events: {time: number; contact: boolean}[] = [];
  for (let i = 1; i < trace.samples.length; i++) {
    const a = trace.samples[i - 1], b = trace.samples[i], time = b.time + offset;
    if (time >= start && time <= end && b.time - a.time <= MAX_GAP && a.support![foot] !== b.support![foot]) {
      events.push({time, contact: b.support![foot]});
    }
  }
  return events;
}

function contactTiming(reference: Trace, candidate: Trace, foot: number, offset: number, start: number, end: number) {
  const a = changes(reference, foot, 0, start, end), b = changes(candidate, foot, offset, start, end);
  let matched = 0, total = 0, cursor = 0;
  for (const event of a) {
    let nearest = -1, smallest = MAX_GAP + 1e-9;
    while (cursor < b.length && b[cursor].time < event.time - MAX_GAP) cursor++;
    for (let j = cursor; j < b.length && b[j].time <= event.time + MAX_GAP; j++) {
      const gap = Math.abs(event.time - b[j].time);
      if (b[j].contact === event.contact && gap < smallest) {
        smallest = gap;
        nearest = j;
      }
    }
    if (nearest < 0) continue;
    matched++;
    total += smallest;
    cursor = nearest + 1;
  }
  return {matched, referenceEvents: a.length, candidateEvents: b.length, meanAbsoluteTimingMs: matched ? 1000 * total / matched : null};
}

export function compareTraces(reference: Trace, candidate: Trace, candidateDelay = 0) {
  if (!Number.isFinite(candidateDelay) || Math.abs(candidateDelay) > 60) throw Error('Enter a candidate delay within ±60 seconds.');
  const order = reference.jointNames.map(name => candidate.jointNames.indexOf(name));
  if (reference.jointNames.length !== candidate.jointNames.length || order.includes(-1)) {
    throw Error('Both traces must contain the same named joints.');
  }
  const start = Math.max(0, candidateDelay);
  const end = Math.min(reference.samples.at(-1)!.time, candidate.samples.at(-1)!.time + candidateDelay);
  if (end - start < .1 - 1e-9) throw Error('At least 0.10 seconds of overlap is required.');
  const count = Math.floor((end - start + 1e-9) / PERIOD) + 1;
  const getReference = sampler(reference), getCandidate = sampler(candidate);
  const joints = reference.jointNames.map(name => ({name, squared: 0, peak: 0, commandSquared: 0}));
  const series: {time: number; reference: number[]; candidate: number[]}[] = [];
  const hasContacts = Boolean(reference.samples[0].support && candidate.samples[0].support);
  const hasOrientation = Boolean(reference.samples[0].orientation && candidate.samples[0].orientation);
  const disagreements = [0, 0];
  let imuSquared = 0, imuPeak = 0;
  for (let i = 0; i < count; i++) {
    const time = start + i * PERIOD;
    const a = getReference(time), b = getCandidate(time - candidateDelay);
    if (!a || !b) continue;
    const ordered = order.map(id => b.q[id]);
    series.push({time, reference: a.q, candidate: ordered});
    joints.forEach((joint, j) => {
      const error = (ordered[j] - a.q[j]) * TO_DEGREES;
      joint.squared += error ** 2;
      joint.peak = Math.max(joint.peak, Math.abs(error));
      joint.commandSquared += ((b.command[order[j]] - a.command[j]) * TO_DEGREES) ** 2;
    });
    if (hasOrientation) {
      const angle = 2 * Math.acos(Math.min(1, Math.abs(dot(a.orientation!, b.orientation!)))) * TO_DEGREES;
      imuSquared += angle ** 2;
      imuPeak = Math.max(imuPeak, angle);
    }
    if (hasContacts) for (const foot of [0, 1]) if (a.support![foot] !== b.support![foot]) disagreements[foot]++;
  }
  const compared = series.length;
  if (compared < 5) throw Error('Too few comparable samples after skipping timestamp gaps.');
  return {
    candidateDelaySeconds: candidateDelay,
    overlapSeconds: end - start,
    samplePeriodSeconds: PERIOD,
    comparedSamples: compared,
    expectedSamples: count,
    joints: joints.map(j => ({name: j.name, angleRmseDeg: Math.sqrt(j.squared / compared),
      anglePeakDeg: j.peak, commandRmseDeg: Math.sqrt(j.commandSquared / compared)})),
    orientation: hasOrientation ? {rmseDeg: Math.sqrt(imuSquared / compared), peakDeg: imuPeak} : null,
    contacts: hasContacts ? ['Left', 'Right'].map((foot, i) => ({foot,
      disagreementFraction: disagreements[i] / compared, ...contactTiming(reference, candidate, i, candidateDelay, start, end)})) : null,
    series,
  };
}
