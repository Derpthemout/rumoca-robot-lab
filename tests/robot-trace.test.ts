import {describe, expect, it} from 'vitest';
import {compareTraces, parseTrace} from '../src/robotics/trace-comparison';

function trace(times: number[], {
  names = ['knee', 'ankle'], offset = 0, edge = .06, flip = false, optional = true, epoch = 0, yaw = 0,
} = {}) {
  return {format: 'microduck-coupled-trace', version: 1, source: 'simulation',
    units: {time: 's', q: 'rad', command: 'rad'}, jointNames: names, quaternionOrder: 'w,x,y,z', supportOrder: ['left', 'right'],
    samples: times.map(t => ({
      time: epoch + t,
      q: names.map(name => name === 'knee' ? t + offset : -t),
      command: names.map(name => name === 'knee' ? .2 : -.1),
      ...(optional ? {
        imu: {orientation: [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)].map(a => flip ? -a : a)},
        support: [t >= edge, true],
      } : {}),
    })),
  };
}

const times = Array.from({length: 11}, (_, i) => i * .02);

describe('Microduck trace comparison', () => {
  it('compares elapsed time and matches reordered joints at different sample rates', () => {
    const a = parseTrace(trace(times));
    const b = parseTrace(trace([0, .04, .08, .12, .16, .2], {names: ['ankle', 'knee'], offset: .1, flip: true, epoch: 100}));
    const result = compareTraces(a, b);
    expect(result.comparedSamples).toBe(11);
    expect(result.joints[0].angleRmseDeg).toBeCloseTo(.1 * 180 / Math.PI);
    expect(result.joints[1].angleRmseDeg).toBeCloseTo(0);
    expect(result.joints[0].commandRmseDeg).toBe(0);
    expect(result.orientation?.rmseDeg).toBeCloseTo(0);
    expect(result.contacts?.[0].meanAbsoluteTimingMs).toBeCloseTo(20);
    expect(result.contacts?.[1].meanAbsoluteTimingMs).toBeNull();
  });

  it('applies the explicit delay to contacts and compares real orientation differences', () => {
    const a = parseTrace(trace(times)), b = parseTrace(trace(times, {edge: .04, yaw: Math.PI / 12}));
    const result = compareTraces(a, b, .02);
    expect(result.overlapSeconds).toBeCloseTo(.18);
    expect(result.contacts?.[0].disagreementFraction).toBe(0);
    expect(result.contacts?.[0].meanAbsoluteTimingMs).toBeCloseTo(0);
    expect(result.orientation?.peakDeg).toBeCloseTo(15);
  });

  it('omits absent channels and skips long sampling gaps', () => {
    const a = parseTrace(trace([...times, 1]));
    const b = parseTrace(trace([...times, 1], {optional: false}));
    const result = compareTraces(a, b);
    expect(result.orientation).toBeNull();
    expect(result.contacts).toBeNull();
    expect(result.expectedSamples).toBe(51);
    expect(result.comparedSamples).toBe(12);
  });

  it('rejects bad timestamps, inconsistent units and pairs with no overlap', () => {
    expect(() => parseTrace(trace([0, .1, .1]))).toThrow(/later/);
    expect(() => parseTrace({...trace(times), units: {time: 'ms', q: 'deg', command: 'rad'}})).toThrow(/seconds and radians/);
    const valid = parseTrace(trace(times));
    expect(() => compareTraces(valid, valid, 1)).toThrow(/overlap/);
  });
});
