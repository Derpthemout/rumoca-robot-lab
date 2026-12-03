import {compareTraces, parseTrace} from './trace-comparison';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
type Comparison = ReturnType<typeof compareTraces>;
const DEGREES = 180 / Math.PI;
const MAX_FILE_BYTES = 16 * 1024 * 1024;
const fixed = (value: number, places = 2) => value.toFixed(places);

function renderChart(canvas: HTMLCanvasElement, result: Comparison, index: number) {
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const {width, height} = canvas;
  const left = 72, right = width - 20, top = 16, bottom = height - 43;
  const series = result.series;
  let ymin = Infinity, ymax = -Infinity;
  for (const row of series) {
    ymin = Math.min(ymin, row.reference[index] * DEGREES, row.candidate[index] * DEGREES);
    ymax = Math.max(ymax, row.reference[index] * DEGREES, row.candidate[index] * DEGREES);
  }
  const pad = Math.max(.5, .08 * (ymax - ymin));
  ymin -= pad;
  ymax += pad;
  const firstTime = series[0].time, lastTime = series.at(-1)!.time;
  const x = (time: number) => left + (time - firstTime) / (lastTime - firstTime) * (right - left);
  const y = (angle: number) => bottom - (angle - ymin) / (ymax - ymin) * (bottom - top);
  ctx.fillStyle = '#111923';
  ctx.fillRect(0, 0, width, height);
  ctx.font = '20px system-ui';
  ctx.fillStyle = '#b5c8d7';
  ctx.strokeStyle = '#314150';
  ctx.lineWidth = 1;
  for (let i = 0; i <= 3; i++) {
    const angle = ymin + (ymax - ymin) * i / 3;
    ctx.fillText(fixed(angle, 1) + '°', 4, y(angle) + 6);
    ctx.beginPath();
    ctx.moveTo(left, y(angle));
    ctx.lineTo(right, y(angle));
    ctx.stroke();
  }
  ctx.textAlign = 'left';
  ctx.fillText(fixed(firstTime, 2) + ' s', left, height - 10);
  ctx.textAlign = 'right';
  ctx.fillText(fixed(lastTime, 2) + ' s', right, height - 10);
  ctx.textAlign = 'left';
  for (const key of ['reference', 'candidate'] as const) {
    ctx.beginPath();
    ctx.strokeStyle = key === 'reference' ? '#61d8c7' : '#ffc979';
    ctx.lineWidth = 3;
    ctx.setLineDash(key === 'candidate' ? [10, 5] : []);
    let previous = -Infinity;
    for (const row of series) {
      const draw = row.time - previous <= result.samplePeriodSeconds + 1e-9 ? 'lineTo' : 'moveTo';
      ctx[draw](x(row.time), y(row[key][index] * DEGREES));
      previous = row.time;
    }
    ctx.stroke();
  }
  ctx.setLineDash([]);
}

async function readTrace(input: HTMLInputElement) {
  const file = input.files?.[0];
  if (!file) throw Error('Select two trace files.');
  if (file.size > MAX_FILE_BYTES) throw Error('Use trace files under 16 MB.');
  const trace = parseTrace(JSON.parse((await file.text()).replace(/^\uFEFF/, '')));
  return {file: file.name, trace};
}

export function initTraceComparison(download: (name: string, text: string) => void) {
  const ref = $<HTMLInputElement>('traceRef');
  const candidate = $<HTMLInputElement>('traceCandidate');
  const delay = $<HTMLInputElement>('traceDelay');
  const submit = $<HTMLButtonElement>('traceRun');
  const exportButton = $<HTMLButtonElement>('traceExport');
  const resultPanel = $('traceResult');
  const status = $('traceStatus');
  const joint = $<HTMLSelectElement>('traceJoint');
  const chart = $<HTMLCanvasElement>('tracePlot');
  let result: Comparison | undefined;
  let report: unknown;
  let pending = false;

  function clear() {
    resultPanel.hidden = true;
    exportButton.disabled = true;
    result = undefined;
    report = undefined;
    status.textContent = '';
    submit.disabled = !ref.files?.length || !candidate.files?.length;
  }
  for (const input of [ref, candidate, delay]) input.addEventListener('change', clear);
  joint.addEventListener('change', () => {
    if (result) renderChart(chart, result, joint.selectedIndex);
  });

  submit.onclick = async () => {
    if (pending) return;
    clear();
    pending = true;
    for (const field of [ref, candidate, delay, submit]) field.disabled = true;
    status.textContent = 'Comparing traces…';
    try {
      const [a, b] = await Promise.all([readTrace(ref), readTrace(candidate)]);
      const comparison = compareTraces(a.trace, b.trace, delay.valueAsNumber);
      result = comparison;
      const {series, ...metrics} = comparison;
      report = {format: 'microduck-trace-comparison', version: 1,
        reference: {file: a.file, source: a.trace.source}, candidate: {file: b.file, source: b.trace.source}, ...metrics};
      status.textContent = fixed(comparison.overlapSeconds) + ' s overlap · ' + comparison.comparedSamples +
        '/' + comparison.expectedSamples + ' comparable samples' +
        (a.trace.source === 'simulation' && b.trace.source === 'simulation' ? ' · simulation comparison' : '');

      const rows = comparison.joints.map(item => {
        const row = document.createElement('tr');
        for (const value of [item.name, fixed(item.angleRmseDeg), fixed(item.anglePeakDeg), fixed(item.commandRmseDeg)]) {
          const cell = document.createElement('td');
          cell.textContent = value;
          row.append(cell);
        }
        return row;
      });
      $('traceRows').replaceChildren(...rows);
      joint.replaceChildren(...comparison.joints.map(item => new Option(item.name)));
      joint.selectedIndex = comparison.joints.reduce((best, item, i, items) =>
        item.angleRmseDeg > items[best].angleRmseDeg ? i : best, 0);
      $('traceImu').textContent = comparison.orientation ?
        'IMU orientation RMS ' + fixed(comparison.orientation.rmseDeg) + '° · peak ' + fixed(comparison.orientation.peakDeg) + '°' :
        'IMU orientation unavailable in one or both traces.';
      $('traceFeet').replaceChildren(...(comparison.contacts ?? []).map(foot => {
        const item = document.createElement('li');
        item.textContent = foot.foot + ' foot · ' + fixed(100 * foot.disagreementFraction, 1) + '% contact disagreement · ' +
          foot.matched + ' matched changes (' + foot.referenceEvents + ' reference, ' + foot.candidateEvents + ' candidate)' +
          (foot.meanAbsoluteTimingMs === null ? '' : ' · ' + fixed(foot.meanAbsoluteTimingMs, 1) + ' ms mean timing error');
        return item;
      }));
      $('traceNoFeet').hidden = comparison.contacts !== null;
      resultPanel.hidden = false;
      renderChart(chart, comparison, joint.selectedIndex);
      exportButton.disabled = false;
    } catch (error) {
      status.textContent = error instanceof Error ? error.message : String(error);
    } finally {
      pending = false;
      for (const field of [ref, candidate, delay, submit]) field.disabled = false;
      submit.disabled = !ref.files?.length || !candidate.files?.length;
    }
  };
  exportButton.onclick = () => {
    if (report) download('microduck-trace-comparison.json', JSON.stringify(report, null, 2));
  };
  clear();
}
