// Run after building: node scripts/check-robot-model-agreement.mjs <production-output-directory> [--agreement-out <file>]
// --agreement-out writes the browser model-agreement record (docs/evidence/rumoca-model-agreement-browser.json).
import assert from 'node:assert/strict';
import {resolve} from 'node:path';
import {readFile,writeFile} from 'node:fs/promises';
import {chromium} from '@playwright/test';
import {preview} from 'vite';

if (!process.argv[2]) throw Error('Provide the production build output directory');
const server = await preview({build: {outDir: resolve(process.argv[2])},
  preview: {host: '127.0.0.1', port: 5213, strictPort: true}});
let browser;
try {
  browser = await chromium.launch({channel: 'msedge', headless: true});
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  page.on('console', message => {if (message.type() === 'error') errors.push(message.text());});
  await page.goto('http://127.0.0.1:5213/robot.html');
  // Controls live in tab panels: open the panel holding an element before using it.
  const ui=selector=>new Proxy({},{get:(_,method)=>async(...args)=>{
    await page.evaluate(sel=>{
      const panel=document.querySelector(sel)?.closest('.tab-panel');
      if(panel&&!panel.classList.contains('active'))document.querySelector('.tabs [data-tab="'+panel.dataset.panel+'"]').click();
    },selector);
    return page.locator(selector)[method](...args);
  }});
  await ui('#liveSensor').check({timeout: 60000});
  await ui('#coupledOpen').click({timeout: 60000});
  await page.waitForFunction(() =>
    document.querySelector('#coupledModel').textContent.includes('Rumoca geometry checked') ||
    document.querySelector('#coupledState').textContent.includes('Error'), {}, {timeout: 60000});
  assert.match(await ui('#coupledModel').innerText(), /Rumoca geometry checked \(3 poses\)/);
  await ui('#coupledStep').click();
  await page.waitForFunction(() => document.querySelector('#coupledState').textContent.startsWith('0.02 s'));
  await ui('#coupledRun').click();
  await page.waitForFunction(() => parseFloat(document.querySelector('#coupledState').textContent) >= .42);
  await ui('#coupledPause').click();
  const exportTrace = async () => {
    const download = page.waitForEvent('download');
    await ui('#coupledExport').click();
    return JSON.parse(await readFile(await (await download).path(), 'utf8'));
  };
  const trace = await exportTrace();
  assert.equal(trace.model.modelAgreement.poses, 3);
  assert.ok(trace.model.modelAgreement.maxPositionErrorMetres <= 1e-6);
  assert.ok(trace.model.modelAgreement.maxRotationElementError <= 1e-6);
  assert.ok(trace.sensors.length >= 3);
  assert.equal(trace.sensorCapped, false);
  for (const [index, capture] of trace.sensors.entries()) {
    assert.equal(capture.kind, 'depth');
    assert.equal(capture.mount.name, 'head_camera');
    assert.equal(capture.ranges.length, 48 * 32);
    assert.ok(Math.abs(capture.simulationTime - index * .2) < 1e-9);
    assert.ok(trace.samples.some(sample => sample.time === capture.simulationTime));
  }
  const [first, second] = trace.sensors;
  assert.ok(Math.hypot(...first.frame.position.map((v, i) => v - second.frame.position[i])) > .01);
  assert.notDeepEqual(first.ranges, second.ranges);

  await ui('#liveSensor').uncheck();
  await ui('#coupledReset').click();
  await page.waitForFunction(() => document.querySelector('#coupledState').textContent.startsWith('0.00 s'));
  await ui('#mount').selectOption({label: 'trunk_base'});
  await ui('#sensor').selectOption('lidar');
  await ui('#sy').fill('0.03');
  await ui('#sw').fill('20');
  await ui('#capture').click();
  await page.waitForFunction(() => document.querySelector('#sensor-status').textContent.includes('returns'));
  const resetTrace = await exportTrace();
  assert.equal(resetTrace.samples.length, 1);
  assert.equal(resetTrace.sensors.length, 1);
  const [lidar] = resetTrace.sensors;
  assert.equal(lidar.simulationTime, 0);
  assert.equal(lidar.kind, 'lidar');
  assert.equal(lidar.ranges.length, 128);
  assert.deepEqual(lidar.mount, {name: 'trunk_base', offset: [0, .03, 0], rpyDegrees: [0, 0, 20]});
  const [x, y, z] = resetTrace.samples[0].root.position;
  const roll = 15 * Math.PI / 180;
  const yaw = 20 * Math.PI / 180;
  assert.ok(Math.hypot(lidar.frame.position[0] - x, lidar.frame.position[1] - y - .03 * Math.cos(roll),
    lidar.frame.position[2] - z - .03 * Math.sin(roll)) < 1e-9);
  assert.ok(Math.abs(lidar.frame.rotation[0] - Math.cos(yaw)) < 1e-9);
  assert.ok(lidar.ranges.some(range => range !== null));
  // Roadmap B3b: with self-occlusion on, a trunk depth sensor looking down at the legs loses the returns the legs block.
  const captureStatus = async () => {
    await page.evaluate(() => { document.querySelector('#sensor-status').dataset.returns = ''; });
    await ui('#capture').click();
    await page.waitForFunction(() => document.querySelector('#sensor-status').dataset.returns !== '');
    return page.evaluate(() => ({...document.querySelector('#sensor-status').dataset}));
  };
  await ui('#sensor').selectOption('depth');
  await ui('#sy').fill('0');await ui('#sw').fill('0');await ui('#sp').fill('60');
  const openView = await captureStatus();
  await ui('#selfOcclusion').check();
  await page.waitForFunction(() => document.querySelector('#selfOcclusion').dataset.ready === 'true', {}, {timeout: 30000});
  const occludedView = await captureStatus();
  await ui('#selfOcclusion').uncheck();
  const restoredView = await captureStatus();
  assert.equal(openView.blocked, '');
  assert.ok(Number(occludedView.blocked) > 0);
  assert.ok(Number(occludedView.returns) < Number(openView.returns));
  assert.deepEqual(restoredView, openView);
  // Roadmap B6: seeded depth noise is repeatable at one step, reports its dropped pixels and switches off exactly.
  await ui('#depthNoise').check();
  const noisyView = await captureStatus(), noisyAgain = await captureStatus();
  await ui('#depthNoise').uncheck();
  const noiseOffView = await captureStatus();
  assert.deepEqual(noisyAgain, noisyView);
  assert.ok(Number(noisyView.depthDropped) > 0);
  assert.notEqual(noisyView.ranges, openView.ranges);
  assert.equal(openView.depthDropped, '');
  assert.deepEqual(noiseOffView, openView);
  const depthNoise = {droppedPixels: Number(noisyView.depthDropped), returnsOff: Number(openView.returns), returnsOn: Number(noisyView.returns)};
  console.log('depth noise', JSON.stringify(depthNoise));
  const selfOcclusion = {returnsOff: Number(openView.returns), returnsOn: Number(occludedView.returns), blockedRays: Number(occludedView.blocked)};
  await ui('#sp').fill('0');await ui('#sy').fill('0.03');await ui('#sw').fill('20');
  await ui('#sensor').selectOption('lidar');
  await ui('#levelLidar').check();
  await ui('#liveSensor').check();
  await ui('#coupledWalk').click();
  await page.waitForFunction(() => document.querySelector('#walkStatus').textContent.startsWith('Passed'), {}, {timeout: 45000});
  const walk = await exportTrace();
  assert.ok(walk.sensors.length > 10);
  assert.ok(walk.sensors.every(scan => scan.placement === 'level-root' && scan.frame.position[2] === .135));
  await ui('#lidarReplay summary').click();
  await ui('#replayFile').setInputFiles({name:'microduck-walk.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(walk))});
  const exportReplay = async () => {
    const download = page.waitForEvent('download');
    await ui('#exportLidarReplay').click();
    return JSON.parse(await readFile(await (await download).path(), 'utf8'));
  };
  const replayWalk = async () => {
    await ui('#replayLidar').click();
    return exportReplay();
  };
  const report = await replayWalk();
  assert.deepEqual(await replayWalk(), report);
  assert.equal(report.loss, null);
  assert.deepEqual(report.skipped, []);
  assert.equal(report.map.scans, walk.sensors.length);
  const [firstPose,lastPose] = [report.map.history[0],report.map.history.at(-1)];
  assert.ok(Math.hypot(lastPose.estimate.x-firstPose.estimate.x,lastPose.estimate.y-firstPose.estimate.y) > .1);
  assert.ok(lastPose.positionError < .02);
  await ui('#planReplayRoute').click();
  assert.match(await ui('#replayRouteStatus').innerText(), /waypoints/);
  const planned = await exportReplay();
  const route = planned.route;
  assert.equal(route.startTimeSeconds, 0);
  assert.equal(route.footprintRadiusMetres, .1);
  assert.deepEqual(route.requestedGoal, [.128, -.126]);
  assert.ok(route.points.length > 2);
  assert.deepEqual(planned.map, report.map);
  const goldPixels = () => ui('#replayMap').evaluate(canvas => {
    const pixels = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data;
    let total = 0;
    for (let i = 0; i < pixels.length; i += 4) {
      if (pixels[i] === 255 && pixels[i + 1] === 204 && pixels[i + 2] === 105) total++;
    }
    return total;
  });
  assert.ok(await goldPixels() > 0);
  await ui('#runReplayRoute').click();
  try {
    await page.waitForFunction(() => {
      const text=document.querySelector('#replayRunStatus').textContent;
      return /^(Passed|True goal tolerance missed|Fall detected|Tracking lost|Route timed out|Error)/.test(text);
    }, {}, {timeout: 45000});
  } catch (error) {
    throw Error('Replay route did not finish: '+await ui('#replayRunStatus').innerText(), {cause:error});
  }
  assert.match(await ui('#replayRunStatus').innerText(), /^Passed/);
  const executed=await exportTrace();
  const outcome=executed.navigation;
  assert.deepEqual(outcome.replay.route,route);
  assert.equal(outcome.visited,outcome.waypoints.length);
  assert.equal(outcome.holdTime,2);
  assert.ok(outcome.replay.trueGoalErrorMetres<=.038);
  const finalRoot=executed.samples.at(-1).root.position,goal=route.points.at(-1);
  assert.ok(Math.abs(outcome.replay.trueGoalErrorMetres-Math.hypot(finalRoot[0]-goal[0],finalRoot[1]-goal[1]))<1e-9);
  await ui('#replayTestBlock').check();
  await ui('#runReplayRoute').click();
  try {
    await page.waitForFunction(() => /^(Stopped for obstacle|Obstacle stop failed|Tracking lost|Fall detected|Passed|Error)/
      .test(document.querySelector('#replayRunStatus').textContent), {}, {timeout:30000});
  } catch(error) {
    throw Error('Obstacle stop trial did not finish: '+await ui('#replayRunStatus').innerText(),{cause:error});
  }
  assert.match(await ui('#replayRunStatus').innerText(),/^Stopped for obstacle/);
  const blockedTrace=await exportTrace();
  const blocked=blockedTrace.navigation;
  const obstacle=blocked.replay.obstacleTrial;
  const obstruction=blocked.replay.obstruction;
  assert.ok(Math.abs(obstacle.appearedAtSeconds-.8)<1e-9);
  assert.ok(obstruction.detectedAtSeconds-obstacle.appearedAtSeconds<=.101);
  assert.equal(obstacle.robotContactFrames,0);
  const obstacleSamples=blockedTrace.samples.filter(sample=>sample.testObstacle);
  assert.ok(obstacleSamples.length>20);
  assert.ok(obstacleSamples.every(sample=>sample.testObstacle.robotContacts===0));
  assert.ok(Math.hypot(...blockedTrace.samples.at(-1).root.linearVelocity)<.04);
  await ui('#replayGX').fill('2.5');
  await ui('#replayGY').fill('2.5');
  assert.equal(await goldPixels(), 0);
  await ui('#planReplayRoute').click();
  // Roadmap C5: a circle refusal now also tries the body planner in the worker, so the message arrives asynchronously.
  await page.waitForFunction(() => document.querySelector('#replayRouteStatus').textContent !== '' && !document.querySelector('#planReplayRoute').disabled, {}, {timeout: 60000});
  assert.match(await ui('#replayRouteStatus').innerText(), /lacks observed clearance/);
  assert.equal((await exportReplay()).route, undefined);
  const stressWalk = async () => {
    await ui('#stressLidarReplay').click();
    const download = page.waitForEvent('download');
    await ui('#exportLidarStress').click();
    return JSON.parse(await readFile(await (await download).path(), 'utf8'));
  };
  const stress = await stressWalk();
  assert.equal(stress.seed, 42);
  assert.equal(stress.version, 2);
  assert.equal(stress.trials.length, 5);
  assert.equal(await ui('#lidarStressRows tr').count(), 5);
  assert.deepEqual(await stressWalk(), stress);
  assert.deepEqual(await replayWalk(), report);
  assert.equal(stress.trials[0].scansMapped, report.map.scans);
  assert.equal(stress.trials[0].lastPositionErrorMetres, lastPose.positionError);
  assert.equal(stress.trials[1].returnsRemoved, 0);
  assert.ok(stress.trials[2].returnsRemoved > 0);
  assert.equal(stress.trials[2].missingRaysIgnored, stress.trials[2].returnsRemoved);
  assert.equal(stress.trials[3].missingRaysIgnored, stress.trials[3].returnsRemoved);
  assert.ok(Number.isInteger(stress.trials[3].freeWhereBaselineOccupied));
  assert.equal(stress.trials[4].scansMapped, 1);
  assert.equal(stress.trials[4].missingRaysIgnored, 0);
  assert.equal(stress.trials[4].freeWhereBaselineOccupied, null);
  assert.equal(stress.trials[4].trackingLoss.time, walk.sensors[1].simulationTime);
  const interactiveBeforeBatch=await exportTrace();
  const runScenarios=async()=>{
    await ui('#obstacleScenariosRun').click();
    await page.waitForFunction(()=>!document.querySelector('#obstacleScenariosStatus').textContent.startsWith('Running'),{}, {timeout:120000});
    assert.match(await ui('#obstacleScenariosStatus').innerText(),/expected outcomes matched/);
    const download=page.waitForEvent('download');
    await ui('#obstacleScenariosExport').click();
    return JSON.parse(await readFile(await(await download).path(),'utf8'));
  };
  const scenarios=await runScenarios();
  assert.equal(scenarios.results.length,6);
  assert.equal(scenarios.passed,true,JSON.stringify(scenarios.results,null,2));
  assert.deepEqual(await runScenarios(),scenarios);
  assert.deepEqual(await exportTrace(),interactiveBeforeBatch);
  await ui('#detourScenariosRun').click();
  await page.waitForFunction(()=>!document.querySelector('#detourScenariosStatus').textContent.startsWith('Running'),{}, {timeout:120000});
  assert.match(await ui('#detourScenariosStatus').innerText(),/expected outcomes matched/);
  const detourDownload=page.waitForEvent('download');
  await ui('#detourScenariosExport').click();
  const detourScenarios=JSON.parse(await readFile(await(await detourDownload).path(),'utf8'));
  assert.equal(detourScenarios.passed,true,JSON.stringify(detourScenarios.results,null,2));
  assert.equal(detourScenarios.results.filter(result=>result.actual==='passed').length,3);
  assert.deepEqual(await exportTrace(),interactiveBeforeBatch);

  await ui('#virtualLidarSettings summary').click();
  await ui('#configuredLidar').check();
  await ui('#lidarRays').selectOption('64');
  await ui('#lidarRate').selectOption('10');
  await ui('#lidarHeight').fill('.14');
  await ui('#lidarRange').fill('2.5');
  await ui('#lidarNoise').fill('1');
  await ui('#lidarDropout').fill('2');
  await ui('#lidarLatency').fill('40');
  await ui('#coupledWalk').click();
  await page.waitForFunction(() => document.querySelector('#walkStatus').textContent.startsWith('Passed'), {}, {timeout:45000});
  const configuredWalk=await exportTrace();
  const config=configuredWalk.sensors[0].lidarConfig;
  assert.equal(config.rays,64);
  assert.equal(config.rateHz,10);
  assert.equal(config.rangeMetres,2.5);
  assert.equal(config.heightMetres,.14);
  assert.equal(config.noiseHalfWidthMetres,.001);
  assert.equal(config.dropoutProbability,.02);
  assert.ok(configuredWalk.sensors.length>10);
  assert.ok(configuredWalk.sensors.some(scan=>scan.missingRays.length));
  assert.ok(configuredWalk.sensors.every(scan=>scan.ranges.length===64&&
    Math.abs(scan.deliveryTimeSeconds-scan.captureTimeSeconds-.04)<1e-9));
  await ui('#replayFile').setInputFiles({name:'configured-walk.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(configuredWalk))});
  const configuredReplay=await replayWalk();
  assert.deepEqual(configuredReplay.lidarConfig,config);
  assert.equal(configuredReplay.loss,null);
  assert.equal(configuredReplay.skipped.length,0);
  assert.equal(configuredReplay.map.scans,configuredWalk.sensors.length);
  await ui('#replayGX').fill('.128');
  await ui('#replayGY').fill('-.126');
  await ui('#planReplayRoute').click();
  await ui('#replayTestBlock').uncheck();
  await ui('#runReplayRoute').click();
  await page.waitForFunction(()=>/^(Passed|Route clearance refused|True goal tolerance missed|Route timed out|Tracking lost|Fall detected)/
    .test(document.querySelector('#replayRunStatus').textContent),{}, {timeout:45000});
  const configuredExecution=(await exportTrace()).navigation;
  assert.equal(configuredExecution.phase,'passed',JSON.stringify(configuredExecution));
  const sensorUse=configuredExecution.replay.lidar;
  assert.deepEqual(sensorUse.config,config);
  assert.ok(sensorUse.scansUsed>10);
  assert.ok(Math.abs(sensorUse.lastDeliverySeconds-sensorUse.lastCaptureSeconds-.04)<1e-9);

  // Roadmap B4: loop closure and relocalization on the committed loop traces reproduce the Node reference exactly.
  const loopReference=JSON.parse(await readFile('docs/evidence/loop-closure/lab-reference.json','utf8'));
  const exportLoopLab=async button=>{
    const download=page.waitForEvent('download');
    await ui(button).click();
    return JSON.parse(await readFile(await (await download).path(),'utf8'));
  };
  // Roadmap B4 with B4a: the mapping path uses engine-independent sin, cos and atan2 (det-math.ts), so every key,
  // every value and every number must equal the Node reference exactly. Differences are still counted for the report.
  const compareToNode=(got,want,path='',acc={maxAbs:0,maxRel:0,numbers:0,differing:0})=>{
    if(typeof want==='number'&&typeof got==='number'){
      acc.numbers++;
      if(!Object.is(got,want)){acc.differing++;const abs=Math.abs(got-want);acc.maxAbs=Math.max(acc.maxAbs,abs);
        acc.maxRel=Math.max(acc.maxRel,abs/Math.max(Math.abs(want),1e-12));}
    } else if(want!==null&&typeof want==='object'){
      assert.equal(got!==null&&typeof got==='object',true,path);
      assert.deepEqual(Object.keys(got).sort(),Object.keys(want).sort(),path);
      for(const k of Object.keys(want))compareToNode(got[k],want[k],path+'.'+k,acc);
    } else assert.equal(got,want,path);
    return acc;
  };
  const loopLab=[];
  for(const reference of loopReference.traces){
    const trace=await readFile(`docs/evidence/loop-closure/${reference.name}.json`);
    await ui('#replayFile').setInputFiles({name:reference.name+'.json',mimeType:'application/json',buffer:trace});
    await replayWalk();
    await ui('#closeLoops').click();
    const closure=await exportLoopLab('#exportLoopClosure');
    const closureDiff=compareToNode(closure,reference.loopClosure,reference.name+' loop closure');
    assert.equal(closureDiff.differing,0,JSON.stringify(closureDiff));
    const relocalized=[],relocalizationDiff={maxAbs:0,maxRel:0,numbers:0,differing:0};
    for(const expected of reference.relocalization){
      await ui('#lossSeed').fill(String(expected.seed));
      await ui('#relocalize').click();
      const result=await exportLoopLab('#exportRelocalization');
      compareToNode(result,expected,`${reference.name} relocalization seed ${expected.seed}`,relocalizationDiff);
      assert.equal(relocalizationDiff.differing,0,JSON.stringify(relocalizationDiff));
      relocalized.push(result.status);
    }
    assert.match(await ui('#loopClosureStatus').innerText(),new RegExp(`${closure.accepted} accepted`));
    loopLab.push({trace:reference.name,attempts:closure.attempts.length,accepted:closure.accepted,poses:closure.poses.length,relocalized,
      closureDifference:closureDiff,relocalizationDifference:relocalizationDiff});
  }
  // Roadmap C5: chosen-pose previews with the body-planner fallback equal the Node reference; one body route runs.
  const labRouteReference=JSON.parse(await readFile('docs/evidence/body-planner/lab-reference.json','utf8'));
  const labRouteSpecs=[{id:'away-west',start:[.225,.025,180],goal:[-.125,.025]},{id:'away-then-south',start:[.225,-.075,180],goal:[-.075,-.325]},
    {id:'open-floor',start:[.025,.025,0],goal:[-.225,.025]}];
  await ui('#replayFile').setInputFiles({name:'reference-walk-trace.json',mimeType:'application/json',
    buffer:await readFile('docs/evidence/body-planner/reference-walk-trace.json')});
  await replayWalk();
  await ui('#replayStart').selectOption('chosen');
  const previewLabRoute=async spec=>{
    for(const [id,value] of [['#replaySX',spec.start[0]],['#replaySY',spec.start[1]],['#replaySH',spec.start[2]],['#replayGX',spec.goal[0]],['#replayGY',spec.goal[1]],['#replayRadius',.1]])
      await ui(id).fill(String(value));
    await ui('#planReplayRoute').click();
    await page.waitForFunction(()=>document.querySelector('#replayRouteStatus').textContent!==''&&!document.querySelector('#planReplayRoute').disabled,{}, {timeout:60000});
    return {route:(await exportReplay()).route,status:await ui('#replayRouteStatus').innerText()};
  };
  const labRoutes=[];
  for(const spec of labRouteSpecs){
    const {route:planned,status}=await previewLabRoute(spec),reference=labRouteReference.routes.find(r=>r.id===spec.id);
    assert.deepEqual(planned,reference.plan.route,spec.id);
    assert.match(status,reference.plan.planner==='body'?/^Body planner \(circle refused: /:/^Circle planner · /,spec.id);
    labRoutes.push({id:spec.id,planner:reference.plan.planner,waypoints:planned.points.length-1});
  }
  await previewLabRoute(labRouteSpecs[0]);
  await ui('#replayTestBlock').uncheck();
  await ui('#runReplayRoute').click();
  await page.waitForFunction(()=>/^(Passed|Route clearance refused|True goal tolerance missed|Route timed out|Tracking lost|Fall detected|Obstacle|Stopped)/
    .test(document.querySelector('#replayRunStatus').textContent),{}, {timeout:60000});
  const labExecution=await exportTrace(),labNode=labRouteReference.routes[0].execution;
  assert.equal(labExecution.navigation.phase,'passed',JSON.stringify(labExecution.navigation));
  assert.equal(labExecution.navigation.replay.sceneContactSubsteps,0);
  assert.ok(labExecution.navigation.replay.trueGoalErrorMetres<=.038);
  assert.equal(labExecution.navigation.replay.route.bodyPlanned.initialYaw,Math.PI);
  const labFinalRoot=labExecution.samples.at(-1).root.position;
  labRoutes.push({run:'away-west',phase:'passed',trueGoalErrorMetres:labExecution.navigation.replay.trueGoalErrorMetres,
    goalErrorDifferenceFromNode:Math.abs(labExecution.navigation.replay.trueGoalErrorMetres-labNode.trueGoalErrorMetres),
    finalRootDifferenceFromNode:Math.max(...labFinalRoot.map((v,i)=>Math.abs(v-labNode.finalRoot[i])))});
  console.log('lab routes',JSON.stringify(labRoutes));
  await ui('#replayStart').selectOption('first');
  const beforeRecovery=await exportTrace();
  await ui('#recoveryRun').click();
  await page.waitForFunction(()=>!document.querySelector('#recoveryStatus').textContent.startsWith('Running'),{}, {timeout:120000});
  assert.match(await ui('#recoveryStatus').innerText(),/held-out pushes/);
  const recoveryDownload=page.waitForEvent('download');
  await ui('#recoveryExport').click();
  const recovery=JSON.parse(await readFile(await(await recoveryDownload).path(),'utf8'));
  const nodeRecovery=JSON.parse(await readFile(new URL('../docs/evidence/push-recovery/browser-comparison-node.json',import.meta.url),'utf8'));
  // Discrete outcomes must match exactly; floats may differ only in their last bits between V8 builds.
  let recoveryMaxRelative=0;
  const sameRecovery=(a,b,path)=>{
    if(typeof a==='number'&&typeof b==='number'){
      if(Number.isInteger(a)&&Number.isInteger(b)){assert.equal(a,b,path);return;}
      const relative=Math.abs(a-b)/Math.max(1e-12,Math.abs(a),Math.abs(b));
      recoveryMaxRelative=Math.max(recoveryMaxRelative,relative);
      assert.ok(relative<=1e-12,`${path}: ${a} vs ${b}`);return;
    }
    if(a&&typeof a==='object'){
      assert.deepEqual(Object.keys(a),Object.keys(b),path);
      for(const key of Object.keys(a))sameRecovery(a[key],b[key],path+'.'+key);return;
    }
    assert.equal(a,b,path);
  };
  // Ten-second two-push episodes pass through several contact and controller switches, so last-bit
  // differences between V8 builds grow; their discrete outcomes must match, continuous values are reported.
  const {repeated:browserRepeated,summary:{repeated:browserRepeatedSummary,...browserSummary},...browserRest}=recovery;
  const {repeated:nodeRepeated,summary:{repeated:nodeRepeatedSummary,...nodeSummary},...nodeRest}=nodeRecovery;
  sameRecovery({...browserRest,summary:browserSummary},{...nodeRest,summary:nodeSummary},'recovery');
  const repeatedDiscrete=o=>({seed:o.seed,push:o.push,steps:o.steps,success:o.success,fallen:o.fallen,limitViolationSteps:o.limitViolationSteps,
    secondPush:o.repeated.secondPush,secondPushAtSeconds:o.repeated.secondPushAtSeconds===null?null:Math.round(o.repeated.secondPushAtSeconds*50),
    switches:o.repeated.switchesAtSeconds.map(t=>Math.round(t*50)),handBacks:o.repeated.handBacksAtSeconds.map(t=>Math.round(t*50)),touchdowns:o.repeated.touchdowns});
  if(process.env.RECOVERY_BROWSER_DUMP)await writeFile(process.env.RECOVERY_BROWSER_DUMP,JSON.stringify(recovery,null,1));
  assert.deepEqual(browserRepeated.map(repeatedDiscrete),nodeRepeated.map(repeatedDiscrete));
  let repeatedMaxRelative=0;
  for(const [a,b] of [[browserRepeatedSummary.meanReturn,nodeRepeatedSummary.meanReturn],[browserRepeatedSummary.meanEffort,nodeRepeatedSummary.meanEffort],
    ...browserRepeated.map((o,i)=>[o.repeated.driftMetres,nodeRepeated[i].repeated.driftMetres])])
    repeatedMaxRelative=Math.max(repeatedMaxRelative,Math.abs(a-b)/Math.max(1e-12,Math.abs(a),Math.abs(b)));
  for(const o of browserRepeated)if(o.success)assert.ok(o.repeated.finalJointErrorRad<=.01);
  assert.deepEqual(await exportTrace(),beforeRecovery);
  assert.equal(await page.locator('#recoveryRows tr').count(),5);

  // Push Lab: a seeded episode replays the comparison's outcome exactly, and plays back in the 3D view.
  await ui('input[name=pushSource][value=seed] + span').click();
  await ui('#pushSeed').fill('1000003');
  await ui('#pushController').selectOption('handBack');
  // Roadmap A5: each evaluated terrain shows its held-out result.
  await ui('#pushTerrain').selectOption('slope-side-5');
  assert.match(await ui('#pushTerrainHint').innerText(),/99\/100 recovered/);
  await ui('#pushTerrain').selectOption('step-down-1cm-near');
  assert.match(await ui('#pushTerrainHint').innerText(),/aimed within 45° of the edge: 100\/100 recovered/);
  await ui('#pushTerrain').selectOption('flat');
  assert.ok(await page.locator('#pushTerrainHint').isHidden());
  await ui('#pushRun').click();
  await page.waitForFunction(()=>{const t=document.querySelector('#pushStatus').textContent;return t!==''&&!t.startsWith('Running');},{}, {timeout:120000});
  assert.match(await ui('#pushStatus').innerText(),/^Simulated .* Playing back in the 3D view\.$/);
  assert.ok(await page.locator('#playback').isVisible());
  await page.waitForFunction(()=>document.querySelector('#hudMode').textContent.startsWith('Push test replay'));
  const pushDownload=page.waitForEvent('download');
  await ui('#pushExport').click();
  const pushEpisode=JSON.parse(await readFile(await(await pushDownload).path(),'utf8'));
  assert.equal(pushEpisode.format,'push-lab-episode');
  assert.deepEqual(pushEpisode.outcome,recovery.handBack[3]);
  assert.equal(pushEpisode.samples.length,pushEpisode.outcome.steps+1);
  // Live push on the open coupled simulation.
  await ui('#livePushHeading').fill('90');
  await ui('#livePush').click();
  await page.waitForFunction(()=>document.querySelector('#livePushStatus').textContent.startsWith('Push 1:'));
  assert.ok(await page.locator('#playback').isHidden());
  const livePush=await ui('#livePushStatus').innerText();
  assert.match(livePush,/^Push 1: 0\.25 m\/s to the left at /);

  await ui('#coupledExit').click();
  await page.waitForFunction(() => document.querySelector('#engine').textContent.startsWith('Rumoca'));

  // Roadmap E2: the second robot loads in Edge with pinned files, Rumoca geometry and a short policy walk.
  await ui('#go1Panel summary').click();
  await ui('#go1Check').click();
  await page.waitForFunction(() => /^(Passed|Failed|Error)/.test(document.querySelector('#go1Status').textContent), {}, {timeout: 120000});
  const go1 = await ui('#go1Status').innerText();
  assert.match(go1, /^Passed: 11 files match their hashes; Rumoca geometry checked \(4 poses, max /);
  const go1Walk = Number(go1.match(/walked (-?[\d.]+) m/)[1]);
  assert.ok(go1Walk > .3, go1);

  // Roadmap E3: the robot selector switches to an interactive Go1 and back to an unchanged Microduck.
  const exportExperiment = async () => {
    const download = page.waitForEvent('download');
    await ui('#export').click();
    return JSON.parse(await readFile(await (await download).path(), 'utf8'));
  };
  const microduckBefore = await exportExperiment();
  const openGo1 = async () => {
    await ui('input[name=robot][value=go1] + span').click();
    await page.waitForFunction(() => document.querySelector('#go1LabModel').dataset.initial || /Error/.test(document.querySelector('#go1LabState').textContent), {}, {timeout: 120000});
    return page.evaluate(() => document.querySelector('#go1LabModel').dataset.initial);
  };
  const go1Initial = await openGo1();
  const go1Model = await ui('#go1LabModel').innerText();
  assert.match(go1Model, /^11 files match their hashes · Rumoca and MuJoCo agree on 4 poses \(max /);
  assert.ok(Number(go1Model.match(/max ([\d.e+-]+) m/)[1]) <= 1e-6, go1Model);
  for (const hidden of ['#tab-push', '#tab-navigate', '#tab-sensors', '#tab-joints', '#coupledOpen', '#livePush'])
    assert.ok(await page.locator(hidden).isHidden(), hidden);
  const go1Time = () => page.evaluate(() => JSON.parse(document.querySelector('#go1LabState').dataset.state).time);
  const segment = () => page.evaluate(() => Object.fromEntries(Object.entries(document.querySelector('#go1LabSegment').dataset).map(([k, v]) => [k, Number(v)])));
  const runSegment = async seconds => {
    await ui('#go1Run').click();
    await page.waitForFunction(s => Number(document.querySelector('#go1LabSegment').dataset.duration) >= s, seconds, {timeout: 60000});
    await ui('#go1Pause').click();
    await page.waitForFunction(() => !document.querySelector('#go1Run').disabled);
    return segment();
  };
  const go1Stand = await runSegment(2);
  assert.ok(go1Stand.maxTilt <= 5 && go1Stand.drift <= .05, JSON.stringify(go1Stand));
  await page.evaluate(() => {const r = document.querySelector('#go1Forward'); r.value = '0.5'; r.dispatchEvent(new Event('input'));});
  const go1Forward = await runSegment(2);
  assert.ok(go1Forward.forward >= .5 && go1Forward.forward <= 1.5 && go1Forward.maxTilt <= 15 && go1Forward.minHeight >= .18, JSON.stringify(go1Forward));
  assert.ok(await go1Time() >= 4);
  await ui('#go1Reset').click();
  await page.waitForFunction(() => JSON.parse(document.querySelector('#go1LabState').dataset.state).time === 0);
  assert.equal(await page.evaluate(() => document.querySelector('#go1LabState').dataset.state), go1Initial);
  // Roadmap E4: seeded Go1 push tests in the lab match the Node held-out record in success, fall and settle time.
  const go1PushReference = JSON.parse(await readFile('docs/evidence/go1-push/held-out.json', 'utf8')).contract.episodes;
  const go1Pushes = [];
  for (const seed of [9000000, 9000001, 9000002]) {
    await ui('#go1PushSeed').fill(String(seed));
    await ui('#go1PushTest').click();
    await page.waitForFunction(() => document.querySelector('#go1PushStatus').dataset.outcome, {}, {timeout: 120000});
    await page.waitForFunction(() => !document.querySelector('#go1PushTest').disabled, {}, {timeout: 60000});
    const browser = JSON.parse(await page.evaluate(() => document.querySelector('#go1PushStatus').dataset.outcome));
    const node = go1PushReference.find(e => e.seed === seed);
    for (const key of ['seed', 'success', 'fallen', 'fellAtSeconds', 'settledAtSeconds', 'steps', 'limitViolationSteps'])
      assert.deepEqual(browser[key], node[key], `Go1 push ${seed}: ${key}`);
    const continuous = ['peakTiltDeg', 'minHeightMetres', 'driftMetres', 'finalTiltDeg', 'finalSpeed'];
    const maxAbs = Math.max(...continuous.map(k => Math.abs(browser[k] - node[k])), Math.abs(browser.push.speed - node.push.speed), Math.abs(browser.push.headingRad - node.push.headingRad));
    go1Pushes.push({seed, success: browser.success, settledAtSeconds: browser.settledAtSeconds, maxAbsDifference: maxAbs});
    assert.match(await ui('#go1PushStatus').innerText(), new RegExp(`^Seed ${seed}: [\\d.]+ m/s push toward`));
    assert.equal(await page.evaluate(() => document.querySelector('#go1LabState').dataset.state), go1Initial);
  }
  console.log('go1 pushes', JSON.stringify(go1Pushes));
  // Roadmap E6: the north-west fixture route in the Go1-scale lab equals the Node record exactly.
  const go1RouteReference = JSON.parse(await readFile('docs/evidence/go1-route/fixtures.json', 'utf8')).routes.find(r => r.id === 'north-west');
  await ui('#go1RouteFixture').selectOption('north-west');
  await ui('#go1RouteTest').click();
  await page.waitForFunction(() => document.querySelector('#go1RouteStatus').dataset.outcome, {}, {timeout: 240000});
  await page.waitForFunction(() => !document.querySelector('#go1RouteTest').disabled, {}, {timeout: 60000});
  const go1Route = JSON.parse(await page.evaluate(() => document.querySelector('#go1RouteStatus').dataset.outcome));
  assert.equal(go1Route.phase, 'passed', JSON.stringify(go1Route));
  for (const key of ['phase', 'trueGoalErrorMetres', 'finalRoot', 'endSeconds', 'sceneContactSteps', 'minBodyClearanceMetres', 'waypoints'])
    assert.deepEqual(go1Route[key], go1RouteReference[key], `Go1 route north-west: ${key}`);
  assert.match(await ui('#go1RouteStatus').innerText(), /^north-west: Passed at /);
  assert.equal(await page.evaluate(() => document.querySelector('#go1LabState').dataset.state), go1Initial);
  console.log('go1 route', JSON.stringify({phase: go1Route.phase, trueGoalErrorMetres: go1Route.trueGoalErrorMetres, endSeconds: go1Route.endSeconds}));
  await ui('input[name=robot][value=microduck] + span').click();
  await page.waitForFunction(() => document.querySelector('#coupledState').textContent.startsWith('Microduck'));
  assert.equal(await ui('#coupledState').innerText(), 'Microduck restored exactly as it was before switching robots.');
  assert.deepEqual(await exportExperiment(), microduckBefore);
  await ui('#coupledOpen').click();
  await page.waitForFunction(() => document.querySelector('#coupledModel').textContent.includes('Rumoca geometry checked'), {}, {timeout: 60000});
  await ui('#coupledExit').click();
  await page.waitForFunction(() => document.querySelector('#coupledState').textContent === 'Simulation closed.');
  assert.equal(await openGo1(), go1Initial);
  await ui('input[name=robot][value=microduck] + span').click();
  await page.waitForFunction(() => document.querySelector('#coupledState').textContent.startsWith('Microduck'));
  const robotSelector = {go1Model, stand: go1Stand, forward: go1Forward, pushes: go1Pushes};
  assert.deepEqual(errors, []);
  const checks = ['startup geometry gate', 'step', 'automatic depth capture', 'trace timestamps', 'reset',
      'manual LiDAR mount transform', 'depth self-occlusion option', 'depth camera noise option', 'deterministic walking trace replay', 'replay route preview, coupled execution and unknown goal rejection', 'seeded LiDAR stress test', 'live obstacle clearance stop', 'repeatable isolated obstacle scenarios', 'coupled detours and blocked-goal refusal', 'configured LiDAR recording, replay and navigation', 'loop closure and relocalization match the Node reference exactly', 'push-recovery policy matches Node outcomes', 'Push Lab seeded replay and live push', 'return to Rumoca', 'Go1 hashes, geometry and policy walk', 'robot selector: interactive Go1 and unchanged Microduck', 'Go1 seeded push tests match the Node held-out record', 'chosen-pose routes with the body-planner fallback match the Node reference', 'Go1 follows a planned route in the Go1-scale lab exactly as in Node'];
  const agreementOut = process.argv.indexOf('--agreement-out');
  if (agreementOut > 0) await writeFile(process.argv[agreementOut + 1], JSON.stringify({date: new Date().toISOString().slice(0, 10), status: 'passed',
    runtime: 'production Vite build, headless Microsoft Edge', modelAgreement: trace.model.modelAgreement, checks, browserErrors: errors,
    scope: 'Geometry consistency at three synthetic joint configurations; not hardware calibration or dynamics equivalence.'}, null, 2) + '\n');
  console.log(JSON.stringify({status: 'passed', modelAgreement: trace.model.modelAgreement,
    checks,
    depthTimes: trace.sensors.map(capture => capture.simulationTime),
    replay: {scans:report.map.scans, skipped:report.skipped.length, finalErrorMetres:lastPose.positionError},
    replayRoute: route,
    execution: {phase:outcome.phase, waypoints:outcome.waypoints, seconds:executed.samples.at(-1).time,
      trueGoalErrorMetres:outcome.replay.trueGoalErrorMetres, estimatedGoalErrorMetres:outcome.goalError,
      localizationErrorMetres:outcome.localizationError, holdSeconds:outcome.holdTime},
    obstacleStop: {phase:blocked.phase, ...obstacle, ...obstruction, stoppedAtSeconds:blockedTrace.samples.at(-1).time},
    obstacleScenarios:scenarios,
    detourScenarios,
    configuredReplay:{config,scans:configuredReplay.map.scans,missingRaysIgnored:configuredReplay.map.missingRaysIgnored,
      finalErrorMetres:configuredReplay.map.history.at(-1).positionError},
    configuredNavigation:{...sensorUse,trueGoalErrorMetres:configuredExecution.replay.trueGoalErrorMetres,
      goalHoldSeconds:configuredExecution.holdTime},
    pushRecovery:{...recovery.summary,maxRelativeDifferenceFromNode:recoveryMaxRelative,repeatedMaxRelativeDifferenceFromNode:repeatedMaxRelative},
    pushLab:{outcome:pushEpisode.outcome,summary:pushEpisode.summary},livePush,
    go1: go1, robotSelector, selfOcclusion, loopLab,
    stress: stress.trials,
    lidarReturns: lidar.ranges.filter(range => range !== null).length, errors}, null, 2));
} finally {
  await browser?.close();
  await new Promise((resolve, reject) => server.httpServer.close(error => error ? reject(error) : resolve()));
}
