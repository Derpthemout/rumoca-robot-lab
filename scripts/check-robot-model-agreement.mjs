// Run after building: node scripts/check-robot-model-agreement.mjs <production-output-directory>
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
  await page.locator('#liveSensor').check({timeout: 60000});
  await page.locator('#coupledOpen').click({timeout: 60000});
  await page.waitForFunction(() =>
    document.querySelector('#coupledModel').textContent.includes('Rumoca geometry checked') ||
    document.querySelector('#coupledState').textContent.includes('Error'), {}, {timeout: 60000});
  assert.match(await page.locator('#coupledModel').innerText(), /Rumoca geometry checked \(3 poses\)/);
  await page.locator('#coupledStep').click();
  await page.waitForFunction(() => document.querySelector('#coupledState').textContent.startsWith('0.02 s'));
  await page.locator('#coupledRun').click();
  await page.waitForFunction(() => parseFloat(document.querySelector('#coupledState').textContent) >= .42);
  await page.locator('#coupledPause').click();
  const exportTrace = async () => {
    const download = page.waitForEvent('download');
    await page.locator('#coupledExport').click();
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

  await page.locator('#liveSensor').uncheck();
  await page.locator('#coupledReset').click();
  await page.waitForFunction(() => document.querySelector('#coupledState').textContent.startsWith('0.00 s'));
  await page.locator('#mount').selectOption({label: 'trunk_base'});
  await page.locator('#sensor').selectOption('lidar');
  await page.locator('#sy').fill('0.03');
  await page.locator('#sw').fill('20');
  await page.locator('#capture').click();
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
  await page.locator('#levelLidar').check();
  await page.locator('#liveSensor').check();
  await page.locator('#coupledWalk').click();
  await page.waitForFunction(() => document.querySelector('#walkStatus').textContent.startsWith('Passed'), {}, {timeout: 45000});
  const walk = await exportTrace();
  assert.ok(walk.sensors.length > 10);
  assert.ok(walk.sensors.every(scan => scan.placement === 'level-root' && scan.frame.position[2] === .135));
  await page.locator('#lidarReplay summary').click();
  await page.locator('#replayFile').setInputFiles({name:'microduck-walk.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(walk))});
  const exportReplay = async () => {
    const download = page.waitForEvent('download');
    await page.locator('#exportLidarReplay').click();
    return JSON.parse(await readFile(await (await download).path(), 'utf8'));
  };
  const replayWalk = async () => {
    await page.locator('#replayLidar').click();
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
  await page.locator('#planReplayRoute').click();
  assert.match(await page.locator('#replayRouteStatus').innerText(), /waypoints/);
  const planned = await exportReplay();
  const route = planned.route;
  assert.equal(route.startTimeSeconds, 0);
  assert.equal(route.footprintRadiusMetres, .1);
  assert.deepEqual(route.requestedGoal, [.128, -.126]);
  assert.ok(route.points.length > 2);
  assert.deepEqual(planned.map, report.map);
  const goldPixels = () => page.locator('#replayMap').evaluate(canvas => {
    const pixels = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data;
    let total = 0;
    for (let i = 0; i < pixels.length; i += 4) {
      if (pixels[i] === 255 && pixels[i + 1] === 204 && pixels[i + 2] === 105) total++;
    }
    return total;
  });
  assert.ok(await goldPixels() > 0);
  await page.locator('#runReplayRoute').click();
  try {
    await page.waitForFunction(() => {
      const text=document.querySelector('#replayRunStatus').textContent;
      return /^(Passed|True goal tolerance missed|Fall detected|Tracking lost|Route timed out|Error)/.test(text);
    }, {}, {timeout: 45000});
  } catch (error) {
    throw Error('Replay route did not finish: '+await page.locator('#replayRunStatus').innerText(), {cause:error});
  }
  assert.match(await page.locator('#replayRunStatus').innerText(), /^Passed/);
  const executed=await exportTrace();
  const outcome=executed.navigation;
  assert.deepEqual(outcome.replay.route,route);
  assert.equal(outcome.visited,outcome.waypoints.length);
  assert.equal(outcome.holdTime,2);
  assert.ok(outcome.replay.trueGoalErrorMetres<=.038);
  const finalRoot=executed.samples.at(-1).root.position,goal=route.points.at(-1);
  assert.ok(Math.abs(outcome.replay.trueGoalErrorMetres-Math.hypot(finalRoot[0]-goal[0],finalRoot[1]-goal[1]))<1e-9);
  await page.locator('#replayTestBlock').check();
  await page.locator('#runReplayRoute').click();
  try {
    await page.waitForFunction(() => /^(Stopped for obstacle|Obstacle stop failed|Tracking lost|Fall detected|Passed|Error)/
      .test(document.querySelector('#replayRunStatus').textContent), {}, {timeout:30000});
  } catch(error) {
    throw Error('Obstacle stop trial did not finish: '+await page.locator('#replayRunStatus').innerText(),{cause:error});
  }
  assert.match(await page.locator('#replayRunStatus').innerText(),/^Stopped for obstacle/);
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
  await page.locator('#replayGX').fill('2.5');
  await page.locator('#replayGY').fill('2.5');
  assert.equal(await goldPixels(), 0);
  await page.locator('#planReplayRoute').click();
  assert.match(await page.locator('#replayRouteStatus').innerText(), /lacks observed clearance/);
  assert.equal((await exportReplay()).route, undefined);
  const stressWalk = async () => {
    await page.locator('#stressLidarReplay').click();
    const download = page.waitForEvent('download');
    await page.locator('#exportLidarStress').click();
    return JSON.parse(await readFile(await (await download).path(), 'utf8'));
  };
  const stress = await stressWalk();
  assert.equal(stress.seed, 42);
  assert.equal(stress.version, 2);
  assert.equal(stress.trials.length, 5);
  assert.equal(await page.locator('#lidarStressRows tr').count(), 5);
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
    await page.locator('#obstacleScenariosRun').click();
    await page.waitForFunction(()=>!document.querySelector('#obstacleScenariosStatus').textContent.startsWith('Running'),{}, {timeout:120000});
    assert.match(await page.locator('#obstacleScenariosStatus').innerText(),/expected outcomes matched/);
    const download=page.waitForEvent('download');
    await page.locator('#obstacleScenariosExport').click();
    return JSON.parse(await readFile(await(await download).path(),'utf8'));
  };
  const scenarios=await runScenarios();
  assert.equal(scenarios.results.length,6);
  assert.equal(scenarios.passed,true,JSON.stringify(scenarios.results,null,2));
  assert.deepEqual(await runScenarios(),scenarios);
  assert.deepEqual(await exportTrace(),interactiveBeforeBatch);
  await page.locator('#detourScenariosRun').click();
  await page.waitForFunction(()=>!document.querySelector('#detourScenariosStatus').textContent.startsWith('Running'),{}, {timeout:120000});
  assert.match(await page.locator('#detourScenariosStatus').innerText(),/expected outcomes matched/);
  const detourDownload=page.waitForEvent('download');
  await page.locator('#detourScenariosExport').click();
  const detourScenarios=JSON.parse(await readFile(await(await detourDownload).path(),'utf8'));
  assert.equal(detourScenarios.passed,true,JSON.stringify(detourScenarios.results,null,2));
  assert.equal(detourScenarios.results.filter(result=>result.actual==='passed').length,3);
  assert.deepEqual(await exportTrace(),interactiveBeforeBatch);

  await page.locator('#virtualLidarSettings summary').click();
  await page.locator('#configuredLidar').check();
  await page.locator('#lidarRays').selectOption('64');
  await page.locator('#lidarRate').selectOption('10');
  await page.locator('#lidarHeight').fill('.14');
  await page.locator('#lidarRange').fill('2.5');
  await page.locator('#lidarNoise').fill('1');
  await page.locator('#lidarDropout').fill('2');
  await page.locator('#lidarLatency').fill('40');
  await page.locator('#coupledWalk').click();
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
  await page.locator('#replayFile').setInputFiles({name:'configured-walk.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(configuredWalk))});
  const configuredReplay=await replayWalk();
  assert.deepEqual(configuredReplay.lidarConfig,config);
  assert.equal(configuredReplay.loss,null);
  assert.equal(configuredReplay.skipped.length,0);
  assert.equal(configuredReplay.map.scans,configuredWalk.sensors.length);
  await page.locator('#replayGX').fill('.128');
  await page.locator('#replayGY').fill('-.126');
  await page.locator('#planReplayRoute').click();
  await page.locator('#replayTestBlock').uncheck();
  await page.locator('#runReplayRoute').click();
  await page.waitForFunction(()=>/^(Passed|Route clearance refused|True goal tolerance missed|Route timed out|Tracking lost|Fall detected)/
    .test(document.querySelector('#replayRunStatus').textContent),{}, {timeout:45000});
  const configuredExecution=(await exportTrace()).navigation;
  assert.equal(configuredExecution.phase,'passed',JSON.stringify(configuredExecution));
  const sensorUse=configuredExecution.replay.lidar;
  assert.deepEqual(sensorUse.config,config);
  assert.ok(sensorUse.scansUsed>10);
  assert.ok(Math.abs(sensorUse.lastDeliverySeconds-sensorUse.lastCaptureSeconds-.04)<1e-9);

  const beforeRecovery=await exportTrace();
  await page.locator('#recoveryRun').click();
  await page.waitForFunction(()=>!document.querySelector('#recoveryStatus').textContent.startsWith('Running'),{}, {timeout:120000});
  assert.match(await page.locator('#recoveryStatus').innerText(),/held-out pushes/);
  const recoveryDownload=page.waitForEvent('download');
  await page.locator('#recoveryExport').click();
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

  await page.locator('#coupledExit').click();
  await page.waitForFunction(() => document.querySelector('#engine').textContent.startsWith('Rumoca'));

  // Roadmap E2: the second robot loads in Edge with pinned files, Rumoca geometry and a short policy walk.
  await page.locator('#go1Panel summary').click();
  await page.locator('#go1Check').click();
  await page.waitForFunction(() => /^(Passed|Failed|Error)/.test(document.querySelector('#go1Status').textContent), {}, {timeout: 120000});
  const go1 = await page.locator('#go1Status').innerText();
  assert.match(go1, /^Passed: 11 files match their hashes; Rumoca geometry checked \(4 poses, max /);
  const go1Walk = Number(go1.match(/walked (-?[\d.]+) m/)[1]);
  assert.ok(go1Walk > .3, go1);
  assert.deepEqual(errors, []);
  console.log(JSON.stringify({status: 'passed', modelAgreement: trace.model.modelAgreement,
    checks: ['startup geometry gate', 'step', 'automatic depth capture', 'trace timestamps', 'reset',
      'manual LiDAR mount transform', 'deterministic walking trace replay', 'replay route preview, coupled execution and unknown goal rejection', 'seeded LiDAR stress test', 'live obstacle clearance stop', 'repeatable isolated obstacle scenarios', 'coupled detours and blocked-goal refusal', 'configured LiDAR recording, replay and navigation', 'push-recovery policy matches Node outcomes', 'return to Rumoca', 'Go1 hashes, geometry and policy walk'],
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
    go1: go1,
    stress: stress.trials,
    lidarReturns: lidar.ranges.filter(range => range !== null).length, errors}, null, 2));
} finally {
  await browser?.close();
  await new Promise((resolve, reject) => server.httpServer.close(error => error ? reject(error) : resolve()));
}
