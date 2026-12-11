import type {ModelAgreement} from './model-agreement';
import type {MainModule, MjData, MjModel} from '@mujoco/mujoco';
import type {Frame, RobotProfile, Vec3} from './model';
import {homePose, validatePose} from './motion';
import {labBoxes,replayObstacleSize} from './lab-scene';
import {ImuErrorProcess,type ImuErrorModel,type ImuReading} from './imu-model';
import {FLAT,groundHeight,groundNormal,multiplyQuaternion,slopeQuaternion,terrainGeoms,validateTerrain,type Terrain} from './terrain';

export const COUPLED_STEP = .02;
export const COUPLED_TIMESTEP = .002;
const SUBSTEPS = COUPLED_STEP / COUPLED_TIMESTEP;
type Quaternion = [number, number, number, number];
export interface CoupledInitial {height: number; roll: number}
export interface StandingPlacement {x: number; y: number; yaw: number}
export interface CoupledSnapshot {
  mode: 'coupled';
  time: number;
  frames: Frame[];
  q: number[];
  velocity: number[];
  torque: number[];
  command: number[];
  root: {position: Vec3; quaternion: Quaternion; linearVelocity: Vec3; angularVelocity: Vec3};
  contacts: number;
  sceneContacts: number;
  support: [boolean, boolean];
  imu: {orientation: Quaternion; angularVelocity: Vec3};
  testObstacle?: {position:Vec3;robotContacts:number};
}
export interface CoupledModelInfo {
  modelAgreement?: ModelAgreement;
  engine: string;
  massKg: number;
  joints: number;
  bodies: number;
  timestep: number;
}

/** The checked-in MJCF references only file-name-only STL assets. */
/** Pristine compiled models, never handed out: see CoupledMicroduck.create. */
const compiledModels = new WeakMap<MainModule, WeakMap<ReadonlyMap<string, Uint8Array>, Map<string, MjModel>>>();

export function meshFiles(xml: string) {
  return [...new Set(Array.from(xml.matchAll(/<mesh\s+file="([\w-]+\.stl)"\s*\/>/g), match => match[1]))];
}

function withLabScene(xml: string, replayObstacle: boolean, terrain: Terrain = FLAT) {
  if (!xml.includes('<worldbody>') || !xml.includes('<default>')) throw Error('Invalid Microduck MJCF');
  // Add ground/obstacle contact for outer shells while preserving published self-collision groups.
  const shellPattern = /<geom\s+[^>]*class="visual"[^>]*mesh="(?:left_shell|right_shell|top_head_shell|bottom_head_shell|face_part)"[^>]*\/>/g;
  const robot = xml.replace(shellPattern, geom => geom.replace('/>', 'contype="4" conaffinity="0"/>'));
  // World geoms accept sole, self-collision and outer-shell categories.
  const surface = terrainGeoms(terrain, labBoxes.find(box => box.name === 'floor')!);
  const geoms = labBoxes.map(box => {
    if (box.name === 'floor' && surface.floor) return surface.floor;
    const halfSize = box.size.map(n => n / 2).join(' ');
    return '<geom name="lab_' + box.name + '" type="box" size="' + halfSize +
      '" pos="' + box.center.join(' ') + '" contype="1" conaffinity="7"/>';
  });
  if (surface.extra) geoms.push(surface.extra);
  if(replayObstacle){
    const size=replayObstacleSize.map(value=>value/2).join(' ');
    geoms.push('<body name="lab_replay_obstacle" mocap="true" pos="0 0 -2">'+
      '<geom name="lab_replay_obstacle_box" type="box" size="'+size+'" mass="0" contype="1" conaffinity="7"/>'+ '</body>');
  }
  return robot.replace('<default>', '<option timestep="' + COUPLED_TIMESTEP + '"/>\n<default>')
    .replace('<worldbody>', '<worldbody>\n' + geoms.join('\n'));
}

const loadedAssets = new Map<string, ReturnType<typeof fetchCoupledAssets>>();
/** Fetches the bundled MJCF and meshes once per base URL, so compiled models can be reused (see CoupledMicroduck.create). */
export function loadCoupledAssets(base: URL) {
  const key = new URL('robots/', base).href;
  let pending = loadedAssets.get(key);
  if (!pending) {
    pending = fetchCoupledAssets(base);
    loadedAssets.set(key, pending);
    pending.catch(() => loadedAssets.delete(key));
  }
  return pending;
}

async function fetchCoupledAssets(base: URL) {
  const url = new URL('robots/', base);
  const response = await fetch(new URL('microduck-walk.xml', url));
  if (!response.ok) throw Error('Microduck MJCF unavailable');
  const xml = await response.text();
  const files = meshFiles(xml);
  if (!files.length) throw Error('Microduck MJCF contains no mesh assets');
  const assets = await Promise.all(files.map(async name => {
    const response = await fetch(new URL('microduck-meshes/' + name, url));
    if (!response.ok) throw Error('Microduck mesh unavailable: ' + name);
    return [name, new Uint8Array(await response.arrayBuffer())] as const;
  }));
  return {xml, meshes: new Map(assets)};
}

/** Multiplicative model perturbation for robustness tests; 1 everywhere is the nominal model. */
export interface ModelVariant {massScale:number;frictionScale:number;stiffnessScale:number;forceScale:number}

type JointIndex = {position: number; velocity: number; actuator: number};

/** Counter-clockwise convex hull (monotone chain). */
function convexHull(input: [number, number][]) {
  const points = [...input].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (points.length < 3) return points;
  const cross = (o: number[], a: number[], b: number[]) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower: [number, number][] = [], upper: [number, number][] = [];
  for (const p of points) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p) <= 0) lower.pop();
    lower.push(p);
  }
  for (const p of points.reverse()) {
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p) <= 0) upper.pop();
    upper.push(p);
  }
  return [...lower.slice(0, -1), ...upper.slice(0, -1)];
}
type FrameIndex = {site: boolean; id: number};
const read = (values: Float64Array, start: number, count: number) => Array.from(values.subarray(start, start + count));

/** One articulated mass matrix and constraint solve per step. The only commands are joint position targets. */
export class CoupledMicroduck {
  readonly info: CoupledModelInfo;
  private readonly joints: JointIndex[];
  private readonly frames: FrameIndex[];
  private readonly rootPosition: number;
  private readonly rootJoint: number;
  private readonly rootVelocity: number;
  private readonly soles: [number, number];
  private readonly floor: number;
  /** Geoms soles may stand on: the floor and, on a step terrain, the slab. */
  private readonly ground: number[];
  private readonly orientationAddress: number;
  private readonly gyroAddress: number;
  private readonly obstacleGeom:number;
  private readonly obstacleMocap:number;
  private obstacleActive=false;
  private checkedObstacleSubsteps=0;
  private obstacleContactSubsteps=0;
  private contactAudit=false;
  /** Roadmap B3a: optional IMU error process; snapshot().imu then reports what a controller reads. Reset clears it. */
  private imuError:{process:ImuErrorProcess;current:ImuReading}|undefined;
  private auditedSubsteps=0;
  private prohibitedSubsteps=0;
  private sceneContactSubsteps=0;

  static create(engine: MainModule, profile: RobotProfile, xml: string, meshes: ReadonlyMap<string, Uint8Array>, replayObstacle=false, terrain: Terrain = FLAT) {
    validateTerrain(terrain);
    const scene = withLabScene(xml,replayObstacle,terrain);
    // Compiling the meshes takes seconds, so each engine keeps one pristine compiled model per mesh set and scene,
    // and every simulation gets its own exact copy (mj_copyModel). Variants mutate only the copy.
    let byMeshes = compiledModels.get(engine);
    if (!byMeshes) compiledModels.set(engine, byMeshes = new WeakMap());
    let byScene = byMeshes.get(meshes);
    if (!byScene) byMeshes.set(meshes, byScene = new Map());
    let compiled = byScene.get(scene);
    if (!compiled) {
      const vfs = new engine.MjVFS();
      try {
        for (const name of meshFiles(xml)) {
          const bytes = meshes.get(name);
          if (!bytes) throw Error('Missing MJCF mesh: ' + name);
          vfs.addBuffer('assets/' + name, bytes);
        }
        compiled = engine.MjModel.from_xml_string(scene, vfs);
      } finally {
        vfs.delete();
      }
      byScene.set(scene, compiled);
    }
    const model: MjModel = new engine.MjModel(compiled);
    let data: MjData | undefined;
    try {
      data = new engine.MjData(model);
      return new CoupledMicroduck(engine, model, data, profile, terrain);
    } catch (error) {
      data?.delete();
      model.delete();
      throw error;
    }
  }

  private constructor(
    private readonly engine: MainModule,
    private readonly model: MjModel,
    private readonly data: MjData,
    private readonly profile: RobotProfile,
    /** Roadmap A5 terrain the model was built with. */
    readonly terrain: Terrain = FLAT,
  ) {
    const {mjOBJ_JOINT, mjOBJ_ACTUATOR, mjOBJ_BODY, mjOBJ_SITE, mjOBJ_GEOM, mjOBJ_SENSOR} = engine.mjtObj;
    const lookup = (type: number, name: string) => {
      const id = engine.mj_name2id(model, type, name);
      if (id < 0) throw Error('Missing Microduck model element: ' + name);
      return id;
    };
    const root = lookup(mjOBJ_JOINT.value, 'trunk_base_freejoint');
    if (model.jnt_type[root] !== engine.mjtJoint.mjJNT_FREE.value) throw Error('Microduck root is not free');
    this.soles = ['left_foot_collision', 'right_foot_collision'].map(name => lookup(mjOBJ_GEOM.value, name)) as [number, number];
    this.floor = lookup(mjOBJ_GEOM.value, 'lab_floor');
    const step = engine.mj_name2id(model, mjOBJ_GEOM.value, 'lab_step');
    this.ground = step < 0 ? [this.floor] : [this.floor, step];
    this.orientationAddress = model.sensor_adr[lookup(mjOBJ_SENSOR.value, 'orientation')];
    this.gyroAddress = model.sensor_adr[lookup(mjOBJ_SENSOR.value, 'angular-velocity')];
    this.rootJoint = root;
    this.rootPosition = model.jnt_qposadr[root];
    this.rootVelocity = model.jnt_dofadr[root];
    this.joints = profile.joints.map(joint => {
      const id = lookup(mjOBJ_JOINT.value, joint.name);
      const actuator = lookup(mjOBJ_ACTUATOR.value, joint.name);
      if (model.jnt_type[id] !== engine.mjtJoint.mjJNT_HINGE.value || model.actuator_trnid[2 * actuator] !== id) {
        throw Error('Microduck actuator does not drive expected hinge: ' + joint.name);
      }
      return {position: model.jnt_qposadr[id], velocity: model.jnt_dofadr[id], actuator};
    });
    this.frames = [
      ...profile.links.map(link => ({site: false, id: lookup(mjOBJ_BODY.value, link.name)})),
      ...profile.sites.map(site => ({site: true, id: lookup(mjOBJ_SITE.value, site.name)})),
    ];
    this.obstacleGeom=engine.mj_name2id(model,mjOBJ_GEOM.value,'lab_replay_obstacle_box');
    const obstacleBody=engine.mj_name2id(model,mjOBJ_BODY.value,'lab_replay_obstacle');
    this.obstacleMocap=obstacleBody<0?-1:model.body_mocapid[obstacleBody];
    this.info = {engine: engine.mj_versionString(), massKg: engine.mj_getTotalmass(model),
      joints: this.joints.length, bodies: model.nbody - 1 - (this.obstacleMocap>=0?1:0), timestep: model.opt.timestep};
  }

  reset({height, roll}: CoupledInitial) {
    if (!Number.isFinite(height) || height < .12 || height > .5 || !Number.isFinite(roll) || Math.abs(roll) > Math.PI / 3) {
      throw Error('Use a release height of 0.12–0.50 m and roll within ±60°.');
    }
    this.initialize(height, roll, homePose(this.profile));
    return this.snapshot();
  }

  /**
   * Place the lowest sole vertex just above the floor at the start of a standing trial. On a slope the default
   * attitude tilts the whole robot with the surface (feet flat, trunk tilted); `'level'` keeps the trunk level,
   * for joint poses solved to put the feet flat on the slope (roadmap A5a).
   */
  resetStanding(q: number[], roll: number, placement?: StandingPlacement, attitude: 'surface' | 'level' = 'surface') {
    validatePose(this.profile, q);
    if (!Number.isFinite(roll) || Math.abs(roll) > Math.PI / 3) throw Error('Use an initial roll within ±60°.');
    if (placement && ![placement.x, placement.y, placement.yaw].every(Number.isFinite)) throw Error('Invalid standing placement');
    this.initialize(0, roll, q, placement, attitude);
    const {model, data, engine} = this;
    const lowest = Math.min(...this.soles.map(sole => this.soleClearance(sole)));
    if (!Number.isFinite(lowest)) throw Error('Sole geometry has no vertices');
    data.qpos[this.rootPosition + 2] += (.001 - lowest) / groundNormal(this.terrain)[2];
    engine.mj_forward(model, data);
    return this.snapshot();
  }

  /** Each sole's lowest vertex distance above the terrain surface, along its normal (left, right). */
  soleClearances(): [number, number] {
    return [this.soleClearance(this.soles[0]), this.soleClearance(this.soles[1])];
  }

  /** Smallest distance of a sole vertex above the terrain surface; both soles must start on one level. */
  private soleClearance(sole: number) {
    const {model, data} = this;
    const n = groundNormal(this.terrain);
    let lowest = Infinity;
    const levels = new Set<number>();
    const mesh = model.geom_dataid[sole];
    const first = model.mesh_vertadr[mesh];
    const end = first + model.mesh_vertnum[mesh];
    const r = read(data.geom_xmat, sole * 9, 9), c = read(data.geom_xpos, sole * 3, 3);
    for (let i = first; i < end; i++) {
      const v = model.mesh_vert.subarray(3 * i, 3 * i + 3);
      const p = [0, 1, 2].map(k => c[k] + r[3 * k] * v[0] + r[3 * k + 1] * v[1] + r[3 * k + 2] * v[2]);
      const base = this.terrain.kind === 'slope' ? 0 : groundHeight(this.terrain, p[0], p[1]);
      levels.add(base);
      lowest = Math.min(lowest, n[0] * p[0] + n[1] * p[1] + n[2] * (p[2] - base));
    }
    if (levels.size > 1) throw Error('The standing start straddles a step edge');
    return lowest;
  }

  /**
   * Roadmap A5 step evidence: for each sole (left, right), whether any of its vertices lies over the other side
   * of a step edge from the start (over the slab when starting below it, past the edge when starting on it).
   * Always [false, false] on other terrain.
   */
  solesPastEdge(): [boolean, boolean] {
    const terrain = this.terrain;
    if (terrain.kind !== 'step') return [false, false];
    const start = groundHeight(terrain, 0, 0);
    const past = (sole: number) => {
      const {model, data} = this;
      const mesh = model.geom_dataid[sole], first = model.mesh_vertadr[mesh], end = first + model.mesh_vertnum[mesh];
      const r = read(data.geom_xmat, sole * 9, 9), c = read(data.geom_xpos, sole * 3, 3);
      for (let i = first; i < end; i++) {
        const v = model.mesh_vert.subarray(3 * i, 3 * i + 3);
        const x = c[0] + r[0] * v[0] + r[1] * v[1] + r[2] * v[2], y = c[1] + r[3] * v[0] + r[4] * v[1] + r[5] * v[2];
        if (groundHeight(terrain, x, y) !== start) return true;
      }
      return false;
    };
    return [past(this.soles[0]), past(this.soles[1])];
  }

  private lowestSoleVertex(sole: number) {
    const {model, data} = this;
    let lowest = Infinity;
    const mesh = model.geom_dataid[sole];
    const first = model.mesh_vertadr[mesh];
    const end = first + model.mesh_vertnum[mesh];
    const r = read(data.geom_xmat, sole * 9 + 6, 3);
    const z = data.geom_xpos[sole * 3 + 2];
    for (let i = first; i < end; i++) {
      const vertex = model.mesh_vert.subarray(3 * i, 3 * i + 3);
      lowest = Math.min(lowest, z + r[0] * vertex[0] + r[1] * vertex[1] + r[2] * vertex[2]);
    }
    return lowest;
  }

  /** Add a horizontal velocity change to the free root, as from an instantaneous push. */
  pushRoot(dx: number, dy: number) {
    if (![dx, dy].every(Number.isFinite) || Math.hypot(dx, dy) > 1 + 1e-12) throw Error('Invalid push');
    this.data.qvel[this.rootVelocity] += dx;
    this.data.qvel[this.rootVelocity + 1] += dy;
    this.engine.mj_forward(this.model, this.data);
    return this.snapshot();
  }

  /** Count physics substeps with any self contact or non-sole scene contact. Off by default; reset clears counts. */
  auditProhibitedContacts(enabled: boolean) {
    this.contactAudit = enabled;
  }

  /** Audited substeps in which a non-sole robot geom touched the scene (walls, blocks or floor). */
  sceneContactEvidence() {
    return {checkedSubsteps: this.auditedSubsteps, sceneContactSubsteps: this.sceneContactSubsteps};
  }

  prohibitedContactEvidence() {
    return {checkedSubsteps: this.auditedSubsteps, prohibitedSubsteps: this.prohibitedSubsteps};
  }

  private auditSubstep() {
    this.auditedSubsteps++;
    const {selfContacts, nonSoleSceneContacts} = this.contactCounts();
    if (selfContacts || nonSoleSceneContacts) this.prohibitedSubsteps++;
    if (nonSoleSceneContacts) this.sceneContactSubsteps++;
  }

  /** Position-actuator stiffness (N m/rad) and force limit for each profile joint, read from the model. */
  actuatorLimits() {
    return this.joints.map(joint => ({
      stiffness: this.model.actuator_gainprm[10 * joint.actuator],
      forceLimit: this.model.actuator_forcelimited[joint.actuator] ? this.model.actuator_forcerange[2 * joint.actuator + 1] : Infinity,
    }));
  }

  /**
   * Inverse statics by settling: temporarily stiffen every position actuator, hold `q` from a standing
   * placement for `seconds`, and read the joint torques. The published gains are always restored.
   * Use on a preview instance only: this resets its state.
   */
  staticHoldTorques(q: number[], seconds = 1, attitude: 'surface' | 'level' = 'surface') {
    const {model} = this;
    const saved = {gain: model.actuator_gainprm.slice(), bias: model.actuator_biasprm.slice(), range: model.actuator_forcerange.slice()};
    try {
      for (const joint of this.joints) {
        const a = joint.actuator;
        model.actuator_gainprm[10 * a] = 20;
        model.actuator_biasprm[10 * a + 1] = -20;
        model.actuator_biasprm[10 * a + 2] = -1;
        model.actuator_forcerange[2 * a] = -20;
        model.actuator_forcerange[2 * a + 1] = 20;
      }
      let state = this.resetStanding(q, 0, undefined, attitude);
      for (let i = 0; i < Math.round(seconds / COUPLED_STEP); i++) {
        this.setCommand(q);
        state = this.step();
      }
      const [, x, y] = state.imu.orientation;
      return {torques: state.torque.slice(), tilt: Math.acos(Math.max(-1, Math.min(1, 1 - 2 * (x * x + y * y)))), support: state.support};
    } finally {
      model.actuator_gainprm.set(saved.gain);
      model.actuator_biasprm.set(saved.bias);
      model.actuator_forcerange.set(saved.range);
    }
  }

  private contactCounts() {
    const {model, data} = this;
    let selfContacts = 0, nonSoleSceneContacts = 0;
    if (data.ncon) {
      const contacts = data.contact;
      try {
        const bodyIds = model.geom_bodyid;
        for (let i = 0; i < contacts.size(); i++) {
          const contact = contacts.get(i);
          if (!contact) continue;
          try {
            if (contact.efc_address < 0) continue;
            const a = contact.geom1, b = contact.geom2;
            if (a === this.obstacleGeom || b === this.obstacleGeom) continue;
            if (bodyIds[a] > 0 && bodyIds[b] > 0) selfContacts++;
            else if (!this.soles.includes(bodyIds[a] === 0 ? b : a)) nonSoleSceneContacts++;
          } finally {
            contact.delete();
          }
        }
      } finally {
        contacts.delete();
      }
    }
    return {selfContacts, nonSoleSceneContacts};
  }

  /** Static support evidence at the current state: lowest sole heights and contacts other than sole-on-floor. */
  supportEvidence() {
    const {selfContacts, nonSoleSceneContacts} = this.contactCounts();
    return {soleHeights: this.soles.map(sole => this.lowestSoleVertex(sole)) as [number, number], selfContacts, nonSoleSceneContacts,
      ...this.supportMargin()};
  }

  /**
   * Whole-robot centre of mass and its signed distance to the convex hull of sole vertices within
   * 2.5 mm of the floor (positive inside). A static pose is balanced only with a positive margin.
   * On other terrain, "within 2.5 mm" is measured along the surface normal; points and the centre of mass are
   * projected along gravity either way.
   */
  private supportMargin() {
    const {model, data} = this;
    const body = model.jnt_bodyid[this.rootJoint];
    const com: [number, number] = [data.subtree_com[3 * body], data.subtree_com[3 * body + 1]];
    const points: [number, number][] = [];
    const flat = this.terrain.kind === 'flat', n = groundNormal(this.terrain);
    for (const sole of this.soles) {
      const mesh = model.geom_dataid[sole], first = model.mesh_vertadr[mesh], end = first + model.mesh_vertnum[mesh];
      const r = read(data.geom_xmat, sole * 9, 9), p = read(data.geom_xpos, sole * 3, 3);
      for (let i = first; i < end; i++) {
        const v = model.mesh_vert.subarray(3 * i, 3 * i + 3);
        const z = p[2] + r[6] * v[0] + r[7] * v[1] + r[8] * v[2];
        const x = p[0] + r[0] * v[0] + r[1] * v[1] + r[2] * v[2], y = p[1] + r[3] * v[0] + r[4] * v[1] + r[5] * v[2];
        if ((flat ? z : n[0] * x + n[1] * y + n[2] * (z - (this.terrain.kind === 'slope' ? 0 : groundHeight(this.terrain, x, y)))) <= .0025) points.push([x, y]);
      }
    }
    const hull = convexHull(points);
    if (hull.length < 3) return {centreOfMass: com, supportMarginMetres: null};
    let margin = Infinity;
    for (let i = 0; i < hull.length; i++) {
      const a = hull[i], b = hull[(i + 1) % hull.length], ex = b[0] - a[0], ey = b[1] - a[1];
      margin = Math.min(margin, (ex * (com[1] - a[1]) - ey * (com[0] - a[0])) / Math.hypot(ex, ey));
    }
    return {centreOfMass: com, supportMarginMetres: margin};
  }

  private initialize(height: number, roll: number, q: number[], placement?: StandingPlacement, attitude: 'surface' | 'level' = 'surface') {
    const {data, model, engine} = this;
    engine.mj_resetData(model, data);
    this.imuError=undefined;
    this.obstacleActive=false;
    this.checkedObstacleSubsteps=0;
    this.auditedSubsteps=0;
    this.prohibitedSubsteps=0;
    this.sceneContactSubsteps=0;
    this.obstacleContactSubsteps=0;
    if (placement) data.qpos.set([placement.x, placement.y], this.rootPosition);
    data.qpos[this.rootPosition + 2] = height;
    const yaw = placement?.yaw ?? 0;
    const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2);
    const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2);
    // On a slope the robot starts with its feet flat on the surface: the floor rotation applied to the yaw-roll start.
    const start: [number, number, number, number] = [cy * cr, cy * sr, sy * sr, sy * cr];
    data.qpos.set(attitude === 'level' ? start : multiplyQuaternion(slopeQuaternion(this.terrain), start), this.rootPosition + 3);
    this.joints.forEach((joint, i) => { data.qpos[joint.position] = q[i]; });
    this.setCommand(q);
    engine.mj_forward(model, data);
  }

  private nominal?:{mass:Float64Array;inertia:Float64Array;gain:Float64Array;bias:Float64Array;range:Float64Array;friction:Float64Array};
  /**
   * Scales the model from its nominal (as-loaded) values: every body's mass and inertia, sole and floor
   * friction, servo stiffness (gain and matching bias), and actuator force range. Scales of 1 restore the
   * nominal model. Call between episodes; the next reset uses the new parameters.
   */
  applyVariant(variant:ModelVariant){
    const {massScale,frictionScale,stiffnessScale,forceScale}=variant;
    if(![massScale,frictionScale,stiffnessScale,forceScale].every(v=>Number.isFinite(v)&&v>=.5&&v<=1.5))throw Error('Variant scales must lie in [0.5, 1.5]');
    const m=this.model;
    this.nominal??={mass:Float64Array.from(m.body_mass),inertia:Float64Array.from(m.body_inertia),gain:Float64Array.from(m.actuator_gainprm),
      bias:Float64Array.from(m.actuator_biasprm),range:Float64Array.from(m.actuator_forcerange),friction:Float64Array.from(m.geom_friction)};
    const n=this.nominal;
    for(let b=1;b<n.mass.length;b++){m.body_mass[b]=n.mass[b]*massScale;for(let k=0;k<3;k++)m.body_inertia[3*b+k]=n.inertia[3*b+k]*massScale;}
    m.actuator_gainprm.set(n.gain);m.actuator_biasprm.set(n.bias);m.actuator_forcerange.set(n.range);m.geom_friction.set(n.friction);
    for(const joint of this.joints){
      const a=joint.actuator;
      m.actuator_gainprm[10*a]=n.gain[10*a]*stiffnessScale;
      m.actuator_biasprm[10*a+1]=n.bias[10*a+1]*stiffnessScale;
      m.actuator_forcerange[2*a]=n.range[2*a]*forceScale;m.actuator_forcerange[2*a+1]=n.range[2*a+1]*forceScale;
    }
    for(const id of [...this.ground,...this.soles])m.geom_friction[3*id]=n.friction[3*id]*frictionScale;
    this.engine.mj_forward(m,this.data);
  }

  /** Set both materials so MuJoCo's equal-priority friction combination uses the requested value. */
  setSoleFloorFriction(coefficient: number) {
    if (!Number.isFinite(coefficient) || coefficient < .2 || coefficient > 2) throw Error('Invalid sliding friction');
    const friction = this.model.geom_friction;
    for (const id of [...this.ground, ...this.soles]) friction[id * 3] = coefficient;
  }

  placeReplayObstacle(x:number,y:number){
    if(this.obstacleMocap<0||![x,y].every(Number.isFinite))throw Error('Invalid replay obstacle placement');
    this.data.mocap_pos.set([x,y,replayObstacleSize[2]/2],this.obstacleMocap*3);
    this.obstacleActive=true;
    this.engine.mj_forward(this.model,this.data);
    return this.snapshot();
  }

  obstacleSubstepEvidence(){
    return {checkedSubsteps:this.checkedObstacleSubsteps,contactSubsteps:this.obstacleContactSubsteps};
  }

  private checkObstacleSubstep(){
    this.checkedObstacleSubsteps++;
    if(!this.data.ncon)return;
    const contacts=this.data.contact;
    try {
      const bodyIds=this.model.geom_bodyid;
      for(let i=0;i<contacts.size();i++){
        const contact=contacts.get(i);
        if(!contact)continue;
        try {
          if(contact.efc_address>=0&&this.isRobotObstacleContact(contact.geom1,contact.geom2,bodyIds)){
            this.obstacleContactSubsteps++;
            break;
          }
        } finally {contact.delete();}
      }
    } finally {contacts.delete();}
  }

  private isRobotObstacleContact(a:number,b:number,bodyIds:Int32Array){
    return (a===this.obstacleGeom&&bodyIds[b]>0)||(b===this.obstacleGeom&&bodyIds[a]>0);
  }

  setCommand(q: number[]) {
    validatePose(this.profile, q);
    this.joints.forEach((joint, i) => { this.data.ctrl[joint.actuator] = q[i]; });
  }

  step() {
    const {engine, model, data} = this;
    const expected = data.time + COUPLED_STEP;
    for (let i = 0; i < SUBSTEPS; i++) {
      engine.mj_step(model, data);
      // mj_step leaves the contacts of this constraint solve available until the next solve.
      if(this.obstacleActive)this.checkObstacleSubstep();
      if(this.contactAudit)this.auditSubstep();
    }
    if (Math.abs(data.time - expected) > 1e-8) throw Error('MuJoCo simulation time reset unexpectedly');
    // mj_step integrates qpos after computing transforms. Refresh derived state at the new time.
    engine.mj_forward(model, data);
    if (this.imuError) this.imuError.current = this.imuError.process.sample(this.trueImu());
    return this.snapshot();
  }

  /** The IMU sensor's true reading now, whatever error model is configured. */
  trueImu(): ImuReading {
    return {orientation: read(this.data.sensordata, this.orientationAddress, 4) as Quaternion,
      angularVelocity: read(this.data.sensordata, this.gyroAddress, 3) as Vec3};
  }

  /**
   * Roadmap B3a: apply a seeded IMU error model from the current state until the next reset (null removes it).
   * Each control step samples it once, so snapshots between steps (such as after a push) repeat that step's reading.
   */
  configureImu(model: ImuErrorModel | null, seed = 0) {
    this.imuError = model ? {process: new ImuErrorProcess(model, seed), current: this.trueImu()} : undefined;
    if (this.imuError) this.imuError.current = this.imuError.process.sample(this.trueImu());
    return this.snapshot();
  }

  snapshot(): CoupledSnapshot {
    const {data} = this;
    const q = this.joints.map(joint => Number(data.qpos[joint.position]));
    const velocity = this.joints.map(joint => Number(data.qvel[joint.velocity]));
    const root = {
      position: read(data.qpos, this.rootPosition, 3) as Vec3,
      quaternion: read(data.qpos, this.rootPosition + 3, 4) as Quaternion,
      linearVelocity: read(data.qvel, this.rootVelocity, 3) as Vec3,
      angularVelocity: read(data.qvel, this.rootVelocity + 3, 3) as Vec3,
    };
    if (![data.time, ...q, ...velocity, ...root.position, ...root.quaternion, ...root.linearVelocity, ...root.angularVelocity].every(Number.isFinite)) {
      throw Error('MuJoCo returned nonfinite state');
    }
    const frames = this.frames.map(({site, id}) => ({
      position: read(site ? data.site_xpos : data.xpos, 3 * id, 3) as Vec3,
      rotation: read(site ? data.site_xmat : data.xmat, 9 * id, 9),
    }));
    let sceneContacts = 0;
    let robotObstacleContacts=0;
    const support: [boolean, boolean] = [false, false];
    if (data.ncon) {
      const contacts = data.contact;
      try {
        const bodyIds = this.model.geom_bodyid;
        for (let i = 0; i < contacts.size(); i++) {
          const contact = contacts.get(i);
          if (!contact) continue;
          try {
            if (contact.efc_address < 0) continue;
            const a = contact.geom1, b = contact.geom2;
            if (bodyIds[a] === 0 || bodyIds[b] === 0) sceneContacts++;
            if(this.isRobotObstacleContact(a,b,bodyIds))robotObstacleContacts++;
            const sole = this.soles.indexOf(this.ground.includes(a) ? b : this.ground.includes(b) ? a : -1);
            if (sole >= 0) support[sole] = true;
          } finally {
            contact.delete();
          }
        }
      } finally {
        contacts.delete();
      }
    }
    const imu = this.imuError
      ? {orientation: [...this.imuError.current.orientation] as Quaternion, angularVelocity: [...this.imuError.current.angularVelocity] as Vec3}
      : {
        orientation: read(data.sensordata, this.orientationAddress, 4) as Quaternion,
        angularVelocity: read(data.sensordata, this.gyroAddress, 3) as Vec3,
      };
    const obstaclePosition=this.obstacleMocap<0?undefined:read(data.mocap_pos,this.obstacleMocap*3,3) as Vec3;
    const testObstacle=obstaclePosition&&obstaclePosition[2]>0
      ? {position:obstaclePosition,robotContacts:robotObstacleContacts}:undefined;
    return {mode: 'coupled', time: data.time, frames, q, velocity, root, contacts: data.ncon, sceneContacts, support, imu, testObstacle,
      torque: this.joints.map(joint => Number(data.qfrc_actuator[joint.velocity])),
      command: this.joints.map(joint => Number(data.ctrl[joint.actuator]))};
  }

  free() {
    this.data.delete();
    this.model.delete();
  }
}
