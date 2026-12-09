import type {ModelAgreement} from './model-agreement';
import type {MainModule, MjData, MjModel} from '@mujoco/mujoco';
import type {Frame, RobotProfile, Vec3} from './model';
import {homePose, validatePose} from './motion';
import {labBoxes,replayObstacleSize} from './lab-scene';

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
export function meshFiles(xml: string) {
  return [...new Set(Array.from(xml.matchAll(/<mesh\s+file="([\w-]+\.stl)"\s*\/>/g), match => match[1]))];
}

function withLabScene(xml: string, replayObstacle: boolean) {
  if (!xml.includes('<worldbody>') || !xml.includes('<default>')) throw Error('Invalid Microduck MJCF');
  // Add ground/obstacle contact for outer shells while preserving published self-collision groups.
  const shellPattern = /<geom\s+[^>]*class="visual"[^>]*mesh="(?:left_shell|right_shell|top_head_shell|bottom_head_shell|face_part)"[^>]*\/>/g;
  const robot = xml.replace(shellPattern, geom => geom.replace('/>', 'contype="4" conaffinity="0"/>'));
  // World geoms accept sole, self-collision and outer-shell categories.
  const geoms = labBoxes.map(box => {
    const halfSize = box.size.map(n => n / 2).join(' ');
    return '<geom name="lab_' + box.name + '" type="box" size="' + halfSize +
      '" pos="' + box.center.join(' ') + '" contype="1" conaffinity="7"/>';
  });
  if(replayObstacle){
    const size=replayObstacleSize.map(value=>value/2).join(' ');
    geoms.push('<body name="lab_replay_obstacle" mocap="true" pos="0 0 -2">'+
      '<geom name="lab_replay_obstacle_box" type="box" size="'+size+'" mass="0" contype="1" conaffinity="7"/>'+ '</body>');
  }
  return robot.replace('<default>', '<option timestep="' + COUPLED_TIMESTEP + '"/>\n<default>')
    .replace('<worldbody>', '<worldbody>\n' + geoms.join('\n'));
}

export async function loadCoupledAssets(base: URL) {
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

type JointIndex = {position: number; velocity: number; actuator: number};
type FrameIndex = {site: boolean; id: number};
const read = (values: Float64Array, start: number, count: number) => Array.from(values.subarray(start, start + count));

/** One articulated mass matrix and constraint solve per step. The only commands are joint position targets. */
export class CoupledMicroduck {
  readonly info: CoupledModelInfo;
  private readonly joints: JointIndex[];
  private readonly frames: FrameIndex[];
  private readonly rootPosition: number;
  private readonly rootVelocity: number;
  private readonly soles: [number, number];
  private readonly floor: number;
  private readonly orientationAddress: number;
  private readonly gyroAddress: number;
  private readonly obstacleGeom:number;
  private readonly obstacleMocap:number;
  private obstacleActive=false;
  private checkedObstacleSubsteps=0;
  private obstacleContactSubsteps=0;

  static create(engine: MainModule, profile: RobotProfile, xml: string, meshes: ReadonlyMap<string, Uint8Array>, replayObstacle=false) {
    const vfs = new engine.MjVFS();
    let model: MjModel;
    try {
      for (const name of meshFiles(xml)) {
        const bytes = meshes.get(name);
        if (!bytes) throw Error('Missing MJCF mesh: ' + name);
        vfs.addBuffer('assets/' + name, bytes);
      }
      model = engine.MjModel.from_xml_string(withLabScene(xml,replayObstacle), vfs);
    } finally {
      vfs.delete();
    }
    let data: MjData | undefined;
    try {
      data = new engine.MjData(model);
      return new CoupledMicroduck(engine, model, data, profile);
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
    this.orientationAddress = model.sensor_adr[lookup(mjOBJ_SENSOR.value, 'orientation')];
    this.gyroAddress = model.sensor_adr[lookup(mjOBJ_SENSOR.value, 'angular-velocity')];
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

  /** Place the lowest sole vertex just above the floor at the start of a standing trial. */
  resetStanding(q: number[], roll: number, placement?: StandingPlacement) {
    validatePose(this.profile, q);
    if (!Number.isFinite(roll) || Math.abs(roll) > Math.PI / 3) throw Error('Use an initial roll within ±60°.');
    if (placement && ![placement.x, placement.y, placement.yaw].every(Number.isFinite)) throw Error('Invalid standing placement');
    this.initialize(0, roll, q, placement);
    const {model, data, engine} = this;
    const lowest = Math.min(...this.soles.map(sole => this.lowestSoleVertex(sole)));
    if (!Number.isFinite(lowest)) throw Error('Sole geometry has no vertices');
    data.qpos[this.rootPosition + 2] = .001 - lowest;
    engine.mj_forward(model, data);
    return this.snapshot();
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

  /** Static support evidence at the current state: lowest sole heights and contacts other than sole-on-floor. */
  supportEvidence() {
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
    return {soleHeights: this.soles.map(sole => this.lowestSoleVertex(sole)) as [number, number], selfContacts, nonSoleSceneContacts};
  }

  private initialize(height: number, roll: number, q: number[], placement?: StandingPlacement) {
    const {data, model, engine} = this;
    engine.mj_resetData(model, data);
    this.obstacleActive=false;
    this.checkedObstacleSubsteps=0;
    this.obstacleContactSubsteps=0;
    if (placement) data.qpos.set([placement.x, placement.y], this.rootPosition);
    data.qpos[this.rootPosition + 2] = height;
    const yaw = placement?.yaw ?? 0;
    const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2);
    const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2);
    data.qpos.set([cy * cr, cy * sr, sy * sr, sy * cr], this.rootPosition + 3);
    this.joints.forEach((joint, i) => { data.qpos[joint.position] = q[i]; });
    this.setCommand(q);
    engine.mj_forward(model, data);
  }

  /** Set both materials so MuJoCo's equal-priority friction combination uses the requested value. */
  setSoleFloorFriction(coefficient: number) {
    if (!Number.isFinite(coefficient) || coefficient < .2 || coefficient > 2) throw Error('Invalid sliding friction');
    const friction = this.model.geom_friction;
    for (const id of [this.floor, ...this.soles]) friction[id * 3] = coefficient;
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
    }
    if (Math.abs(data.time - expected) > 1e-8) throw Error('MuJoCo simulation time reset unexpectedly');
    // mj_step integrates qpos after computing transforms. Refresh derived state at the new time.
    engine.mj_forward(model, data);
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
            const sole = this.soles.indexOf(a === this.floor ? b : b === this.floor ? a : -1);
            if (sole >= 0) support[sole] = true;
          } finally {
            contact.delete();
          }
        }
      } finally {
        contacts.delete();
      }
    }
    const imu = {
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
