// Finds where each leg joint's meshes run into its parent link, and writes the
// result to code/motor_map.json. Motor IDs, gearing and limit overrides
// already filled in there are kept.
//
//   node code/scripts/find_limits.mjs
//
// A stop is the first angle, moving out from the middle of the travel, where
// the length of mesh intersection passes SOLID. Below that it is only surfaces
// grazing (bearings, covers). This sees printed geometry only: not cables,
// belts, or stops that are missing from the model.
import fs from 'node:fs'
import * as THREE from 'three'
import { MeshBVH } from 'three-mesh-bvh'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'

const ROBOT = new URL('../public/robodog/', import.meta.url)
const OUT = new URL('../motor_map.json', import.meta.url)
// Model units of intersection length. The knee meshes are clear of each other
// between stops, so a light touch counts; the thigh pulleys rub a little.
const SOLID = { thigh: 0.25, knee: 0.1 }
const FIRM_CHECK = 5 // degrees past the stop; the overlap must have grown by half by then
const COARSE_STEP = 3 // degrees
const STEP = 0.5 // degrees
const OVERTRAVEL = 60 // degrees searched past each URDF limit
const DEG = 180 / Math.PI

const xml = fs.readFileSync(new URL('urdf/robodog.urdf', ROBOT), 'utf8')

function origin(text) {
  const [, rpy, xyz] = text.match(/<origin rpy="([^"]+)" xyz="([^"]+)"/)
  const [r, p, y] = rpy.split(' ').map(Number)
  return new THREE.Matrix4()
    .makeRotationFromEuler(new THREE.Euler(r, p, y, 'ZYX'))
    .setPosition(...xyz.split(' ').map(Number))
}

const joints = {}
for (const [, name, type, body] of xml.matchAll(/<joint name="([^"]+)" type="(\w+)">([\s\S]*?)<\/joint>/g)) {
  const limit = body.match(/lower="([^"]+)" upper="([^"]+)"/)
  joints[name] = {
    type,
    origin: origin(body),
    parent: body.match(/parent link="([^"]+)"/)[1],
    child: body.match(/child link="([^"]+)"/)[1],
    lower: limit ? Number(limit[1]) : 0,
    upper: limit ? Number(limit[2]) : 0,
  }
}

const bvhs = {}
for (const [, name, body] of xml.matchAll(/<link name="([^"]+)">([\s\S]*?)<\/link>/g)) {
  const visual = body.match(/<visual[\s\S]*?<\/visual>/)?.[0]
  if (!visual) continue
  const file = fs.readFileSync(new URL(visual.match(/filename="\.\.\/([^"]+)"/)[1], ROBOT))
  const geometry = new STLLoader().parse(file.buffer.slice(file.byteOffset, file.byteOffset + file.length))
  bvhs[name] = new MeshBVH(geometry.applyMatrix4(origin(visual)))
}

// Every joint axis in this URDF is +Z in its own frame.
function overlap(joint, degrees) {
  const childToParent = joint.origin.clone().multiply(new THREE.Matrix4().makeRotationZ(degrees / DEG))
  const segment = new THREE.Line3()
  let length = 0
  bvhs[joint.parent].bvhcast(bvhs[joint.child], childToParent, {
    intersectsTriangles(a, b) {
      if (a.intersectsTriangle(b, segment)) length += segment.distance()
      return false
    },
  })
  return length
}

function findStop(joint, direction, solid) {
  const middle = ((joint.lower + joint.upper) / 2) * DEG
  const end = (direction < 0 ? joint.lower : joint.upper) * DEG + direction * OVERTRAVEL
  let step = COARSE_STEP
  for (let angle = middle; (end - angle) * direction >= 0; angle += step * direction) {
    if (overlap(joint, angle) > solid) {
      if (step === COARSE_STEP) {
        // Overshot by up to one coarse step: go back and creep up on it.
        angle -= COARSE_STEP * direction
        step = STEP
        continue
      }
      const firm = overlap(joint, angle + direction * FIRM_CHECK) > 1.5 * solid
      return { angle: Number(angle.toFixed(1)), firm }
    }
  }
  return { angle: null, firm: false }
}

const previous = fs.existsSync(OUT) ? JSON.parse(fs.readFileSync(OUT, 'utf8')).joints : {}
const result = {}
for (const leg of ['front_left', 'front_right', 'back_left', 'back_right']) {
  for (const [part, link] of [['hip', 'top'], ['thigh', 'mid'], ['knee', 'bot']]) {
    const urdfJoint = `${leg}_${link}_leg_link_joint`
    const joint = joints[urdfJoint]
    // The rear hip meshes overlap the body at every angle, so a stop cannot be
    // read from them; the front hips never touch it within their travel.
    const search = part !== 'hip'
    const lower = search ? findStop(joint, -1, SOLID[part]) : { angle: null, firm: false }
    const upper = search ? findStop(joint, 1, SOLID[part]) : { angle: null, firm: false }
    const key = `${leg}_${part}`
    result[key] = {
      motor_id: previous[key]?.motor_id ?? null,
      // Learned when both limits are captured on the real robot. Negative: runs backwards.
      motor_rad_per_deg: previous[key]?.motor_rad_per_deg ?? null,
      urdf_joint: urdfJoint,
      urdf_deg: [joint.lower * DEG, joint.upper * DEG].map((v) => Number(v.toFixed(1))),
      mesh_stop_deg: [lower.angle, upper.angle],
      // false: the surfaces only graze there, so the angle is a guess.
      mesh_stop_firm: [lower.firm, upper.firm],
      // Set by hand (cables, real measurements). Wins over everything else.
      override_deg: previous[key]?.override_deg ?? [null, null],
    }
    const text = (stop) => (stop.angle === null ? 'none' : `${stop.angle}${stop.firm ? '' : '?'}`)
    console.log(key.padEnd(18), 'urdf', result[key].urdf_deg.join('..').padEnd(11), 'mesh', `${text(lower)}..${text(upper)}`)
  }
}
fs.writeFileSync(OUT, `${JSON.stringify({ joints: result }, null, 2)}\n`)
