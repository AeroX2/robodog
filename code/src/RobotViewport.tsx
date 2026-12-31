import { forwardRef, useEffect, useImperativeHandle, useMemo, useRef, useState } from 'react'
import type { MutableRefObject } from 'react'
import { Canvas, useFrame, useThree } from '@react-three/fiber'
import { Grid, Line, OrbitControls, TransformControls } from '@react-three/drei'
import type { OrbitControls as OrbitControlsImpl } from 'three-stdlib'
import * as THREE from 'three'
import URDFLoader from 'urdf-loader'
import {
  applySpringPose,
  applyMinimumPose,
  applyMeasuredLimits,
  applyStandingPose,
  describeLegPose,
  findObject,
  LEGS,
  solveLegIK,
  type IKResult,
  type LegId,
  type URDFRobotLike,
} from './kinematics'
import type { MotorMapJoint } from './limits.mjs'
import { LiveRobot } from './LiveRobot'
import { live } from './robotLink'
import { JOINT_LIMIT_MARGIN, WALK_FRAME_COUNT, interpolateWalkAngle, walkFramePosition } from './walk.mjs'
import { advanceWalkPhysics, createPhysicsState, type PhysicsState } from './walkPhysics'
import { createDefaultPath, sampleFootPath, SWING_FRACTION } from './walkPath'

export type ViewerTelemetry = IKResult & {
  target: [number, number, number]
  loaded: boolean
  solving: boolean
  message?: string
}

export type GaitSettings = {
  mode: 'pose' | 'walk' | 'limits' | 'robot'
  playing: boolean
  speed: number
  physics: boolean
  hardware: boolean
}

export type GaitTelemetry = {
  phase: number
  swingLeg: LegId
  contacts: number
  bodyOffset: number
  roll: number
  pitch: number
  distance: number
  speed: number
}

export type ViewerHandle = {
  hardwareWalkFrames: () => Record<string, number>[]
  setTarget: (target: [number, number, number]) => void
  homeTarget: () => void
  resetPath: () => void
  resetPose: () => void
  resetCamera: () => void
  /** Moves one joint, ignoring the URDF limits. */
  setJointDegrees: (jointName: string, degrees: number) => void
  setLimits: (joints: Record<string, MotorMapJoint>) => void
}

type SceneProps = {
  leg: LegId
  /** Highlight only this motor's link instead of the whole leg. */
  part?: 'hip' | 'thigh' | 'knee'
  gait: GaitSettings
  onTelemetry: (value: ViewerTelemetry) => void
  onGaitUpdate: (value: GaitTelemetry) => void
  apiRef: MutableRefObject<ViewerHandle | null>
}

export const GAIT_ORDER: LegId[] = ['front_left', 'back_right', 'front_right', 'back_left']
export const PATH_POINT_LABELS = ['Rear contact', 'Swing apex', 'Front contact', 'Stance midpoint']
const BODY_COM = new THREE.Vector3(0, -0.33, 1)
const GROUND_HEIGHT = 0.049

/** Shines from just above the viewer's left shoulder, so whatever faces the camera is lit, underside included. */
function CameraLight() {
  const light = useRef<THREE.DirectionalLight>(null)
  useFrame(({ camera }) => light.current?.position.set(-0.5, 0.6, 1).applyQuaternion(camera.quaternion))
  return <directionalLight ref={light} intensity={1.5} />
}

const CONTROLLER_COLORS: Record<string, string> = { pcb: '#1f8a4c', chips: '#2b2f36', plugs: '#e8b923', cableplug: '#f59e42', cable: '#c23b30' }

// The moteus boards are extra visuals in the URDF, named <link>_moteus…_<part>.
function controllerColor(mesh: THREE.Object3D) {
  const name = mesh.name || mesh.parent?.name || ''
  return CONTROLLER_COLORS[name.match(/_moteus.*_(pcb|chips|plugs|cableplug|cable)$/)?.[1] ?? '']
}

function applyBodyTransform(robot: URDFRobotLike, physics: PhysicsState, distance: number) {
  robot.rotation.set(physics.roll, physics.pitch, 0)
  const rotatedCom = BODY_COM.clone().applyQuaternion(robot.quaternion)
  robot.position.copy(BODY_COM).sub(rotatedCom)
  robot.position.y -= distance
  robot.position.z += physics.z
  robot.updateMatrixWorld(true)
}

function resetBodyTransform(robot: URDFRobotLike) {
  robot.position.set(0, 0, 0)
  robot.rotation.set(0, 0, 0)
  robot.updateMatrixWorld(true)
}

function createDefaultPaths() {
  return Object.fromEntries(
    (Object.keys(LEGS) as LegId[]).map((legId) => [legId, createDefaultPath()]),
  ) as Record<LegId, THREE.Vector3[]>
}

function CameraController({ controlsRef }: { controlsRef: MutableRefObject<OrbitControlsImpl | null> }) {
  const { camera, gl, scene } = useThree()
  useEffect(() => {
    camera.up.set(0, 0, 1)
    camera.updateProjectionMatrix()
  }, [camera])
  useEffect(() => {
    // Before each zoom step, move the orbit centre to the depth of the part under
    // the pointer, so the zoom slows down and stops there and doesn't fly through.
    const raycaster = new THREE.Raycaster()
    const forward = new THREE.Vector3()
    const onWheel = (event: WheelEvent) => {
      const controls = controlsRef.current
      const robot = scene.getObjectByName('robodog-model')
      if (!controls || !robot) return
      const box = gl.domElement.getBoundingClientRect()
      raycaster.setFromCamera(new THREE.Vector2(
        ((event.clientX - box.left) / box.width) * 2 - 1,
        1 - ((event.clientY - box.top) / box.height) * 2,
      ), camera)
      const hit = raycaster.intersectObject(robot, true)[0]
      if (!hit) return
      camera.getWorldDirection(forward)
      controls.target.copy(camera.position).addScaledVector(forward, hit.point.sub(camera.position).dot(forward))
    }
    gl.domElement.addEventListener('wheel', onWheel, { capture: true, passive: true })
    return () => gl.domElement.removeEventListener('wheel', onWheel, { capture: true })
  }, [camera, controlsRef, gl, scene])
  return <OrbitControls ref={controlsRef} makeDefault enableDamping={false} target={[0, -0.1, 0.38]} minDistance={0.15} maxDistance={9} zoomToCursor zoomSpeed={2.5} />
}

function TargetMarker() {
  return (
    <group>
      <mesh>
        <sphereGeometry args={[0.075, 24, 18]} />
        <meshStandardMaterial color="#ff9f1c" emissive="#ff7a00" emissiveIntensity={0.5} roughness={0.35} />
      </mesh>
      <mesh rotation={[Math.PI / 2, 0, 0]}>
        <torusGeometry args={[0.13, 0.012, 10, 40]} />
        <meshBasicMaterial color="#ffd08a" transparent opacity={0.86} />
      </mesh>
      <pointLight color="#ff982f" intensity={0.7} distance={1.2} />
    </group>
  )
}

/** Calls visit for each mesh of this link, without going into the links after its child joints. */
function forEachLinkMesh(link: THREE.Object3D, visit: (mesh: THREE.Mesh) => void) {
  const walk = (object: THREE.Object3D) => {
    if (object instanceof THREE.Mesh) visit(object)
    object.children.forEach((child) => {
      if (!(child as { isURDFJoint?: boolean }).isURDFJoint) walk(child)
    })
  }
  walk(link)
}

const PART_LINKS = { hip: ['top_leg_link'], thigh: ['mid_leg_link'], knee: ['bot_leg_link', 'foot'] } as const

function RobotScene({ leg, part, gait, onTelemetry, onGaitUpdate, apiRef }: SceneProps) {
  const [robot, setRobot] = useState<URDFRobotLike | null>(null)
  const [loadError, setLoadError] = useState<string | null>(null)
  const [selectedPathPoint, setSelectedPathPoint] = useState(-1)
  const [selectedPathObject, setSelectedPathObject] = useState<THREE.Mesh | null>(null)
  const [pathRevision, setPathRevision] = useState(0)
  const targetRef = useRef<THREE.Group>(null)
  const controlsRef = useRef<OrbitControlsImpl | null>(null)
  const cameraTravelRef = useRef(0)
  const pathOffsetsRef = useRef<Record<LegId, THREE.Vector3[]>>(createDefaultPaths())
  const draggingRef = useRef(false)
  const activeLegRef = useRef(leg)
  const gaitTimeRef = useRef(0)
  const walkFramesRef = useRef<{
    frames: Record<string, number>[]
    hips: Record<string, number>
  } | null>(null)
  const gaitHomesRef = useRef<Partial<Record<LegId, THREE.Vector3>>>({})
  const lastGaitPublishRef = useRef(0)
  const travelRef = useRef(0)
  const physicsRef = useRef<PhysicsState>(createPhysicsState())
  const contactMarkerRefs = useRef<Partial<Record<LegId, THREE.Group>>>({})
  const comMarkerRef = useRef<THREE.Group>(null)
  const pathEditorRef = useRef<THREE.Group>(null)
  const contactStatesRef = useRef<Record<LegId, boolean>>({
    front_left: true,
    front_right: true,
    back_left: true,
    back_right: true,
  })
  const targetPosition = useMemo(() => new THREE.Vector3(), [])
  const gaitTarget = useMemo(() => new THREE.Vector3(), [])
  const pathSample = useMemo(() => new THREE.Vector3(), [])
  const comWorldPosition = useMemo(() => new THREE.Vector3(), [])
  const visiblePathSamples = useMemo(() => {
    const points = pathOffsetsRef.current[leg]
    return Array.from({ length: 65 }, (_, index) => sampleFootPath(points, index / 64))
  }, [leg, pathRevision])

  const publish = (result: IKResult, target: THREE.Vector3, solving = false) => {
    onTelemetry({
      ...result,
      target: [target.x, target.y, target.z],
      loaded: true,
      solving,
    })
  }

  const placeTargetAtFoot = (activeRobot = robot, activeLeg = activeLegRef.current) => {
    if (!activeRobot || !targetRef.current) return
    const foot = findObject(activeRobot, LEGS[activeLeg].endEffector)
    if (!foot) return
    activeRobot.updateMatrixWorld(true)
    foot.getWorldPosition(targetPosition)
    targetRef.current.position.copy(targetPosition)
    const result = solveLegIK(activeRobot, activeLeg, targetPosition)
    publish(result, targetPosition)
  }

  const solveAtMarker = () => {
    if (!robot || !targetRef.current) return
    targetPosition.copy(targetRef.current.position)
    const result = solveLegIK(robot, activeLegRef.current, targetPosition)
    publish(result, targetPosition, draggingRef.current)
  }

  const captureGaitHomes = (activeRobot: URDFRobotLike) => {
    activeRobot.updateMatrixWorld(true)
    ;(Object.keys(LEGS) as LegId[]).forEach((legId) => {
      const foot = findObject(activeRobot, LEGS[legId].endEffector)
      if (!foot) return
      const home = foot.getWorldPosition(new THREE.Vector3())
      if (gait.mode === 'walk') home.z = GROUND_HEIGHT
      gaitHomesRef.current[legId] = home
    })
  }

  const resetPhysics = (activeRobot = robot) => {
    physicsRef.current = createPhysicsState()
    travelRef.current = 0
    const controls = controlsRef.current
    if (controls && cameraTravelRef.current !== 0) {
      controls.object.position.y += cameraTravelRef.current
      controls.target.y += cameraTravelRef.current
      controls.update()
    }
    cameraTravelRef.current = 0
    if (activeRobot) resetBodyTransform(activeRobot)
  }

  useEffect(() => {
    let typedRobot: URDFRobotLike | null = null
    const manager = new THREE.LoadingManager()
    const loader = new URDFLoader(manager)
    loader.load(
      '/robodog/urdf/robodog.urdf',
      (loaded) => { typedRobot = loaded as URDFRobotLike },
      undefined,
      (error) => setLoadError(error instanceof Error ? error.message : 'Could not load the URDF model.'),
    )
    // The URDF arrives before its meshes, so wait for everything.
    manager.onLoad = async () => {
      if (!typedRobot) return
      try {
        const response = await fetch('/motor-map')
        if (!response.ok) throw new Error(`motor map: ${response.status}`)
        applyMeasuredLimits(typedRobot, (await response.json()).joints)
      } catch (error) {
        console.warn('Using the URDF joint limits, the measured ones did not load.', error)
      }
      typedRobot.name = 'robodog-model'
      typedRobot.traverse((child) => {
        if (child instanceof THREE.Mesh) {
          child.castShadow = true
          child.receiveShadow = true
          child.material = Array.isArray(child.material)
            ? child.material.map((material) => material.clone())
            : child.material.clone()
          const materials = Array.isArray(child.material) ? child.material : [child.material]
          materials.forEach((material) => {
            if ('color' in material) (material as THREE.MeshPhongMaterial).color.set('#9aa8b5')
            if ('shininess' in material) (material as THREE.MeshPhongMaterial).shininess = 38
          })
        }
      })
      applyMinimumPose(typedRobot)
      setRobot(typedRobot)
    }
  }, [])

  useEffect(() => {
    activeLegRef.current = leg
    if (gait.mode === 'pose' || !gait.playing) {
      requestAnimationFrame(() => placeTargetAtFoot(robot, leg))
    }
  }, [leg, robot, gait.mode, gait.playing])

  useEffect(() => {
    if (gait.mode !== 'walk') return
    setSelectedPathPoint(-1)
    setSelectedPathObject(null)
    setPathRevision((revision) => revision + 1)
  }, [leg, gait.mode])

  useEffect(() => {
    if (!robot) return
    resetPhysics(robot)
    if (gait.mode === 'walk') applySpringPose(robot)
    else if (gait.mode === 'limits' || gait.mode === 'robot') applyStandingPose(robot)
    else applyMinimumPose(robot)
    robot.updateMatrixWorld(true)
    captureGaitHomes(robot)
    gaitTimeRef.current = 0
    lastGaitPublishRef.current = 0
    requestAnimationFrame(() => placeTargetAtFoot(robot, activeLegRef.current))
  }, [robot, gait.mode, gait.hardware])

  useEffect(() => {
    if (!robot || gait.mode !== 'walk') return
    ;(Object.keys(LEGS) as LegId[]).forEach((legId) => {
      const home = gaitHomesRef.current[legId]
      const marker = contactMarkerRefs.current[legId]
      if (!home || !marker) return
      marker.position.set(home.x, home.y, GROUND_HEIGHT + 0.004)
    })
    comMarkerRef.current?.position.copy(BODY_COM)
  }, [robot, gait.mode, gait.physics])

  useEffect(() => {
    if (!robot) return
    robot.traverse((child) => {
      if (!(child instanceof THREE.Mesh)) return
      const materials = Array.isArray(child.material) ? child.material : [child.material]
      materials.forEach((material) => {
        if ('color' in material) (material as THREE.MeshPhongMaterial).color.set(controllerColor(child) ?? '#7f8e9b')
        if ('emissive' in material) (material as THREE.MeshPhongMaterial).emissive.set('#000000')
      })
    })
    const legLinks = {
      top_leg_link: `${leg}_top_leg_link`,
      mid_leg_link: `${leg}_mid_leg_link`,
      bot_leg_link: `${leg}_bot_leg_link`,
      foot: LEGS[leg].endEffector,
    }
    const chosen = new Set<string>(part ? PART_LINKS[part] : Object.keys(legLinks))
    Object.entries(legLinks).forEach(([slot, name]) => {
      const link = findObject(robot, name)
      if (!link) return
      const [color, emissive] = chosen.has(slot) ? ['#3f9fbd', '#123541'] : ['#5f8291', '#0a1c23']
      forEachLinkMesh(link, (child) => {
        if (controllerColor(child)) return
        const materials = Array.isArray(child.material) ? child.material : [child.material]
        materials.forEach((material) => {
          if ('color' in material) (material as THREE.MeshPhongMaterial).color.set(color)
          if ('emissive' in material) (material as THREE.MeshPhongMaterial).emissive.set(emissive)
        })
      })
    })
  }, [leg, part, robot])

  const buildWalkFrames = () => {
    if (!robot) return null
    if (walkFramesRef.current) return walkFramesRef.current
    const saved = Object.values(robot.joints).map((joint) => ({
      joint, angle: joint.angle ?? 0, limit: joint.limit, ignoreLimits: joint.ignoreLimits,
    }))
    const position = robot.position.clone()
    const rotation = robot.quaternion.clone()
    try {
      resetBodyTransform(robot)
      applySpringPose(robot)
      const frames: Record<string, number>[] = Array.from({ length: WALK_FRAME_COUNT }, () => ({}))
      const hips: Record<string, number> = {}
      const target = new THREE.Vector3()
      const offset = new THREE.Vector3()
      const margin = THREE.MathUtils.degToRad(JOINT_LIMIT_MARGIN)
      GAIT_ORDER.forEach((legId, legIndex) => {
        const { joints: [hip, thigh, knee], endEffector } = LEGS[legId]
        const foot = findObject(robot, endEffector)
        if (!foot) throw new Error(`Missing foot for ${legId}`)
        hips[hip] = robot.joints[hip].angle ?? 0
        const origin = foot.getWorldPosition(new THREE.Vector3())
        origin.z = GROUND_HEIGHT
        for (const name of [thigh, knee]) {
          const joint = robot.joints[name]
          const { lower, upper } = joint.limit ?? {}
          if (lower !== undefined && upper !== undefined)
            joint.limit = { lower: lower + margin, upper: upper - margin }
        }
        frames.slice(0, -1).forEach((frame, index) => {
          const phase = (index / (frames.length - 1) - legIndex / GAIT_ORDER.length + 1) % 1
          sampleFootPath(pathOffsetsRef.current[legId], phase, offset)
          target.set(origin.x, origin.y + offset.y, origin.z + offset.z)
          const { joints } = solveLegIK(robot, legId, target, 0.00002, true)
          if (joints.length !== 3) throw new Error(`Missing joints for ${legId}`)
          frame[`${legId}_thigh`] = joints[1].degrees
          frame[`${legId}_knee`] = joints[2].degrees
        })
      })
      frames[frames.length - 1] = { ...frames[0] }
      return walkFramesRef.current = { frames, hips }
    } finally {
      for (const { joint, angle, limit, ignoreLimits } of saved) {
        joint.limit = limit
        joint.ignoreLimits = true
        joint.setJointValue(angle)
        joint.ignoreLimits = ignoreLimits
      }
      robot.position.copy(position)
      robot.quaternion.copy(rotation)
      robot.updateMatrixWorld(true)
    }
  }

  useImperativeHandle(apiRef, () => ({
    hardwareWalkFrames: () => buildWalkFrames()?.frames ?? [],
    setTarget: (next) => {
      if (!targetRef.current) return
      targetRef.current.position.set(...next)
      solveAtMarker()
    },
    homeTarget: () => placeTargetAtFoot(),
    resetPath: () => {
      pathOffsetsRef.current[activeLegRef.current] = createDefaultPath()
      walkFramesRef.current = null
      setSelectedPathPoint(-1)
      setSelectedPathObject(null)
      setPathRevision((revision) => revision + 1)
    },
    resetPose: () => {
      if (!robot) return
      resetPhysics(robot)
      if (gait.mode === 'walk') {
        applySpringPose(robot)
        captureGaitHomes(robot)
        gaitTimeRef.current = 0
      } else {
        applyMinimumPose(robot)
      }
      placeTargetAtFoot()
    },
    resetCamera: () => {
      const controls = controlsRef.current
      if (!controls) return
      const cameraFollow = Math.max(0, travelRef.current - 0.65)
      cameraTravelRef.current = cameraFollow
      controls.object.position.set(4.2, -4.8 - cameraFollow, 3.1)
      controls.target.set(0, -0.1 - cameraFollow, 0.38)
      controls.update()
    },
    setJointDegrees: (jointName, degrees) => {
      const joint = robot?.joints[jointName]
      if (!robot || !joint) return
      joint.ignoreLimits = true
      joint.setJointValue(THREE.MathUtils.degToRad(degrees))
      joint.ignoreLimits = false
      robot.updateMatrixWorld(true)
    },
    setLimits: (joints) => {
      if (robot) applyMeasuredLimits(robot, joints)
      walkFramesRef.current = null
    },
  }), [robot, gait.mode])

  useFrame((state, delta) => {
    if (!robot || gait.mode !== 'walk') return
    if (gait.hardware) {
      for (const info of Object.values(live.state.joints)) {
        const joint = robot.joints[info.urdf_joint]
        if (!joint || info.actual === null) continue
        joint.ignoreLimits = true
        joint.setJointValue(THREE.MathUtils.degToRad(info.actual))
        joint.ignoreLimits = false
      }
      return
    }
    if (!gait.playing) return
    const walk = buildWalkFrames()
    if (!walk) return
    gaitTimeRef.current = (gaitTimeRef.current + delta * gait.speed) % 1
    const phase = gaitTimeRef.current
    const swingIndex = Math.floor(phase * 4) % GAIT_ORDER.length
    const swingLeg = GAIT_ORDER[swingIndex]
    const averageStride = GAIT_ORDER.reduce((total, legId) => {
      const path = pathOffsetsRef.current[legId]
      return total + Math.max(0.02, path[0].y - path[2].y)
    }, 0) / GAIT_ORDER.length
    const forwardSpeed = averageStride / (1 - SWING_FRACTION) * gait.speed
    travelRef.current += forwardSpeed * delta
    const distance = travelRef.current
    const cameraFollow = Math.max(0, distance - 0.65)
    const cameraStep = cameraFollow - cameraTravelRef.current
    if (controlsRef.current && cameraStep !== 0) {
      controlsRef.current.object.position.y -= cameraStep
      controlsRef.current.target.y -= cameraStep
      controlsRef.current.update()
      cameraTravelRef.current = cameraFollow
    }
    let contactCount = 0
    let selectedResult: IKResult | null = null
    const frame = walkFramePosition(phase)
    const frameIndex = Math.floor(frame)
    const fraction = frame - frameIndex
    for (const [name, angle] of Object.entries(walk.hips)) robot.joints[name].setJointValue(angle)
    GAIT_ORDER.forEach((legId) => {
      const [, thigh, knee] = LEGS[legId].joints
      for (const [part, name] of [['thigh', thigh], ['knee', knee]]) {
        const key = `${legId}_${part}`
        const degrees = interpolateWalkAngle(walk.frames[frameIndex][key], walk.frames[frameIndex + 1][key], fraction)
        robot.joints[name].setJointValue(THREE.MathUtils.degToRad(degrees))
      }
    })
    robot.updateMatrixWorld(true)

    GAIT_ORDER.forEach((legId, index) => {
      const startPhase = index / GAIT_ORDER.length
      const localPhase = (phase - startPhase + 1) % 1
      const inContact = localPhase >= SWING_FRACTION
      contactStatesRef.current[legId] = inContact
      if (inContact) contactCount += 1
    })

    const physics = physicsRef.current
    advanceWalkPhysics(physics, GAIT_ORDER, phase, gait.speed, delta, gait.physics)
    applyBodyTransform(robot, physics, distance)

    GAIT_ORDER.forEach((legId, index) => {
      const home = gaitHomesRef.current[legId]
      if (!home) return
      const startPhase = index / GAIT_ORDER.length
      const localPhase = (phase - startPhase + 1) % 1
      sampleFootPath(pathOffsetsRef.current[legId], localPhase, pathSample)
      gaitTarget.set(home.x, home.y + pathSample.y - distance,
        GROUND_HEIGHT + pathSample.z)
      const marker = contactMarkerRefs.current[legId]
      if (marker) {
        const inContact = contactStatesRef.current[legId]
        marker.position.set(gaitTarget.x, gaitTarget.y, GROUND_HEIGHT + 0.004)
        if (marker.userData.inContact !== inContact) {
          marker.userData.inContact = inContact
          marker.scale.setScalar(inContact ? 1 : 0.72)
          marker.traverse((child) => {
            if (!(child instanceof THREE.Mesh)) return
            const material = child.material as THREE.MeshBasicMaterial
            material.color.set(inContact ? '#74d69a' : '#ff9f1c')
            material.opacity = inContact ? 0.92 : 0.28
          })
        }
      }
      if (legId === activeLegRef.current) {
        if (state.clock.elapsedTime - lastGaitPublishRef.current > 0.075)
          selectedResult = describeLegPose(robot, legId, gaitTarget, 0.004, 0, true)
        targetPosition.copy(gaitTarget)
        targetRef.current?.position.copy(gaitTarget)
      }
    })

    if (comMarkerRef.current) {
      comWorldPosition.copy(BODY_COM).applyQuaternion(robot.quaternion).add(robot.position)
      comMarkerRef.current.position.copy(comWorldPosition)
    }
    if (pathEditorRef.current) {
      const pathHome = gaitHomesRef.current[activeLegRef.current]
      if (pathHome) pathEditorRef.current.position.set(pathHome.x, pathHome.y - distance, pathHome.z)
    }

    if (state.clock.elapsedTime - lastGaitPublishRef.current > 0.075 && selectedResult) {
      lastGaitPublishRef.current = state.clock.elapsedTime
      publish(selectedResult, targetPosition, true)
      onGaitUpdate({
        phase,
        swingLeg,
        contacts: contactCount,
        bodyOffset: gait.physics ? physics.z : 0,
        roll: gait.physics ? THREE.MathUtils.radToDeg(physics.roll) : 0,
        pitch: gait.physics ? THREE.MathUtils.radToDeg(physics.pitch) : 0,
        distance,
        speed: forwardSpeed,
      })
    }
  })

  useEffect(() => {
    if (!loadError) return
    onTelemetry({
      converged: false,
      error: Infinity,
      iterations: 0,
      joints: [],
      actual: [0, 0, 0],
      target: [0, 0, 0],
      loaded: false,
      solving: false,
      message: loadError,
    })
  }, [loadError, onTelemetry])

  const selectedPathHome = gaitHomesRef.current[leg]

  return (
    <>
      <color attach="background" args={['#0b1015']} />
      <fog attach="fog" args={['#0b1015', 6, 12]} />
      <ambientLight intensity={0.6} />
      <CameraLight />
      <directionalLight position={[4, -3, 7]} intensity={1.3} color="#e9f4ff" castShadow shadow-mapSize={[2048, 2048]} />
      <directionalLight position={[-4, 2, 2]} intensity={0.42} color="#4aa8ff" />
      <Grid
        args={[12, 12]}
        position={[0, 0, gait.mode === 'walk' ? GROUND_HEIGHT : -0.225]}
        rotation={[Math.PI / 2, 0, 0]}
        cellSize={0.25}
        cellThickness={0.45}
        cellColor="#2b3946"
        sectionSize={1}
        sectionThickness={0.9}
        sectionColor="#466077"
        fadeDistance={8}
        infiniteGrid
      />
      <axesHelper args={[0.5]} position={[-0.8, 1.5, 0.01]} />
      {gait.mode === 'walk' && !gait.hardware && gait.physics && (Object.keys(LEGS) as LegId[]).map((legId) => (
        <group
          key={`contact-${legId}`}
          ref={(group) => {
            if (group) contactMarkerRefs.current[legId] = group
            else delete contactMarkerRefs.current[legId]
          }}
        >
          <mesh>
            <ringGeometry args={[0.065, 0.105, 32]} />
            <meshBasicMaterial color="#74d69a" transparent opacity={0.92} side={THREE.DoubleSide} depthWrite={false} />
          </mesh>
          <mesh position={[0, 0, 0.007]}>
            <circleGeometry args={[0.025, 20]} />
            <meshBasicMaterial color="#74d69a" transparent opacity={0.92} side={THREE.DoubleSide} depthWrite={false} />
          </mesh>
        </group>
      ))}
      {gait.mode === 'walk' && !gait.hardware && gait.physics && (
        <group ref={comMarkerRef}>
          <mesh>
            <sphereGeometry args={[0.045, 18, 14]} />
            <meshBasicMaterial color="#ff9f1c" depthTest={false} />
          </mesh>
          <Line
            points={[[0, 0, -0.02], [0, 0, -0.95]]}
            color="#ff9f1c"
            lineWidth={1.2}
            transparent
            opacity={0.55}
            depthTest={false}
          />
        </group>
      )}
      {robot && <primitive object={robot} />}
      {robot && gait.mode === 'robot' && <LiveRobot robot={robot} orbitRef={controlsRef} />}
      {robot && gait.mode === 'walk' && !gait.hardware && selectedPathHome && (
        <group ref={pathEditorRef} position={selectedPathHome.toArray()}>
          <Line
            points={visiblePathSamples}
            color="#ff9f1c"
            lineWidth={2.6}
            transparent
            opacity={0.92}
            depthTest={false}
            renderOrder={10}
          />
          {pathOffsetsRef.current[leg].map((point, index) => (
            <mesh
              key={`${leg}-${index}`}
              position={point.toArray()}
              renderOrder={11}
              onPointerDown={(event) => {
                event.stopPropagation()
                event.object.userData.pathLeg = leg
                setSelectedPathPoint(index)
                setSelectedPathObject(event.object as THREE.Mesh)
              }}
            >
              <sphereGeometry args={[index === selectedPathPoint ? 0.055 : 0.042, 18, 14]} />
              <meshStandardMaterial
                color={index === selectedPathPoint ? '#ff9f1c' : '#74c7ec'}
                emissive={index === selectedPathPoint ? '#7a3100' : '#123541'}
                emissiveIntensity={0.65}
                roughness={0.3}
                depthTest={false}
              />
            </mesh>
          ))}
        </group>
      )}
      <group ref={targetRef} visible={gait.mode === 'pose' || (gait.mode === 'walk' && !gait.hardware)}>
        <TargetMarker />
      </group>
      {robot && targetRef.current && gait.mode === 'pose' && (
        <TransformControls
          object={targetRef.current}
          mode="translate"
          size={0.72}
          translationSnap={undefined}
          onMouseDown={() => {
            draggingRef.current = true
            if (controlsRef.current) controlsRef.current.enabled = false
          }}
          onObjectChange={solveAtMarker}
          onMouseUp={() => {
            draggingRef.current = false
            if (controlsRef.current) controlsRef.current.enabled = true
            solveAtMarker()
          }}
        />
      )}
      {robot && gait.mode === 'walk' && !gait.hardware && selectedPathObject?.userData.pathLeg === leg && (
        <TransformControls
          object={selectedPathObject}
          mode="translate"
          showX={false}
          space="world"
          size={0.58}
          translationSnap={undefined}
          onMouseDown={() => {
            draggingRef.current = true
            if (controlsRef.current) controlsRef.current.enabled = false
          }}
          onObjectChange={() => {
            const pointObject = selectedPathObject
            if (!pointObject) return
            pathOffsetsRef.current[activeLegRef.current][selectedPathPoint].copy(pointObject.position)
            walkFramesRef.current = null
            setPathRevision((revision) => revision + 1)

            if (!gait.playing) {
              const home = gaitHomesRef.current[activeLegRef.current]
              if (!home) return
              gaitTarget.copy(home).add(pointObject.position)
              const result = solveLegIK(robot, activeLegRef.current, gaitTarget, 0.004, true)
              targetPosition.copy(gaitTarget)
              targetRef.current?.position.copy(gaitTarget)
              publish(result, gaitTarget, true)
            }
          }}
          onMouseUp={() => {
            draggingRef.current = false
            if (controlsRef.current) controlsRef.current.enabled = true
          }}
        />
      )}
      <CameraController controlsRef={controlsRef} />
    </>
  )
}

export const RobotViewport = forwardRef<ViewerHandle, {
  leg: LegId
  part?: 'hip' | 'thigh' | 'knee'
  gait: GaitSettings
  onTelemetry: (value: ViewerTelemetry) => void
  onGaitUpdate: (value: GaitTelemetry) => void
}>(function RobotViewport({ leg, part, gait, onTelemetry, onGaitUpdate }, ref) {
  const apiRef = useRef<ViewerHandle | null>(null)
  useImperativeHandle(ref, () => ({
    hardwareWalkFrames: () => apiRef.current?.hardwareWalkFrames() ?? [],
    setTarget: (target) => apiRef.current?.setTarget(target),
    homeTarget: () => apiRef.current?.homeTarget(),
    resetPath: () => apiRef.current?.resetPath(),
    resetPose: () => apiRef.current?.resetPose(),
    resetCamera: () => apiRef.current?.resetCamera(),
    setJointDegrees: (jointName, degrees) => apiRef.current?.setJointDegrees(jointName, degrees),
    setLimits: (joints) => apiRef.current?.setLimits(joints),
  }), [])

  return (
    <Canvas
      shadows="percentage"
      camera={{ position: [4.2, -4.8, 3.1], fov: 38, near: 0.01, far: 50, up: [0, 0, 1] }}
      dpr={[1, 2]}
      gl={{ antialias: true, toneMapping: THREE.ACESFilmicToneMapping, toneMappingExposure: 0.88 }}
    >
      <RobotScene leg={leg} part={part} gait={gait} onTelemetry={onTelemetry} onGaitUpdate={onGaitUpdate} apiRef={apiRef} />
    </Canvas>
  )
})
