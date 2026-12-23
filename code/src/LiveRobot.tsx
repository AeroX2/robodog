import { useEffect, useMemo, type MutableRefObject } from 'react'
import { useFrame, useThree } from '@react-three/fiber'
import type { OrbitControls as OrbitControlsImpl } from 'three-stdlib'
import * as THREE from 'three'
import { PointerURDFDragControls } from 'urdf-loader/src/URDFDragControls.js'
import type { URDFJointLike, URDFRobotLike } from './kinematics'
import { live, tellRobot, type RobotJoint } from './robotLink'

/** The ghost only appears where it is at least this far from the solid robot. */
const GHOST_MIN_DEG = 1

const { degToRad, radToDeg, clamp } = THREE.MathUtils

function setAngle(joint: URDFJointLike, degrees: number) {
  joint.ignoreLimits = true
  joint.setJointValue(degToRad(degrees))
  joint.ignoreLimits = false
}

function findByUrdfName(name: string): [string, RobotJoint] | undefined {
  return Object.entries(live.state.joints).find(([, joint]) => joint.urdf_joint === name)
}

function makeGhost(robot: URDFRobotLike) {
  const ghost = robot.clone(true) as URDFRobotLike
  const material = new THREE.MeshBasicMaterial({
    color: '#ff9f1c',
    transparent: true,
    opacity: 0.32,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  })
  const meshes: { mesh: THREE.Mesh; joints: string[] }[] = []
  ghost.traverse((child) => {
    if (!(child instanceof THREE.Mesh)) return
    child.material = material
    child.castShadow = false
    child.receiveShadow = false
    // Every moving joint between this part and the body.
    const joints: string[] = []
    for (let parent: THREE.Object3D | null = child; parent; parent = parent.parent) {
      if ((parent as URDFJointLike).jointType === 'revolute') joints.push(parent.name)
    }
    meshes.push({ mesh: child, joints })
  })
  return { ghost, material, meshes }
}

/** Dragging joints on the solid robot, and a ghost at the real robot's position. */
export function LiveRobot({ robot, orbitRef }: { robot: URDFRobotLike; orbitRef: MutableRefObject<OrbitControlsImpl | null> }) {
  const { camera, gl } = useThree()
  const { ghost, material, meshes } = useMemo(() => makeGhost(robot), [robot])
  useEffect(() => () => material.dispose(), [material])

  useEffect(() => {
    const controls = new PointerURDFDragControls(robot, camera, gl.domElement)
    const setOrbit = (enabled: boolean) => { if (orbitRef.current) orbitRef.current.enabled = enabled }
    controls.onHover = () => {
      setOrbit(false)
      gl.domElement.style.cursor = 'grab'
    }
    controls.onUnhover = () => {
      setOrbit(true)
      gl.domElement.style.cursor = ''
    }
    controls.updateJoint = (target, angle) => {
      const joint = target as URDFJointLike
      const found = findByUrdfName(joint.name)
      if (!found) return setAngle(joint, radToDeg(angle))
      const [key, info] = found
      // A joint we can see but not drive follows the real one instead.
      if (info.actual !== null && !info.armed) return
      const degrees = clamp(radToDeg(angle), ...info.limits)
      setAngle(joint, degrees)
      if (info.armed) tellRobot('goal', { joint: key, degrees })
    }
    // Looking for a part under the pointer is slow, so skip it while orbiting.
    const orbit = orbitRef.current
    let orbiting = false
    const onOrbitStart = () => { orbiting = true }
    const onOrbitEnd = () => { orbiting = false }
    orbit?.addEventListener('start', onOrbitStart)
    orbit?.addEventListener('end', onOrbitEnd)
    const findPart = controls.update.bind(controls)
    controls.update = () => { if (!orbiting) findPart() }
    // Notice what is under the pointer before the camera controls see the press.
    const view = gl.domElement.parentElement
    view?.addEventListener('pointerdown', controls._mouseMove, true)
    // Letting go outside the view must still end the drag.
    const release = () => controls.setGrabbed(false)
    window.addEventListener('mouseup', release)
    window.addEventListener('blur', release)
    return () => {
      orbit?.removeEventListener('start', onOrbitStart)
      orbit?.removeEventListener('end', onOrbitEnd)
      view?.removeEventListener('pointerdown', controls._mouseMove, true)
      window.removeEventListener('mouseup', release)
      window.removeEventListener('blur', release)
      controls.dispose()
      setOrbit(true)
      gl.domElement.style.cursor = ''
    }
  }, [robot, camera, gl, orbitRef])

  const wasArmed = useMemo(() => new Set<string>(), [robot])
  useFrame(() => {
    const apart = new Set<string>()
    for (const [key, info] of Object.entries(live.state.joints)) {
      const solid = robot.joints[info.urdf_joint]
      const shadow = ghost.joints[info.urdf_joint]
      if (!solid || !shadow) continue
      if (info.actual === null) {
        wasArmed.delete(key)
        setAngle(shadow, radToDeg(solid.angle ?? 0))
        continue
      }
      setAngle(shadow, info.actual)
      if (!info.armed) setAngle(solid, info.actual)
      else if (!wasArmed.has(key)) setAngle(solid, info.goal ?? info.actual)
      if (info.armed) wasArmed.add(key)
      else wasArmed.delete(key)
      if (Math.abs(radToDeg(solid.angle ?? 0) - info.actual) > GHOST_MIN_DEG) apart.add(info.urdf_joint)
    }
    for (const { mesh, joints } of meshes) mesh.visible = joints.some((name) => apart.has(name))
  })

  return <primitive object={ghost} />
}
