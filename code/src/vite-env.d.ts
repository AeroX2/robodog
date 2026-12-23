/// <reference types="vite/client" />

declare module 'urdf-loader' {
  import { LoadingManager, Object3D } from 'three'

  export default class URDFLoader {
    constructor(manager?: LoadingManager)
    packages: string | Record<string, string>
    load(
      url: string,
      onLoad: (robot: Object3D & { joints: Record<string, Object3D> }) => void,
      onProgress?: (event: ProgressEvent) => void,
      onError?: (error: unknown) => void,
    ): void
  }
}

declare module 'urdf-loader/src/URDFDragControls.js' {
  import { Camera, Object3D } from 'three'

  export class PointerURDFDragControls {
    constructor(scene: Object3D, camera: Camera, domElement: HTMLElement)
    enabled: boolean
    manipulating: Object3D | null
    update(): void
    updateJoint(joint: Object3D, angle: number): void
    onDragStart(joint: Object3D): void
    onDragEnd(joint: Object3D): void
    onHover(joint: Object3D): void
    onUnhover(joint: Object3D): void
    setGrabbed(grabbed: boolean): void
    _mouseMove: (event: MouseEvent) => void
    dispose(): void
  }
}
