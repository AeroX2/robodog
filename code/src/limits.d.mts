export type Pair<T> = [T, T]

export type MotorMapJoint = {
  /** 8 hex digits, e.g. 1F4383B7. */
  motor_id: string | null
  /** Motor shaft radians per simulator degree; negative if the motor runs backwards. */
  motor_rad_per_deg: number | null
  motor_direction?: 1 | -1 | null
  urdf_joint: string
  urdf_deg: Pair<number>
  mesh_stop_deg: Pair<number | null>
  mesh_stop_firm: Pair<boolean>
  mesh_stop_by?: Pair<'plastic' | 'plug' | null>
  override_deg: Pair<number | null>
}

export function resolveLimit(joint: MotorMapJoint, end: 0 | 1): { degrees: number; source: string; unsure: boolean }
