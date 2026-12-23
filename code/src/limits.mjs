/**
 * Works out where a joint stops: a hand-set limit first, then a firm collision
 * in the model, then the URDF's value (which nothing has confirmed).
 */
export function resolveLimit(joint, end) {
  const override = joint.override_deg[end]
  if (override !== null) return { degrees: override, source: 'Set by you', unsure: false }
  const mesh = joint.mesh_stop_deg[end]
  if (mesh !== null && joint.mesh_stop_firm[end]) return { degrees: mesh, source: joint.mesh_stop_by?.[end] === 'plug' ? 'Cable or plug hits plastic' : 'Plastic hits plastic', unsure: false }
  return { degrees: joint.urdf_deg[end], source: 'From URDF, no clear stop', unsure: true }
}
