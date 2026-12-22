// Compile-time check of the generated types: `npx tsc -p .` fails if a field the portal relies on goes away.
import type { RobotSpec, Joint, Part, ActuatorCatalog, Corrections, PolicyContract, sim2real } from '../types'

const joint: Joint = { name: 'knee_left', type: 'revolute', parent: 'shin_l', child: 'thigh_l', axis: [0, 1, 0], origin_mm: [0, 0, 0], limits_deg: [0, 120] }
const morph: RobotSpec['morphology'][] = ['arm', 'bimanual', 'biped', 'biped_arms', 'humanoid', 'head']
const pj: sim2real.Joint = { name: 'knee_left', default_position: 0.5, kp: 800, kd: 12, effort_limit: 320, position_limit: [0, 1.9198621771937625] }
const kinds: PolicyContract['kind'][] = ['joystick', 'jump', 'drop']
type _Used = [Part, ActuatorCatalog, Corrections]
export { joint, morph, pj, kinds }
export type { _Used }
