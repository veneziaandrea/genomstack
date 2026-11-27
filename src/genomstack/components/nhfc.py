import math
from .base import Component


def _cross(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _build_allocation_matrix(rotors_spec: list[dict]) -> list[float]:
    """Build a 6x8 row-major allocation matrix G from per-rotor position/spin/coefficients."""
    max_rotors = 8
    if not (1 <= len(rotors_spec) <= max_rotors):
        raise ValueError(f'Expected 1..{max_rotors} rotors in rotors_spec, got {len(rotors_spec)}')

    cols = [[0.0] * 6 for _ in range(max_rotors)]
    for i, rotor in enumerate(rotors_spec):
        px, py, pz = (float(v) for v in rotor['pos'])
        ax, ay, az = (float(v) for v in rotor.get('axis', (0.0, 0.0, 1.0)))
        norm = math.sqrt(ax * ax + ay * ay + az * az)
        if norm <= 0.0:
            raise ValueError(f'Rotor {i} has zero thrust axis')
        zx, zy, zz = ax / norm, ay / norm, az / norm
        cf = float(rotor['cf'])
        ct = float(rotor['ct'])
        spin = str(rotor['spin']).strip().lower()
        if spin not in ('cw', 'ccw'):
            raise ValueError(f'Rotor {i} spin must be "cw" or "ccw", got {spin!r}')
        # CW rotation around +Z pushes air down and exerts +Z reaction torque on the body
        sign = 1.0 if spin == 'cw' else -1.0

        tx, ty, tz = _cross((px, py, pz), (zx, zy, zz))
        cols[i][0] = cf * zx
        cols[i][1] = cf * zy
        cols[i][2] = cf * zz
        cols[i][3] = cf * tx + sign * ct * zx
        cols[i][4] = cf * ty + sign * ct * zy
        cols[i][5] = cf * tz + sign * ct * zz

    return [cols[c][r] for r in range(6) for c in range(max_rotors)]


def _normalize_gains(raw_gain: dict) -> dict[str, float]:
    """Expand legacy isotropic `*xy` gain keys into explicit `x`/`y` gains."""
    gain = {k: float(v) for k, v in raw_gain.items()}
    for prefix in ('Kp', 'Kv', 'Ki', 'Kq', 'Kw'):
        xy_key = f'{prefix}xy'
        if xy_key in gain:
            xy_val = gain.pop(xy_key)
            gain.setdefault(f'{prefix}x', xy_val)
            gain.setdefault(f'{prefix}y', xy_val)
    return gain


class Nhfc(Component):
    START_ORDER = 40

    def setup(self) -> None:
        gain = _normalize_gains(self.component_cfg.gain)
        sat = dict(self.component_cfg.get('sat') or {'x': 1.0, 'v': 2.0, 'ix': 0.5})
        emerg = dict(
            self.component_cfg.get('emerg')
            or {'descent': 0.5, 'dx': 0.5, 'dq': 15.0, 'dv': 9.5, 'dw': 19.5}
        )
        wlimit = dict(
            self.component_cfg.get('wlimit')
            or self.cfg.geom.get('wlimit')
            or {'wmin': 16, 'wmax': 110}
        )

        if 'G' in self.cfg.geom:
            G = [float(v) for v in self.cfg.geom['G']]
            self.call('set_geom', {'mass': float(self.cfg.inertial.mass), 'G': G, 'J': list(self.cfg.inertial.J)})
        elif 'rotors_spec' in self.cfg.geom:
            G = _build_allocation_matrix(self.cfg.geom['rotors_spec'])
            self.call('set_geom', {'mass': float(self.cfg.inertial.mass), 'G': G, 'J': list(self.cfg.inertial.J)})
        else:
            self.call('set_gtmrp_geom', self.cfg.geom)
            self.call('set_mass', mass=self.cfg.inertial.mass)

        self.call('set_wlimit', wlimit)
        self.call('set_control_mode', att_mode='::nhfc::tilt_prioritized')
        self.call('set_servo_gain', gain=gain)
        self.call('set_saturation', sat=sat)
        self.call('set_emerg', emerg=emerg)

        self.connect_port('state', 'pom/frame/robot')
        self.connect_port('reference', 'maneuver/desired')
        self.connect_port('rotor_measure', 'rotorcraft/rotor_measure')

    def start(self) -> None:
        self.call('servo', ack=True)
