"""Derive static geometry and force data from an unpacked AC car."""

import bisect
import math
import re
from itertools import pairwise

import numpy as np


def scalar(section, name, default=None):
    try:
        value = float(section[name])
    except (KeyError, ValueError, TypeError):
        return default
    return value if math.isfinite(value) else default


def vector(section, key):
    raw = section.get(key, "")
    try:
        result = np.array([float(value) for value in raw.split(",")])
    except ValueError:
        return None
    return result if result.shape == (3,) and np.all(np.isfinite(result)) else None


def road_rotation(heading, gradient):
    """Columns are chassis left, up and forward on the local road plane."""
    grade, crossfall = gradient
    sn, cs = math.sin(heading), math.cos(heading)
    yaw = np.array(((cs, 0., sn), (0., 1., 0.), (-sn, 0., cs)))
    up = np.array((-crossfall, 1., -grade)) / math.sqrt(1 + grade**2 + crossfall**2)
    forward = np.array((0., grade, 1.)) / math.hypot(1., grade)
    return yaw @ np.column_stack((np.cross(up, forward), up, forward))


def graphics_mount(basic):
    """Column-vector transform from KN5 coordinates to the main chassis frame."""
    mount = np.eye(4)
    angle = math.radians(scalar(basic, "GRAPHICS_PITCH_ROTATION", 0.))
    c, s = math.cos(angle), math.sin(angle)
    mount[1:3, 1:3] = ((c, -s), (s, c))
    translation = vector(basic, "GRAPHICS_OFFSET")
    if translation is not None:
        mount[:3, 3] = translation
    return mount


def wheel_joint(section, base):
    for side in ("A", "B"):
        if section.get(base + "_BODY_" + side, "").upper().startswith("HUB_"):
            other = "A" if side == "B" else "B"
            return vector(section, base + "_POS_" + side), vector(
                section, base + "_POS_" + other
            )
    return None, None


def linkage_curve(controls, suspension):
    """Solve the fixed-length tie rod about the static kingpin at nominal ride height."""
    lock = scalar(controls, "STEER_LOCK", 0)
    ratio = scalar(controls, "STEER_RATIO", 0)
    travel = scalar(controls, "LINEAR_STEER_ROD_RATIO", 0)
    if min(lock, ratio) <= 0 or not travel:
        return {}
    upper, lower, tie, rack = [
        vector(suspension, key)
        for key in ("WBTYRE_TOP", "WBTYRE_BOTTOM", "WBTYRE_STEER", "WBCAR_STEER")
    ]
    if suspension.get("TYPE", "").upper() == "COSMIC":
        tie, rack = wheel_joint(suspension, "STEER_JOINT_0")
        for key, value in suspension.items():
            if key.endswith("_KP") and value in ("0", "1"):
                point, _ = wheel_joint(suspension, key[:-3])
                if point is not None:
                    if value == "1":
                        upper = point
                    else:
                        lower = point
    if any(point is None for point in (upper, lower, tie, rack)):
        return {}
    axis = upper - lower
    norm = np.linalg.norm(axis)
    if norm < 1e-6:
        return {}
    axis /= norm
    center = lower + np.dot(tie - lower, axis) * axis
    radial = tie - center
    arc = np.cross(axis, radial)
    rod_sq = np.dot(tie - rack, tie - rack)
    forward = np.array((0.0, 0.0, 1.0))

    def right_angles(handwheel):
        # Suspension hardpoint X points inboard. In the right wheel's frame
        # this is positive body-left. Mirror the same assembly for the left.
        delta = center - rack - [travel * handwheel / ratio, 0, 0]
        a, b = np.dot(delta, radial), np.dot(delta, arc)
        scale = math.hypot(a, b)
        if scale < 1e-10:
            return None
        c = (rod_sq - np.dot(delta, delta) - np.dot(radial, radial)) / (2 * scale)
        if abs(c) > 1.000001:
            return None
        phase = math.atan2(b, a)
        sweep = math.acos(max(-1.0, min(1.0, c)))
        turn = min(
            (
                math.remainder(phase + sweep, 2 * math.pi),
                math.remainder(phase - sweep, 2 * math.pi),
            ),
            key=abs,
        )
        # Steering is the horizontal angle of the wheel's rolling direction.
        f = (
            forward * math.cos(turn)
            + np.cross(axis, forward) * math.sin(turn)
            + axis * axis[2] * (1 - math.cos(turn))
        )
        # Rotate the outward-pointing right spindle about the same kingpin.
        # Its vertical projection gives positive camber when the wheel top leans out.
        camber = math.radians(scalar(suspension, "STATIC_CAMBER", 0.))
        outward = np.array((-math.cos(camber), -math.sin(camber), 0.))
        spindle = (outward * math.cos(turn) + np.cross(axis, outward) * math.sin(turn)
                   + axis * np.dot(axis, outward) * (1 - math.cos(turn)))
        return math.atan2(f[0], f[2]), -math.asin(float(np.clip(spindle[1], -1., 1.)))

    inputs = np.linspace(-lock, lock, 81)
    angles = [right_angles(angle) for angle in inputs]
    if any(pair is None or abs(pair[0]) >= math.radians(80) for pair in angles):
        return {}
    right, camber = zip(*angles)
    curve = [(float(h), -right[-i - 1], right[i]) for i, h in enumerate(inputs)]
    curve[len(curve) // 2] = (0.0, 0.0, 0.0)
    center_gain = (right_angles(0.1)[0] - right_angles(-0.1)[0]) / math.radians(0.2)
    if center_gain <= 0 or lock * center_gain >= 80:
        return {}
    return {
        "steering_lock_deg": lock,
        "steering_ratio": 1 / center_gain,
        "steering_curve": curve,
        "steering_camber_curve": [(float(h), camber[-i - 1], camber[i]) for i, h in enumerate(inputs)],
    }


def _corner_leverage(section, elements, side):
    """Differentiate the nominal mirrored corner's rigid link and hinge constraints.

    Coordinates in POS_A/B share the wheel-local reference. Treat unmirrored
    sprung subframes as chassis here. The tie rod holds steering fixed as the
    hub rises; rotations of point-like links may be free, but their endpoint
    velocities and the spring extension must be determined.
    """
    bodies = ["HUB_L"] + [v for k,v in section.items() if k.endswith("_NAME")
                          and section.get(k[:-5]+"_MIRROR") == "1"]
    if len(set(bodies)) != len(bodies) or len(bodies) > 32:
        return {}, {}, None
    def jac(name, point):
        matrix = np.zeros((3,6*len(bodies)))
        if name in bodies:
            j = 6*bodies.index(name)
            x,y,z = point
            matrix[:,j:j+3] = np.eye(3)
            matrix[:,j+3:j+6] = ((0,z,-y),(-z,0,x),(y,-x,0))
        return matrix

    rows, hinges = [], {}
    for key in section:
        if not re.fullmatch(r"(DJ|HJ)\d+|STEER_JOINT_\d+", key) :
            continue
        # The two halves can have different fore/aft pickup points (e.g. a
        # Z-bar). A coincident inter-member hinge transfers its axis to both
        # halves; the separate droplinks still use their respective parity.
        parity = section.get(key+"_PARITY")
        if key.startswith("DJ") and parity in ("0","1") and parity != side:
            continue
        a,b = (section.get(key+"_BODY_"+end, "CHASSIS") for end in "AB")
        if not (a in bodies or b in bodies):
            continue
        pa,pb = (vector(section,key+"_POS_"+end) for end in "AB")
        if pa is None or pb is None:
            continue
        delta = pb-pa
        length = np.linalg.norm(delta)
        if length < 1e-8:
            continue
        axis = delta/length
        if key.startswith("HJ"):
            if a == b:
                hinges[section[key]] = (a, axis)
            else:
                # Equal velocities at both points allow only rotation about the hinge.
                for point in (pa,pb):
                    rows.extend(jac(a,point)-jac(b,point))
        else:
            rows.append(axis @ (jac(b,pb)-jac(a,pa)))
    rows.append(jac("HUB_L",(0,0,0))[1])
    matrix = np.asarray(rows)
    rhs = np.zeros(len(rows))
    rhs[-1] = 1.
    velocity = np.linalg.lstsq(matrix,rhs,rcond=None)[0]
    if np.max(abs(matrix @ velocity-rhs)) > 1e-5:
        return {}, {}, None
    def determined(row):
        # Discard unsupported or disconnected mechanisms whose force point is free.
        multipliers = np.linalg.lstsq(matrix.T,row,rcond=None)[0]
        return np.max(abs(matrix.T @ multipliers-row)) < 1e-6
    coils, bars = {}, {}
    for key,e in elements.items():
        if "_COILOVER_" in key:
            pa,pb = vector(e,"POS_A"),vector(e,"POS_B")
            if pa is None or pb is None or np.linalg.norm(pb-pa) < 1e-8:
                continue
            row = (pb-pa)/np.linalg.norm(pb-pa) @ (jac(e.get("BODY_B"),pb)-jac(e.get("BODY_A"),pa))
            ratio = abs(float(row @ velocity))
            if 1e-4 < ratio and determined(row):
                coils[key] = ratio
        elif "_TORSION_" in key and e.get("HINGE") in hinges:
            body,axis = hinges[e["HINGE"]]
            j = 6*bodies.index(body)+3
            row = np.zeros(len(velocity))
            row[j:j+3] = axis
            if determined(row):
                # Angular velocity is an axial vector: mirrored members about a
                # lateral axis twist in roll; about a vertical/longitudinal axis in heave.
                if abs(axis[0]) > .999 or abs(axis[0]) < .001:
                    angular_rate = float(row @ velocity)
                    reflection = 1. if side == "0" or abs(axis[0]) > .999 else -1.
                    bars[key] = reflection*angular_rate
    # Translation and rotation of the constrained upright for one metre of
    # wheel jounce. A free linkage component cannot define an anti-dive geometry.
    axes = (0, 2, 3, 5)
    basis = np.eye(len(velocity))
    upright = velocity[list(axes)] if all(determined(basis[i]) for i in axes) else None
    return coils, bars, upright


def cosmic_leverage(section, elements):
    left, left_bars, left_upright = _corner_leverage(section,elements,"0")
    right, right_bars, right_upright = _corner_leverage(section,elements,"1")
    coils = {k: math.sqrt(.5*(v*v+right[k]**2)) for k,v in left.items() if k in right}
    links = {}
    for k, a in left_bars.items():
        if k in right_bars:
            b = right_bars[k]
            # Energy = 1/2 k(theta_L-theta_R)^2. Project onto heave and
            # roll of the symmetric axle, retaining crossed droplink signs.
            links[k] = (((a+b)*.5)**2, ((a-b)*.5)**2)
    rates = .5*(left_upright + right_upright) if left_upright is not None and right_upright is not None else None
    return coils, links, rates


def longitudinal_flex_hinge(section,elements,coil):
    """Wheel-difference stiffness, location and axis of a sprung subframe hinge."""
    supported = {coil.get("BODY_A"),coil.get("BODY_B")}
    for name, torsion in elements.items():
        if "_TORSION_" not in name:
            continue
        key = next((k for k,v in section.items() if re.fullmatch(r"HJ\d+",k)
                    and v==torsion.get("HINGE")),None)
        if key is None:
            continue
        bodies = {section.get(key+"_BODY_"+s,"CHASSIS") for s in "AB"}
        if "CHASSIS" not in bodies or not (bodies-{"CHASSIS"}) & supported:
            continue
        pa,pb = (vector(section,key+"_CARPOS_"+s) for s in "AB")
        if pa is None or pb is None or np.linalg.norm(pb-pa)<1e-8:
            continue
        axis = (pb-pa)/np.linalg.norm(pb-pa)
        track = scalar(section,"TRACK",0.)
        rate = scalar(torsion,"RATE",0.)
        if abs(axis[2])>.9 and track>0 and rate>0:
            return math.degrees(rate)/(track*axis[2])**2, pa, axis
    return None


def damper_table(data, damper, setup, axle, side, direction, motion):
    """Combine authored force-vs-speed LUTs at their shared transition speed."""
    curves = []
    for band,prefix in (("SLOW",""),("FAST","FAST_")):
        name = f"DAMPER_{prefix}{direction}_{side}_C0"
        index = int(scalar(setup.get(name, {}), "DEFAULT", 0))
        points = lut(data, damper.get(f"{direction}_{band}_{index}", ""))
        if points and min(min(x,y) for x,y in points) >= 0:
            curves.append(points)
    points = [(0.,0.)]
    for curve in curves:
        offset = points[-1][1]-curve[0][1] if curve[0][0] == points[-1][0] else 0.
        points.extend((x, max(0.,y+offset)) for x,y in curve if x>points[-1][0])
    if len(points)>1:
        return [(x/motion,y*motion) for x,y in points]
    slow = scalar(axle,"DAMP_"+direction,0.)
    fast = scalar(axle,"DAMP_FAST_"+direction,slow)
    knee = scalar(axle,"DAMP_FAST_"+direction+"THRESHOLD",1.)
    if knee <= 0 or knee > 100 or min(slow,fast)<0:
        return [(0.,0.),(100.,max(0.,slow)*100.)]
    return [(0.,0.),(knee,slow*knee),(knee+100.,slow*knee+100.*fast)]


def suspension_data(model, data, suspension, tyres, dampers, setup, car):
    """Import only axles with usable springs, tyre stiffness and unsprung masses."""
    suffix = compound_suffix(tyres)
    for axle,side in (("FRONT","LF"),("REAR","LR")):
        wheel = suspension.get(axle,{})
        tyre = tyres.get(axle+suffix,{})
        hub = scalar(wheel,"HUB_MASS",0.)
        if hub<=0 or model.get(axle.lower()+"_tyre_rate_n_per_m",0.)<=0:
            continue
        rate = scalar(wheel,"SPRING_RATE",0.)
        motion = 1.
        roll = scalar(suspension.get("ARB",{}),axle,0.)
        heave = 0.
        bump, droop = (scalar(wheel,k) for k in ("BUMPSTOP_UP","BUMPSTOP_DN"))
        extra = {}
        stop = scalar(wheel,"BUMP_STOP_RATE",0.)
        if wheel.get("TYPE","").upper()=="COSMIC":
            elements = {k:v for k,v in suspension.items() if k.startswith(axle+"_")}
            coils, bars, upright = cosmic_leverage(wheel, elements)
            radius = model.get(axle.lower() + "_wheel_radius_m", 0.)
            if upright is not None and radius > 0.:
                inward, forward, pitch, camber = map(float, upright)
                extra.update(camber_per_m=camber, contact_inboard_per_m=inward + radius*camber,
                             hub_forward_per_m=forward, upright_pitch_per_m=pitch)
            # A single symmetric corner coilover is supported. Do not sum unrelated
            # heave actuators or apply a piston rate as a wheel rate without geometry.
            key = axle+"_COILOVER_0"
            if key not in coils or len(coils)!=1:
                continue
            motion = coils[key]
            coil = elements[key]
            rate = scalar(coil,"RATE",0.)*motion**2
            stop = scalar(coil,"END_RATE",0.)*motion**2
            length = float(np.linalg.norm(vector(coil,"POS_B")-vector(coil,"POS_A")))
            minimum,maximum = (scalar(coil,k) for k in ("MIN_LENGTH","MAX_LENGTH"))
            bump = (length-minimum)/motion if minimum is not None and minimum>0 else None
            droop = (maximum-length)/motion if maximum is not None and maximum>0 else None
            if minimum is not None and maximum is not None and minimum>=maximum:
                bump = droop = None
            # Wheel travel is measured from loaded equilibrium; COSMIC lengths,
            # rubber gap and preload are specified at the design pickup locations.
            extra["design_preload_n"] = (scalar(coil,"PRELOAD_FORCE",0.) +
                                         scalar(coil,"PRELOAD",0.)*scalar(coil,"RATE",0.))*motion
            extra["end_taper_mps"] = max(0.,scalar(coil,"END_VTAPER",0.))/motion
            extra["end_release_mps"] = max(0.,scalar(coil,"END_VMAX",0.))/motion
            rubber = lut(data,coil.get("BUMPSTOP_LUT"))
            if (len(rubber)>=2 and rubber[0]==(0.,0.) and
                    all(a[1]<=b[1] for a,b in zip(rubber,rubber[1:]))):
                extra["rubber_gap_m"] = max(0.,scalar(coil,"BUMPSTOP_GAP",0.))/motion
                extra["rubber_curve"] = [(x/motion,y*motion) for x,y in rubber]
            for name,(anti,common) in bars.items():
                # COSMIC RATE is torque per degree; Jacobians use radians per metre.
                torsion = math.degrees(scalar(elements[name],"RATE",0.))
                roll += torsion*anti
                heave += torsion*common
            hinge = longitudinal_flex_hinge(wheel, elements, coil)
            if hinge and rate > 0:
                flex, origin, axis = hinge
                pair = .5*rate + roll
                roll = max(0., 1/(1/pair+1/flex) - .5*rate)
                # The two roll compliances act in series. The portion of axle
                # articulation carried by the hinge also carries its contact-force moment.
                fraction = scalar(suspension.get("BASIC", {}), "CG_LOCATION", .5)
                axle_z = model.get("wheelbase_m", 0.)*(int(axle == "FRONT")-fraction)
                rake = float(axis[1]/axis[2])
                height = origin[1] + rake*(axle_z-origin[2]) + radius - scalar(wheel, "BASEY", 0.)
                extra.update(flex_share=pair/(flex+pair), flex_axis_rake=rake,
                             flex_height_over_track=float(height/scalar(wheel, "TRACK")))
        if rate <= 0:
            continue
        table = dampers.get(axle+"_C0",{}) if dampers.get("HEADER",{}).get("ENABLE")=="1" else {}
        model[axle.lower()+"_suspension"] = dict(
            hub_mass_kg=hub, wheel_rate_n_m=rate, tyre_damping_ns_m=max(0.,scalar(tyre,"DAMP",0.)),
            bump=damper_table(data,table,setup,wheel,side,"BUMP",motion),
            rebound=damper_table(data,table,setup,wheel,side,"REBOUND",motion),
            roll_link_n_m=max(0.,roll), heave_link_n_m=max(0.,heave),
            bump_gap_m=bump, droop_gap_m=droop, stop_rate_n_m=max(0.,stop), **extra)
    if "front_suspension" in model and "rear_suspension" in model:
        sprung = model.get("mass_kg",0.)-2*sum(model[k+"_suspension"]["hub_mass_kg"] for k in ("front","rear"))
        box = vector(car.get("BASIC",{}),"INERTIA")
        if sprung>0 and box is not None and min(box)>0:
            model["pitch_inertia_kgm2"] = sprung*(box[1]**2+box[2]**2)/12
            model["roll_inertia_kgm2"] = sprung*(box[0]**2+box[1]**2)/12


def resolve_resource(data, name):
    if not name:
        return None
    root = data.resolve()
    path = (data / name.replace("\\", "/")).resolve()
    if (
        path.is_relative_to(root)
        and path.is_file()
        and path.stat().st_size < 2 * 1024**2
    ):
        return path
    return None


def lut(data, spec):
    if not spec:
        return []
    if spec.startswith("(") and spec.endswith(")"):
        lines = [
            entry.replace("=", "|") for entry in spec[1:-1].split("|") if entry.strip()
        ]
    else:
        path = resolve_resource(data, spec)
        if not path:
            return []
        lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
    points = {}
    for line in lines:
        parts = line.split(";")[0].split("//")[0].split("|")
        if len(parts) != 2:
            continue
        try:
            x, y = map(float, parts)
        except ValueError:
            continue
        if math.isfinite(x) and math.isfinite(y):
            points[x] = y
    return sorted(points.items())


def sample(points, x, default=0.0):
    if not points:
        return default
    i = bisect.bisect_left(points, (x,))
    if i == 0:
        return points[0][1]
    if i == len(points):
        return points[-1][1]
    x0, y0 = points[i - 1]
    x1, y1 = points[i]
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def compound_suffix(tyres):
    index = scalar(tyres.get("COMPOUND_DEFAULT", {}), "INDEX", 0)
    return "_" + str(int(index)) if index > 0 and index.is_integer() else ""


def axle_data(model, data, tyres, suspension):
    suffix = compound_suffix(tyres)
    rr = []
    front = tyres.get("FRONT"+suffix, tyres.get("FRONT", {}))
    model_name = front.get("SHORT_NAME") or front.get("NAME")
    if model_name:
        model["tyre_compound_short_name"] = model_name
    if scalar(tyres.get("VIRTUALKM", {}), "USE_LOAD") == 1:
        model["tyre_wear_use_load"] = 1
    spread = scalar(tyres.get("ADDITIONAL1", {}), "CAMBER_TEMP_SPREAD_K")
    if spread is not None and spread >= 0:
        model["tyre_camber_temperature_spread"] = spread
    temp_ratio = scalar(tyres.get("_EXTENSION", {}), "PRACTICAL_TEMP_RATIO")
    if temp_ratio is not None and 0 <= temp_ratio <= 1:
        model["tyre_surface_grip_temperature_fraction"] = temp_ratio
    for axle in ("front", "rear"):
        name = axle.upper()
        tyre = tyres.get(name + suffix, tyres.get(name, {}))
        thermal = tyres.get(
            "THERMAL_" + name + suffix, tyres.get("THERMAL_" + name, {})
        )
        wheel = suspension.get(name, {})
        values = {
            "track_m": scalar(wheel, "TRACK"),
            "wheel_radius_m": scalar(tyre, "RADIUS"),
            "wheel_inertia_kgm2": scalar(tyre, "ANGULAR_INERTIA"),
            "tyre_reference_load_n": scalar(tyre, "FZ0"),
            "tyre_peak_angle_deg": scalar(tyre, "FRICTION_LIMIT_ANGLE"),
            "tyre_mu_x": scalar(tyre, "DX_REF"),
            "tyre_mu_y": scalar(tyre, "DY_REF"),
            "tyre_cold_pressure_psi": scalar(tyre, "PRESSURE_STATIC"),
            "tyre_ideal_pressure_psi": scalar(tyre, "PRESSURE_IDEAL"),
            "tyre_pressure_loss_per_psi": scalar(tyre, "PRESSURE_D_GAIN"),
            "pressure_rolling_coefficient_per_psi": scalar(tyre, "PRESSURE_RR_GAIN", 0.) / 1000,
            "tyre_speed_sensitivity_s_per_m": scalar(tyre, "SPEED_SENSITIVITY"),
            "tyre_rate_n_per_m": scalar(tyre, "RATE"),
            "tyre_pressure_spring_gain": scalar(tyre, "PRESSURE_SPRING_GAIN"),
            "tyre_cx_mult": scalar(tyre, "CX_MULT"),
            "tyre_dropoff_gain": scalar(tyre, "DROPOFF_FACTOR_0"),
            "tyre_dropoff_exponent": scalar(tyre, "DROPOFF_FACTOR_1"),
            "tyre_flex_gain": scalar(tyre, "FLEX_GAIN"),
            "tyre_combined_exponent": scalar(tyre, "COMBINED_FACTOR"),
            "tyre_combined_brake_mult": scalar(tyre, "COMBINED_FACTOR_BRAKE_MULT"),
            "tyre_pressure_flex_gain": scalar(tyre, "PRESSURE_FLEX_GAIN"),
            "tyre_aligning_scale": scalar(tyre, "SAT_MULT"),
            "tyre_radius_growth_m_per_rad_s": scalar(tyre, "RADIUS_ANGULAR_K", 0.) / 1000,
        }
        falloff_speed = scalar(tyre, "FALLOFF_SPEED")
        if falloff_speed is not None and falloff_speed >= 0:
            model[axle+"_tyre_falloff_speed"] = falloff_speed
        for field, val in values.items():
            if (
                val is not None
                and val > 0
                and (field != "tyre_peak_angle_deg" or val < 80)
            ):
                model[axle + "_" + field] = val
        for field, section, key in (
            ("tyre_combined_shape", tyre, "COMBINED_FACTOR_1"),
            ("tyre_combined_load_gain", tyre, "COMBINED_FACTOR_LOAD_K"),
            ("static_camber_deg", wheel, "STATIC_CAMBER"),
            ("tyre_camber_gain", tyre, "CAMBER_GAIN"),
            ("tyre_brake_dx_mod", tyre, "BRAKE_DX_MOD"),
        ):
            value = scalar(section, key)
            if value is not None and (field != "static_camber_deg" or abs(value) < 90) and (
                    field != "tyre_brake_dx_mod" or value > -1):
                model[axle + "_" + field] = value
        width, radius = scalar(tyre, "WIDTH", 0.), values["wheel_radius_m"]
        if width > 0 and radius and radius > 0 and "FRICTION_K" in thermal and "ROLLING_K" in thermal:
            model[axle + "_tyre_tread_area_m2"] = 2 * math.pi * radius * width
            for key, field in (("FRICTION_K", "friction_heat"), ("ROLLING_K", "core_rolling_heat"),
                               ("SURFACE_ROLLING_K", "surface_rolling_heat"), ("COOL_FACTOR", "cool_factor"),
                               ("SURFACE_TRANSFER", "surface_transfer"), ("PATCH_TRANSFER", "patch_transfer"),
                               ("CORE_TRANSFER", "core_transfer"), ("INTERNAL_CORE_TRANSFER", "internal_core_transfer")):
                value = scalar(thermal, key)
                if value is not None and value >= 0:
                    model[axle + "_tyre_" + field] = value
        rr_speed = scalar(tyre, "ROLLING_RESISTANCE_1")
        if rr_speed is not None and rr_speed > 0:
            model[axle + "_rolling_speed_factor"] = rr_speed / 1000.
        for axis in ("x", "y"):
            exp = scalar(tyre, "LS_EXP" + axis.upper())
            if exp is not None and 0 < exp <= 2:
                model[axle + "_tyre_load_exp_" + axis] = exp
            curve = lut(data, tyre.get("D" + axis.upper() + "_CURVE"))
            if curve and all(x >= 0 and y >= 0 for x, y in curve):
                model[axle + "_tyre_curve_" + axis] = curve
        camber_curve = lut(data, tyre.get("DCAMBER_LUT"))
        if camber_curve and all(value >= 0 for _, value in camber_curve):
            model[axle + "_tyre_camber_curve"] = camber_curve
        wear_curve = lut(data, tyre.get("WEAR_CURVE"))
        if wear_curve and wear_curve[-1][0] > 0 and all(km >= 0 and grip >= 0 for km, grip in wear_curve):
            model[axle + "_tyre_wear_curve"] = [(km, grip*.01) for km, grip in wear_curve]
        curve = lut(data, thermal.get("PERFORMANCE_CURVE"))
        if curve and all(y >= 0 for _, y in curve):
            model[axle + "_tyre_temp_curve"] = curve
        relax = scalar(tyre, "RELAXATION_LENGTH")
        if relax is not None and relax >= 0:
            model[axle + "_tyre_relaxation_m"] = relax
        falloff = scalar(tyre, "FALLOFF_LEVEL")
        if falloff is not None and 0 <= falloff <= 1:
            model[axle + "_tyre_falloff"] = falloff
        rr.append(scalar(tyre, "ROLLING_RESISTANCE_0"))
    if all(v is not None and v >= 0 for v in rr):
        front_share = model.get("front_weight_fraction", 0.5)
        model["rolling_resistance_coefficient"] = (
            rr[0] * front_share + rr[1] * (1 - front_share)
        ) / 1000


def mass_properties(model, car, suspension):
    """Combine declared masses about the total CG using the parallel-axis theorem."""
    basic = car.get("BASIC", {})
    mass = scalar(basic, "TOTALMASS")
    if not mass or mass <= 0:
        return
    driver = car.get("_EXTENSION_DRIVER", {})
    signed_driver_mass = scalar(driver, "MASS", 0.0)
    if driver.get("NEGATIVE_MASS") == "1" and signed_driver_mass < 0:
        mass -= signed_driver_mass
    model["mass_kg"] = mass
    box = vector(basic, "INERTIA")
    if box is not None and min(box) > 0:
        model["yaw_inertia_kgm2"] = mass * (box[0] ** 2 + box[2] ** 2) / 12
    length = model.get("wheelbase_m")
    fraction = model.get("front_weight_fraction")
    if not length or not fraction:
        return
    parts = []
    cg_height = []
    for axle in ("front", "rear"):
        section = suspension.get(axle.upper(), {})
        base_y, track = scalar(section, "BASEY"), scalar(section, "TRACK")
        radius = model.get(axle + "_wheel_radius_m")
        if base_y is None or not radius or not track:
            return
        cg_height.append(radius - base_y)
        z = length * ((1 if axle == "front" else 0) - fraction)
        hub = scalar(section, "HUB_MASS", 0)
        for side in (-1, 1):
            parts.append((hub, np.array([side * track / 2, base_y, z]), 0.0))
        if section.get("TYPE", "").upper() != "COSMIC":
            continue
        for key in section:
            if not key.startswith("BODY_") or not key.endswith("_MASS"):
                continue
            prefix = key[:-5]
            m = scalar(section, key)
            if not m or m <= 0:
                continue
            xyz = vector(section, prefix + "_CARPOS")
            if xyz is None:
                local = vector(section, prefix + "_POS")
                if local is None:
                    return
                xyz = local + [-track / 2, base_y, z]
            size = vector(section, prefix + "_INERTIA")
            iy = m * (size[0] ** 2 + size[2] ** 2) / 12 if size is not None else 0.0
            parts.append((m, xyz, iy))
            if section.get(prefix + "_MIRROR") == "1":
                parts.append((m, xyz * [-1, 1, 1], iy))
    origin_height = cg_height[0] * fraction + cg_height[1] * (1 - fraction)
    model["cg_height_m"] = max(0.0, origin_height)
    if not any(
        suspension.get(a, {}).get("TYPE", "").upper() == "COSMIC"
        for a in ("FRONT", "REAR")
    ):
        return
    main = mass - sum(m for m, _, _ in parts)
    if main <= 0 or any(m < 0 for m, _, _ in parts):
        return
    cg = sum((m * xyz for m, xyz, _ in parts), start=np.zeros(3)) / mass
    combined = fraction + cg[2] / length
    if 0 < combined < 1:
        model["cg_offset_left_m"], model["cg_offset_up_m"], model["cg_offset_forward_m"] = map(float, cg)
        model["front_weight_fraction"] = float(combined)
        model["cg_height_m"] = max(0.0, origin_height + float(cg[1]))
    if box is not None and min(box) > 0:
        iy = main * (box[0] ** 2 + box[2] ** 2) / 12 + main * (cg[0] ** 2 + cg[2] ** 2)
        for m, xyz, part_iy in parts:
            offset = xyz - cg
            iy += part_iy + m * (offset[0] ** 2 + offset[2] ** 2)
        model["yaw_inertia_kgm2"] = float(iy)


def map_value(data, spec, front_height, rear_height):
    """Bilinear interpolation of the front-column/rear-row ride-height map."""
    path = resolve_resource(data, spec)
    if not path:
        return None
    rows = []
    try:
        for text in path.read_text(encoding="utf-8-sig", errors="replace").splitlines():
            line = text.split(";")[0].split("//")[0].strip()
            if line:
                rows.append(list(map(float, line.replace(",", " ").split())))
    except ValueError:
        return None
    if (
        len(rows) < 2
        or not rows[0]
        or not all(math.isfinite(v) for row in rows for v in row)
    ):
        return None
    front_axis = rows[0]
    if any(a >= b for a, b in pairwise(front_axis)):
        return None
    heights = []
    for row in rows[1:]:
        if len(row) != len(front_axis) + 1 or (heights and row[0] <= heights[-1][0]):
            return None
        heights.append((row[0], sample(list(zip(front_axis, row[1:])), front_height)))
    return sample(heights, rear_height)


def mapped_wing_areas(spec, speed):
    cl, cd, balance, lift_curve, drag_curve, balance_curve = spec
    lift = cl * sample(lift_curve, speed, 1.)
    share = balance + sample(balance_curve, speed)
    return cd * sample(drag_curve, speed, 1.), lift * share, lift * (1-share)


def mapped_drag_point(model, data, mapping):
    """Read the map's fixed drag point in chassis coordinates and move it to the combined CG."""
    raw = mapping.get("DRAG_OFFSET", "")
    z_table = lut(data, mapping.get("DRAG_OFFSET_Z"))
    if not raw and not z_table:
        return (0., 0., 0.)
    try:
        left, up = map(float, (raw or "0,0").split(","))
    except ValueError:
        return (0., 0., 0.)
    if not math.isfinite(left) or not math.isfinite(up):
        return (0., 0., 0.)
    # A constant Z table declares one location for the entire operating range.
    forward = z_table[0][1] if z_table and all(y == z_table[0][1] for _, y in z_table) else 0.
    return (left - model.get("cg_offset_left_m", 0.), up - model.get("cg_offset_up_m", 0.),
            forward - model.get("cg_offset_forward_m", 0.))


def aero_data(model, data, aero, car, suspension):
    """Evaluate horizontal aero at static ride height and retain vertical-fin yaw curves."""
    length = model.get("wheelbase_m")
    if not length:
        return
    fraction = model.get("front_weight_fraction", 0.5)
    heights = []
    for axle in ("front", "rear"):
        s = suspension.get(axle.upper(), {})
        radius = model.get(axle + "_wheel_radius_m")
        base = scalar(s, "BASEY")
        pickup = scalar(car.get("RIDE", {}), "PICKUP_" + axle.upper() + "_HEIGHT")
        heights.append(
            max(0.0, radius - base + pickup)
            if None not in (radius, base, pickup)
            else None
        )
    fins = []
    for name, fin in aero.items():
        if not name.startswith("FIN_") or not name[4:].isdigit():
            continue
        area = scalar(fin, "CHORD", 0.0) * scalar(fin, "SPAN", 0.0)
        position = vector(fin, "POSITION")
        lift = lut(data, fin.get("LUT_AOA_CL"))
        drag = lut(data, fin.get("LUT_AOA_CD"))
        if area <= 0 or position is None or not (lift or drag):
            continue
        x = float(position[2]) - model.get("cg_offset_forward_m", 0.0)
        y = float(position[0]) - model.get("cg_offset_left_m", 0.0)
        h = float(position[1]) - model.get("cg_offset_up_m", 0.0)
        scale_l = area * scalar(fin, "CL_GAIN", 1.0)
        scale_d = area * scalar(fin, "CD_GAIN", 1.0)
        if None not in heights:
            share = fraction + x / length
            rh = max(0.0, share * heights[0] + (1 - share) * heights[1])
            scale_l *= sample(lut(data, fin.get("LUT_GH_CL")), rh, 1.0)
            scale_d *= sample(lut(data, fin.get("LUT_GH_CD")), rh, 1.0)
        incidence = scalar(fin, "ANGLE", 0.0)
        angles = sorted({angle for angle, _ in lift + drag})
        curve = [(angle - incidence, scale_l * sample(lift, angle), max(0.0, scale_d * sample(drag, angle)))
                 for angle in angles]
        fins.append(dict(forward_m=x, left_m=y, up_m=h, curve=curve))
    if fins:
        model["aero_fins"] = fins
    # Each wing contributes drag, downforce and its moment about the wheelbase.
    drag = front_lift = rear_lift = 0.0
    maps = []
    yaw_maps = []
    found = False
    for key, wing in aero.items():
        if not key.startswith("WING_") or not key[5:].isdigit():
            continue
        mapping = aero.get("MAP_" + key[5:], {})
        if mapping and None not in heights:
            cl = map_value(data, mapping.get("MAP_CL_RH"), *heights)
            cd = map_value(data, mapping.get("MAP_CD_RH"), *heights)
            balance = map_value(data, mapping.get("MAP_BALANCE_RH"), *heights)
            if None not in (cl, cd, balance):
                base_cl = cl * scalar(mapping, "CL_MULT", 1.0)
                base_cd = cd * scalar(mapping, "CD_MULT", 1.0)
                front = balance + scalar(mapping, "BALANCE_OFFSET", 0.0)
                speed_curves = [
                    lut(data, mapping.get("MAP_SPEED_" + name))
                    for name in ("CL", "CD", "BALANCE")
                ]
                maps.append((base_cl, base_cd, front, *speed_curves))
                yaw_curves = [lut(data, mapping.get("MAP_YAW_" + name)) for name in ("CL", "CD", "BALANCE")]
                angles = sorted({x for curve in yaw_curves for x, _ in curve}) or [0.]
                speeds = sorted({0.} | {x for curve in speed_curves for x, _ in curve if x >= 0})
                speed_table = [(speed, *mapped_wing_areas(maps[-1], speed)) for speed in speeds]
                yaw_maps.append(dict(speed=speed_table, drag_point_m=mapped_drag_point(model, data, mapping), yaw=[
                    (x, sample(yaw_curves[0], x, 1.), sample(yaw_curves[1], x, 1.), sample(yaw_curves[2], x))
                    for x in angles]))
                found = True
                continue
        area = scalar(wing, "CHORD", 0.0) * scalar(wing, "SPAN", 0.0)
        lift_points, drag_points = [
            lut(data, wing.get("LUT_AOA_" + name)) for name in ("CL", "CD")
        ]
        if area <= 0 or not (lift_points or drag_points):
            continue
        position = vector(wing, "POSITION")
        z = float(position[2]) if position is not None else 0.0
        front = fraction + z / length
        height = (
            None
            if None in heights
            else max(0.0, front * heights[0] + (1 - front) * heights[1])
        )
        angle = scalar(wing, "ANGLE", 0.0)
        cl = sample(lift_points, angle) * scalar(wing, "CL_GAIN", 1.0)
        cd = sample(drag_points, angle) * scalar(wing, "CD_GAIN", 1.0)
        if height is not None:
            cl *= sample(lut(data, wing.get("LUT_GH_CL")), height, 1.0)
            cd *= sample(lut(data, wing.get("LUT_GH_CD")), height, 1.0)
        drag += area * cd
        front_lift += area * cl * front
        rear_lift += area * cl * (1 - front)
        found = True
    if not found:
        return
    if yaw_maps:
        model["aero_yaw_maps"] = yaw_maps
    speeds = {0.0}
    for _cl, _cd, _front, *curves in maps:
        speeds.update(x for curve in curves for x, _ in curve if x >= 0)
    table = []
    for speed in sorted(speeds):
        d, f, r = drag, front_lift, rear_lift
        for mapped in maps:
            wing_drag, wing_front, wing_rear = mapped_wing_areas(mapped, speed)
            d += wing_drag
            f += wing_front
            r += wing_rear
        table.append((speed, max(0.0, d), f, r))
    model["drag_area_m2"], model["front_lift_area_m2"], model["rear_lift_area_m2"] = (
        table[0][1:]
    )
    if len(table) > 1:
        model["aero_speed_curve"] = table
