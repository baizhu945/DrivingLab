"""Bridge a local data/script.lua to one fixed-step player's physics and HUD."""
import math
from pathlib import Path

from lupa.lua54 import LuaError, LuaRuntime, lua_type

from driving_lab.ui.garage_setup import read_ini


def public_environment(state):
    x, z = state.wind_world_mps
    return dict(ambientTemperature=state.ambient_temperature_c, roadTemperature=state.road_temperature_c,
                roadGrip=state.track_grip, windVelocityKmh=dict(x=x*3.6, y=z*3.6),
                windDirectionDeg=math.degrees(math.atan2(x, -z)) % 360 if x or z else 0.,
                windVelocity=dict(x=x, y=0., z=z))


def public_wheels(state):
    """CSP's graphics/app wheel angles are degrees; physics-script angles are radians."""
    result = {}
    for i, steer in enumerate(state.wheel_steer_rad):
        sn, cs = math.sin(steer), math.cos(steer)
        fx, fy = state.wheel_longitudinal_force_n[i], state.wheel_lateral_force_n[i]
        result[i] = dict(tyreRadius=state.wheel_radius_m[i],
                         tyreLoadedRadius=state.wheel_loaded_radius_m[i],
                         slipAngle=math.degrees(state.wheel_slip_angle_rad[i]),
                         slipRatio=state.wheel_slip_ratio[i], ndSlip=state.wheel_normalized_slip[i],
                         tyreStaticPressure=state.wheel_static_pressure_psi[i],
                         tyrePressure=state.wheel_pressure_psi[i],
                         tyreCoreTemperature=state.wheel_temperature_c[i],
                         tyreInsideTemperature=state.wheel_inside_temperature_c[i],
                         tyreMiddleTemperature=state.wheel_middle_temperature_c[i],
                         tyreOutsideTemperature=state.wheel_outside_temperature_c[i],
                         tyreOptimumTemperature=state.wheel_optimal_temperature_c[i],
                         temperatureMultiplier=state.wheel_temperature_grip[i],
                         tyreVirtualKM=state.wheel_virtual_km[i], tyreWear=state.wheel_wear_fraction[i],
                         load=state.wheel_load_n[i], angularSpeed=state.wheel_angular_speed_rad_s[i],
                         camber=math.degrees(state.wheel_camber_rad[i]), toeIn=-math.degrees(steer),
                         fx=-(fx*cs+fy*sn), fy=fy*cs-fx*sn, mz=state.wheel_aligning_torque_nm[i],
                         surfaceGrip=state.surface_grip[i], suspensionTravel=0.,
                         surfaceSectionIndex=getattr(state, "wheel_surface_indices", (-1,)*4)[i])
        if getattr(state, "suspension_active", False):
            result[i]["suspensionTravel"] = getattr(state, "wheel_suspension_design_travel_m",
                                                   state.wheel_suspension_travel_m)[i]
            if hasattr(state, "wheel_hub_positions_m"):
                result[i]["position"] = dict(zip(("x", "y", "z"), state.wheel_hub_positions_m[i]))
                result[i]["contactPoint"] = dict(zip(("x", "y", "z"), state.wheel_contact_points_m[i]))
                result[i]["contactNormal"] = dict(zip(("x", "y", "z"), state.wheel_contact_normal[i]))
    return result


def shared_payload(value):
    """Keep sequential packets as arrays and preserve named or sparse table keys."""
    if lua_type(value) != "table":
        return value
    packet = dict(value.items())
    if packet and all(i in packet for i in range(1, len(packet) + 1)):
        return [packet[i] for i in range(1, len(packet) + 1)]
    return packet


def read_package(data_dir):
    """Provide Lua with text resources belonging to this car, without filesystem APIs."""
    sources, configs = {}, {}
    root = data_dir.resolve()
    total = 0
    for path in sorted(root.iterdir()):
        suffix = path.suffix.lower()
        if suffix not in (".ini", ".lua") or not path.is_file() or not path.resolve().is_relative_to(root):
            continue
        size = path.stat().st_size
        total += size
        if size > 4 * 1024**2 or total > 32 * 1024**2:
            raise ValueError("Car script package exceeds the text resource limit")
        if suffix == ".lua":
            sources[path.stem] = path.read_text(encoding="utf-8-sig", errors="replace")
        else:
            configs[path.name.lower()] = read_ini(path)
    return sources, configs


class CarScript:
    def __init__(self, data_dir, parameters):
        self.params = parameters
        sources, configs = read_package(data_dir)
        self.radii = (parameters.front_wheel_radius_m,)*2 + (parameters.rear_wheel_radius_m,)*2
        self.tracks = (parameters.front_track_m, parameters.rear_track_m)
        self.vm = LuaRuntime(register_eval=False, register_builtins=False,
                             max_memory=64 * 1024**2)
        try:
            self.advance = self.vm.execute(Path(__file__).with_suffix(".lua").read_text(),
                                           self.vm.table_from(sources),
                                           self.vm.table_from(configs, recursive=True))
        except LuaError as error:
            raise ValueError(f"Cannot initialize car physics script: {error}") from error
        self.message = None
        self.events = {}
        self.controller_inputs = {}
        self.wheel_torques = (0., 0., 0., 0.)
        self.engine_disconnected = False

    def update(self, state, command, dt, ground, in_pit, initializing=False):
        p = self.params
        steer = max(-p.steering_lock_deg, min(p.steering_lock_deg, command.get("steer_deg", 0.)))
        gas = command.get("throttle", 0.) if command.get("enabled", True) else 0.
        brake, gear = command.get("brake", 0.), command.get("gear", 1)
        sn, cs = math.sin(state.heading), math.cos(state.heading)
        def vec(x, y, z):
            return dict(x=x, y=y, z=z)
        car = dict(steer=-steer, gas=gas, brake=brake, gear=gear, ballast=getattr(state, "ballast_kg", 0.), brakeBias=p.brake_front_fraction,
                   isInPit=in_pit, speedKmh=state.speed_kmh, wheels=public_wheels(state),
                   extraA=bool(command.get("extra_a")), extraC=bool(command.get("extra_c")),
                   extraD=bool(command.get("extra_d")))
        position = (state.position_ac_world_x_m, state.position_ac_world_y_m, state.position_ac_world_z_m)
        axes = getattr(state, "chassis_axes", ((cs, 0, -sn), (0, 1, 0), (sn, 0, cs)))
        car.update(position=vec(*position), side=vec(*axes[0]), up=vec(*axes[1]), look=vec(*axes[2]))
        local_velocity = getattr(state, "chassis_local_velocity",
                                 (state.vy_mps - state.yaw_rate*p.cg_offset_forward_m, 0.,
                                  state.vx_mps + state.yaw_rate*p.cg_offset_left_m))
        angular_velocity = getattr(state, "chassis_angular_velocity", (0., state.yaw_rate, 0.))
        local_g = vec(state.acceleration_body_y_g, state.acceleration_body_z_g, state.acceleration_body_x_g)
        if hasattr(state, "chassis_velocity_world_mps"):
            car["velocity"] = vec(*state.chassis_velocity_world_mps)
        car.update(localVelocity=vec(*local_velocity), localAngularVelocity=vec(*angular_velocity),
                   acceleration=local_g)
        physics = dict(dt=dt, gas=gas, brake=brake, gear=gear, airDensity=state.air_density_kg_m3,
                       # The physics API reports velocity at the chassis origin.
                       localVelocity=vec(*local_velocity), localAngularVelocity=vec(*angular_velocity),
                       gForces=dict(local_g),
                       position=vec(*getattr(state, "chassis_world_m", position)),
                       side=vec(*axes[0]), up=vec(*axes[1]), look=vec(*axes[2]))
        wheels = {}
        for i, radius in enumerate(self.radii):
            front = i < 2
            lateral = self.tracks[i // 2] * (.5 if i % 2 == 0 else -.5) - p.cg_offset_left_m
            longitudinal = p.wheelbase_m * ((1 if front else 0) - p.front_weight_fraction)
            # The snapshot contains the contact forces and wheel axes from the same solver step.
            angle = state.wheel_steer_rad[i]
            sa, ca = math.sin(angle), math.cos(angle)
            spin = state.wheel_angular_speed_rad_s[i]
            fx = state.wheel_longitudinal_force_n[i]
            fy = state.wheel_lateral_force_n[i]
            wheel_look = vec(*(ca*f + sa*l for f, l in zip(axes[2], axes[0])))
            wheel_side = vec(*(ca*l - sa*f for l, f in zip(axes[0], axes[2])))
            wheels[i] = dict(angularSpeed=spin, tyreRadius=radius, load=state.wheel_load_n[i],
                             fx=-(fx * ca + fy * sa), fy=fy * ca - fx * sa,
                             slipAngle=state.wheel_slip_angle_rad[i], slipRatio=state.wheel_slip_ratio[i],
                             coreTemperature=state.wheel_temperature_c[i],
                             insideTemperature=state.wheel_inside_temperature_c[i],
                             middleTemperature=state.wheel_middle_temperature_c[i],
                             outsideTemperature=state.wheel_outside_temperature_c[i],
                             ndSlip=state.wheel_normalized_slip[i],
                             mz=state.wheel_aligning_torque_nm[i],
                             contactPoint=vec(state.x + sn*longitudinal + cs*lateral, state.wheel_contact_height_m[i],
                                              state.z + cs*longitudinal - sn*lateral),
                             contactNormal=vec(*state.wheel_contact_normal[i]), side=wheel_side, look=wheel_look)
        frame = dict(time=state.time_s, car=car, physics=physics, wheels=wheels, weather=public_environment(state))
        try:
            output = self.advance(self.vm.table_from(frame, recursive=True), initializing)
            msg = output.message
            self.message = (str(msg.title)[:160], str(msg.text)[:1024], msg.kind == "illegal") if msg else None
            self.events = {name: shared_payload(event.payload) for name, event in output.events.items()}
            self.controller_inputs = dict(output.controllerInputs.items())
            self.wheel_torques = tuple(output.torques[i] for i in range(4))
            self.engine_disconnected = bool(output.disconnected)
            if not (output.electric or output.disconnected):
                return {}
            torque = list(self.wheel_torques)
            if not output.disconnected:
                base = gas * gear * p.drive_force_n
                for i, radius in enumerate(self.radii):
                    share = p.drive_front_fraction if i < 2 else 1 - p.drive_front_fraction
                    torque[i] += .5 * base * share * radius
            return dict(wheel_torques=tuple(torque), wheel_radii=self.radii, wheel_tracks=self.tracks)
        except (LuaError, UnicodeError) as error:
            raise ValueError(f"Car physics script: {str(error).splitlines()[0]}") from error
