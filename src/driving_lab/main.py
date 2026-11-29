#!/usr/bin/env python3
"""Driving Lab: fixed-step driving with local assets and optional input replay."""

import argparse
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

from driving_lab.physics.ac_parameters import graphics_mount, road_rotation
from driving_lab.content.content_library import ContentLibrary
from driving_lab.physics.driveline import Driveline
from driving_lab.inputs.controls import CSVDriver, ExternalDriver, PythonDriver
from driving_lab.content.kn5 import load_kn5
from driving_lab.tracks.lap_timing import DeclaredPenalties, LapTiming
from driving_lab.plugins.session_apps import SessionApps
from driving_lab.session_conditions import Conditions, EnvironmentSettings, matched_race, number, selected_skin
from driving_lab.tracks.track_rules import TrackRules
from driving_lab.tracks.track import Track
from driving_lab.physics.vehicle import GRAVITY, Parameters, Vehicle
from driving_lab.physics.vehicle_collision import CollisionBody


def body_rotation(heading, pitch, roll):
    """World-space columns for chassis left, up and forward. Nose-up and left-up are positive."""
    sh, ch = math.sin(heading), math.cos(heading)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sr, cr = math.sin(roll), math.cos(roll)
    return np.array(((ch*cr-sh*sp*sr, -ch*sr-sh*sp*cr, sh*cp),
                     (cp*sr, cp*cr, sp),
                     (-sh*cr-ch*sp*sr, sh*sr-ch*sp*cr, ch*cp)))


class Simulation:
    def __init__(self, args):
        self.args = args
        self.dt = 1 / args.hz
        spawn = None if args.spawn in ("track", "recorded") else args.spawn
        self.root = ContentLibrary(getattr(args, "library_root", None)).root
        self.track = Track(args.track_dir, geometry=not args.headless, spawn=spawn, library_root=self.root)
        car_dir = args.mesh.parent if args.mesh else None
        race = matched_race(self.root, car_dir, args.track_dir)
        self.skin_dir = selected_skin(car_dir, race)
        self.car_mesh, self.car_nodes, self.car_node_parts = [], {}, {}
        if args.mesh and not args.headless:
            base_textures = car_dir / "texture"
            layers = [base_textures, self.skin_dir]
            if args.textures and args.textures != base_textures:
                layers.append(args.textures)
            self.car_mesh, self.car_nodes, _ = load_kn5(
                args.mesh, textured=True, texture_dir=layers, animate=True, node_parts=self.car_node_parts)
            if not self.car_mesh:
                raise ValueError(f"车辆模型中没有可绘制的静态网格：{args.mesh.name}")
        from driving_lab.ui.garage_setup import read_ini, vehicle_configuration
        model = vehicle_configuration(car_dir, args.vehicle_config)
        self.ballast_kg = number(race.get("CAR_0", {}), "BALLAST", 0., math.inf) or 0.
        if self.ballast_kg:
            # A session mass penalty has no declared mounting point. Place it at
            # the combined CG, preserving the authored balance and yaw inertia.
            model["mass_kg"] = model.get("mass_kg", Parameters.mass_kg) + self.ballast_kg
        self.vehicle = Vehicle(config=model, dt=self.dt)
        p = self.vehicle.parameters
        self.chassis_cg = np.array((p.cg_offset_left_m, p.cg_offset_up_m, p.cg_offset_forward_m))
        basic = read_ini(car_dir / "data/car.ini").get("BASIC", {}) if car_dir else {}
        self.graphics_offset = graphics_mount(basic)[:3, 3]
        self.collision_body = (CollisionBody.from_car(car_dir, self.vehicle.parameters)
                               if self.track.obstacles or (self.vehicle.suspension and self.track.surface) else None)
        self.driveline = Driveline.from_car(car_dir, self.vehicle.parameters)
        self.script_dir = None
        if car_dir and not getattr(args, "no_car_script", False) and (car_dir / "data/script.lua").is_file():
            self.script_dir = car_dir / "data"
        self.steer_lock_deg = self.vehicle.steer_lock
        self.csv = CSVDriver(args.csv) if args.csv else None
        self.use_scripted_input = bool(self.csv or args.controller or args.external)
        self.conditions = Conditions.for_session(
            self.root, car_dir, args.track_dir, getattr(args, "conditions", None), race,
            environment=getattr(args, "environment", None),
        )
        self.conditions.apply(self.vehicle)
        self.car_dir = car_dir
        if args.mesh:
            car_key = args.mesh.name if car_dir == self.root / "cars" else car_dir.name
        else:
            car_key = ""
        self.car_id = getattr(args, "car_key", car_key)
        self.car_name = getattr(args, "car_label", self.car_id or "Demo car")
        self.track_id = getattr(args, "track_key", args.track_dir.name if args.track_dir else "")
        self.driver = self.apps = self.timing = None
        self.reset()

    def _spawn_frame(self, x, z, heading, offset):
        # On a bank or grade, the height of the reference point changes its plan offset.
        target = np.array((x, z))
        cg = target
        for _ in range(3):
            pose = SimpleNamespace(x=cg[0], z=cg[1], heading=heading)
            gradient = self.track.wheel_contacts(pose, self.vehicle.parameters)[1]
            rotation = road_rotation(heading, gradient)
            new_cg = target - (rotation @ offset)[[0, 2]]
            if np.max(np.abs(new_cg - cg)) < 1e-7:
                break
            cg = new_cg
        return new_cg, rotation

    def chassis_at_recorded(self, x, z, heading):
        """Convert a recorded AC model origin to the chassis position of a grid marker."""
        _, rotation = self._spawn_frame(x, z, heading, self.graphics_offset - self.chassis_cg)
        offset = rotation @ self.graphics_offset
        return x - offset[0], z - offset[2]

    def reset(self):
        self.close()
        if self.args.controller:
            self.driver = PythonDriver(self.args.controller)
        elif self.args.external:
            self.driver = ExternalDriver(self.args.external)
        self.tick = 0
        self.finished = False
        self.track.segment = None
        x, z, heading = self.track.start
        if self.args.spawn == "recorded":
            if not self.csv or not self.csv.has_ref:
                raise ValueError("Recorded spawn requires CSV world coordinates")
            x, z = self.csv.rows[0][4:6]
        if self.args.heading is not None:
            heading = math.radians(self.args.heading)
        offset = self.graphics_offset if self.args.spawn == "recorded" else np.zeros(3)
        cg, _ = self._spawn_frame(x, z, heading, offset - self.chassis_cg)
        self.state = SimpleNamespace(**self.vehicle.reset(*cg, heading))
        self.state.collision_speed_mps = 0.
        if self.driveline:
            self.driveline.reset()
        self.state.lap = 0
        self.car_script = self.script_error = None
        self.observe()
        if self.script_dir is not None:
            from driving_lab.plugins.car_script import CarScript
            try:
                self.car_script = CarScript(self.script_dir, self.vehicle.parameters)
                self.script_update({}, initializing=True)
            except (OSError, ValueError) as error:
                self.disable_car_script(error)
        rule_file = self.args.track_dir / "data/penalties.ini" if self.args.track_dir else None
        if rule_file and rule_file.is_file():
            rules = DeclaredPenalties(rule_file, self.track)
        else:
            rules = TrackRules(self.args.track_dir, self.car_dir, self.car_id or "default",
                               self.track_id or "default", self.vehicle.parameters)
        self.timing = LapTiming(self.track, rules, self.root, self.car_id, self.track_id)
        rules.update(self.state, 0., self.track.height_at(x, z))
        self.apps = SessionApps(self.root, self.car_dir, self.car_name, self.state)
        duration = self.csv.duration if self.csv else math.inf
        if self.args.seconds is not None:
            duration = min(duration, self.args.seconds)
        self.limit = math.ceil(duration / self.dt) if math.isfinite(duration) else math.inf

    def disable_car_script(self, error):
        self.car_script = None
        self.script_error = str(error)
        print(f"driving-lab: {error} (using standard vehicle model)", file=sys.stderr)

    def script_update(self, command, initializing=False):
        if self.car_script is None:
            return {}
        state = self.state
        pit = self.track.starts.get("pits")
        in_pit = bool(pit and math.hypot(state.x - pit[0], state.z - pit[1]) <= 3)
        try:
            return self.car_script.update(state, command, self.dt, self.track.height_at(state.x, state.z),
                                          in_pit, initializing)
        except ValueError as error:
            self.disable_car_script(error)
            return {}

    def observe(self, previous=None):
        s = self.state
        s.ballast_kg = self.ballast_kg
        progress = self.track.progress(s.x, s.z)
        (grip, gradient, heights, normals, s.wheel_surface_sounds, s.wheel_surface_keys,
         s.wheel_surface_indices) = self.track.wheel_contacts(s, self.vehicle.parameters, with_sound=True,
                                                             with_materials=True)
        self.vehicle.surface_grip = s.surface_grip = grip
        self.vehicle.road_gradient = s.road_gradient = gradient
        self.vehicle.surface_normals = normals
        s.wheel_contact_height_m, s.wheel_contact_normal = heights, normals
        p = self.vehicle.parameters
        if self.vehicle.suspension is not None and not self.vehicle.suspension.ready:
            vars(s).update(self.vehicle.set_road_heights(heights))
        if getattr(s, "suspension_active", False):
            rotation = body_rotation(s.heading, s.body_pitch_rad, s.body_roll_rad)
            height = s.body_height_m
            sn, cs = math.sin(s.heading), math.cos(s.heading)
            velocity = (sn*s.vx_mps + cs*s.vy_mps, s.body_vertical_velocity_mps,
                        cs*s.vx_mps - sn*s.vy_mps)
            # Angular velocity at the chassis in local left/up/forward axes.
            sr, cr = math.sin(s.body_roll_rad), math.cos(s.body_roll_rad)
            omega = s.yaw_rate * rotation[1] + np.array(
                (-cr*s.body_pitch_rate_rad_s, sr*s.body_pitch_rate_rad_s, s.body_roll_rate_rad_s))
            s.chassis_angular_velocity = tuple(map(float, omega))
            world_velocity = np.asarray(velocity) - rotation @ np.cross(omega, self.chassis_cg)
            s.chassis_velocity_world_mps = tuple(map(float, world_velocity))
            s.chassis_local_velocity = tuple(map(float, rotation.T @ world_velocity))
            if previous is not None and getattr(previous, "suspension_active", False):
                # AC's accelerometer is at the physics chassis origin, in chassis
                # axes. Include the angular acceleration of that offset point.
                local_g = rotation.T @ (world_velocity - previous.chassis_velocity_world_mps) / (self.dt * GRAVITY)
                s.acceleration_body_y_g, s.acceleration_body_z_g, s.acceleration_body_x_g = map(float, local_g)
            points = []
            for i in range(4):
                front = i < 2
                forward = p.wheelbase_m * (int(front) - p.front_weight_fraction)
                half_track = .5 * (p.front_track_m if front else p.rear_track_m)
                left = (half_track if i % 2 == 0 else -half_track) - p.cg_offset_left_m
                points.append((s.x + sn*forward + cs*left, heights[i], s.z + cs*forward - sn*left))
            s.wheel_contact_points_m = tuple(points)
            s.wheel_hub_positions_m = tuple((x, y, z) for (x, _, z), y in zip(points, s.wheel_hub_height_m))
        else:
            rotation = road_rotation(s.heading, gradient)
            height = self.track.height_at(s.x, s.z) + p.cg_height_m / rotation[1, 1]
        chassis = np.array((s.x, height, s.z)) - rotation @ self.chassis_cg
        s.chassis_world_m = tuple(map(float, chassis))
        s.chassis_axes = tuple(tuple(map(float, axis)) for axis in rotation.T)
        # CSP car.position is the origin of the visual model. The physics transform,
        # grid marker and body-local suspension geometry refer to the main chassis.
        s.position_ac_world_x_m, s.position_ac_world_y_m, s.position_ac_world_z_m = map(
            float, chassis + rotation @ self.graphics_offset)
        lookahead = max(4., min(12., 4. + .18*s.speed_kmh))
        target = (progress * self.track.length + lookahead) % self.track.length
        j = min(len(self.track.center)-1, int(np.searchsorted(self.track._cum, target, side='right'))-1)
        point = self.track._line[j] + self.track._unit[j] * (target-self.track._cum[j])
        dx, dz = point[0]-s.x, point[1]-s.z
        s.progress = progress
        self.observation = dict(vars(s), dt=self.dt, steer_lock_deg=self.steer_lock_deg,
                                wheelbase_m=self.vehicle.parameters.wheelbase_m,
                                steering_ratio=self.vehicle.parameters.steering_ratio,
                                target_bearing_left_rad=(math.atan2(dx, dz)-s.heading+math.pi) % (2*math.pi)-math.pi,
                                target_distance_m=math.hypot(dx, dz))
        if self.car_script:
            self.observation["script_events"] = self.car_script.events
            self.observation["electric_wheel_torques_nm"] = self.car_script.wheel_torques

    def control_at_time(self):
        if self.csv:
            t = (self.tick+1) * self.dt
            _, angle, gas, brake, *_ = self.csv.sample(t)
            return dict(steer_deg=angle, throttle=gas/100, brake=brake/100, gear=1,
                        enabled=True, **self.csv.switches_at(t))
        return self.driver.control(self.tick*self.dt, self.observation.copy())

    def _ground_contact(self, car):
        vertical = car.suspension
        rotation = body_rotation(car.heading, vertical.pitch_rad, vertical.roll_rad)
        return self.collision_body.underbody.resolve(self.track.surface, car, rotation, sum(vertical.road)*.25)

    def step(self, command):
        if self.finished:
            return self.observation
        action = {k:command[k] for k in ("steer_deg", "throttle", "brake")}
        action.update(gear=command.get("gear",1), enabled=command.get("enabled",True))
        last = self.state
        forces = self.script_update(command)
        use_engine = self.driveline is not None and not (forces and self.car_script.engine_disconnected)
        if use_engine:
            torques = self.driveline.drive(command, last, self.dt)
            if forces:
                torques = tuple(a+b for a,b in zip(torques, self.car_script.wheel_torques))
            forces = dict(wheel_torques=torques)
        if self.vehicle.suspension is not None:
            # Sample the destination of this fixed tick. Feeding the last frame's
            # ground here would delay the axle response by a full physics tick.
            sn, cs = math.sin(last.heading), math.cos(last.heading)
            next_pose = SimpleNamespace(x=last.x + self.dt*(sn*last.vx_mps + cs*last.vy_mps),
                                        z=last.z + self.dt*(cs*last.vx_mps - sn*last.vy_mps),
                                        heading=last.heading + self.dt*last.yaw_rate)
            next_heights = self.track.wheel_contacts(next_pose, self.vehicle.parameters)[2]
            self.vehicle.set_road_heights(next_heights)
        floor_contact = (self._ground_contact if self.vehicle.suspension and self.track.surface
                         and self.collision_body is not None and len(self.collision_body.underbody.faces) else None)
        snapshot = self.vehicle.step(**action, **forces, floor_contact=floor_contact)
        impact = None
        if self.collision_body is not None and self.track.obstacles:
            impact = self.collision_body.resolve(
                self.vehicle, last, self.track.obstacles,
                self.track.height_at(last.x, last.z), self.dt)
            if impact is not None:
                # Report the contact impulse to the accelerometer over this tick.
                # Tire load transfer on the next step uses the actual contact patch forces.
                free = snapshot
                snapshot = self.vehicle.snapshot()
                angle = free["heading"] - snapshot["heading"]
                sn, cs = math.sin(angle), math.cos(angle)
                free_forward = free["vx_mps"]*cs - free["vy_mps"]*sn
                free_left = free["vx_mps"]*sn + free["vy_mps"]*cs
                snapshot["acceleration_body_x_g"] += (snapshot["vx_mps"]-free_forward) / (self.dt*GRAVITY)
                snapshot["acceleration_body_y_g"] += (snapshot["vy_mps"]-free_left) / (self.dt*GRAVITY)
        ground_impact = self.vehicle.ground_hit
        if ground_impact is not None:
            impact = max(impact or 0., ground_impact)
        s = self.state = SimpleNamespace(**snapshot)
        s.collision_speed_mps = impact if impact is not None else 0.
        s.track_contact = impact is not None
        s.underbody_contact = ground_impact is not None
        s.underbody_impact_speed_mps = ground_impact or 0.
        if use_engine:
            s.engine_rpm = self.driveline.rpm
            s.transmission_gear = self.driveline.gear
        self.tick += 1
        s.lap = self.timing.completed
        self.observe(last)
        self.timing.advance(last, s, self.dt)
        s.lap = self.timing.completed
        s.penalty_s = self.timing.rules.penalty_s
        self.observation.update(lap=s.lap, penalty_s=s.penalty_s, last_lap=self.timing.last)
        self.apps.update(s, self.dt, self.car_script.events if self.car_script else {},
                         self.track.height_at(s.x, s.z))
        self.finished = self.tick >= self.limit
        return self.observation

    def close(self):
        if self.apps is not None:
            self.apps.close()
            self.apps = None
        if self.timing is not None:
            self.timing.close()
            self.timing = None
        if self.driver and hasattr(self.driver,'close'):
            self.driver.close()
        self.driver = None


def start_simulation(args):
    direct_input = args.csv or args.controller or args.external
    direct_assets = args.mesh or args.track_dir or args.textures or args.vehicle_config
    if args.headless or direct_assets or direct_input or args.ui_frames is not None or args.screenshot:
        return Simulation(args)

    from driving_lab.ui.launcher import choose_content

    explicit_environment = getattr(args, "environment", None)

    def start(car, track, spawn=None, config=None, environment=None):
        options = argparse.Namespace(**vars(args))
        options.mesh = car.mesh
        options.textures = car.textures
        options.vehicle_config = config if config is not None else car.vehicle_config
        options.spawn = spawn or args.spawn
        options.car_key, options.car_label = car.key, car.label
        options.track_key = track.key
        options.track_dir = track.track_dir
        options.environment = explicit_environment or environment
        options.window_title = f"Driving Lab — {car.label} · {track.label}"
        return Simulation(options)

    preferred = {"spawn": args.spawn} if args.spawn in ("grid", "pits", "hotlap") else {}
    for key in ("volume", "shadows", "render_scale"):
        value = getattr(args, key, None)
        if value is not None:
            preferred[key] = value
    return choose_content(ContentLibrary(), start, preferred, session_start=start, controls_path=args.controls,
                          environment_locked=bool(getattr(args, "conditions", None) or explicit_environment))


def parse_environment(parser, args):
    values = {k: getattr(args, k) for k in ("ambient_c", "road_c", "wind_speed_kmh", "wind_direction_deg")
              if getattr(args, k) is not None}
    if args.weather is None and not values:
        return None
    if args.conditions is not None:
        parser.error("--conditions cannot be combined with weather options")
    mode = args.weather or "custom"
    if mode != "custom" and values:
        parser.error("Temperature and wind options require custom weather")
    try:
        return EnvironmentSettings(mode=mode, **values)
    except ValueError as error:
        parser.error(str(error))


def main():
    from driving_lab.ui.native_ui import add_ui_args, list_devices, run_ui

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--track-dir', type=Path, help='external track directory containing a model and AI line')
    parser.add_argument('--mesh', type=Path, help='external static KN5 car model')
    parser.add_argument('--textures', type=Path, help='local texture overrides')
    parser.add_argument('--vehicle-config', type=Path, help='optional local vehicle parameter JSON')
    weather = parser.add_argument_group('driving conditions')
    weather.add_argument('--conditions', type=Path, help='measured session conditions JSON')
    weather.add_argument('--weather', choices=('import', 'ideal', 'custom'),
                         help='match the AC session, choose 26 °C and calm, or specify the conditions')
    weather.add_argument('--ambient-temperature', dest='ambient_c', type=float, metavar='CELSIUS')
    weather.add_argument('--road-temperature', dest='road_c', type=float, metavar='CELSIUS', help='default: estimate from air temperature')
    weather.add_argument('--wind-speed', dest='wind_speed_kmh', type=float, metavar='KM/H')
    weather.add_argument('--wind-direction', dest='wind_direction_deg', type=float, metavar='DEGREES',
                         help='AC convention: 0° toward −Z, 90° toward +X')
    parser.add_argument('--no-car-script', action='store_true', help='use the standard drivetrain with this car')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--list-devices', action='store_true')
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--csv',type=Path)
    group.add_argument('--controller',type=Path)
    group.add_argument('--external',metavar='COMMAND')
    parser.add_argument('--spawn',choices=('track','grid','pits','hotlap','recorded'),default='track')
    parser.add_argument('--heading',type=float,help='initial heading in degrees from +Z towards +X')
    parser.add_argument('--seconds',type=float)
    parser.add_argument('--hz',type=int,default=120)
    add_ui_args(parser)
    args=parser.parse_args()
    args.environment = parse_environment(parser, args)
    if args.list_devices:
        list_devices()
        return
    if not 50<=args.hz<=1000 or (args.seconds is not None and not (math.isfinite(args.seconds) and args.seconds>0)):
        parser.error('Expected 50..1000 Hz and a positive finite duration')
    if args.heading is not None and not math.isfinite(args.heading):
        parser.error('Heading must be finite')
    if args.headless and not (args.csv or ((args.controller or args.external) and args.seconds)):
        parser.error('Specify --csv or a controller with --seconds for a headless run')
    sim = start_simulation(args)
    if sim is None:
        return
    try:
        if args.headless:
            while not sim.finished:
                sim.step(sim.control_at_time())
        else:
            run_ui(sim, sim.args)
    finally:
        sim.close()
        sim.vehicle.close()
