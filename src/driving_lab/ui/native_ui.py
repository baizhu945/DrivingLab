"""SDL2 driving window and shared input and simulation loop."""

import ctypes as C
import os
import struct
import sys
import time

from driving_lab.platform_paths import library_root
from driving_lab import APP_ICON
from driving_lab.inputs.native_controls import SDL, Calibration, Devices, Inputs, BUTTON_EVENTS, DRIVE_ACTIONS, list_devices

__all__ = ["add_ui_args", "list_devices", "run_ui"]

CAMERAS = ("chase", "cockpit", "nose", "map")
SDL_WINDOW_OPENGL = 0x2
SDL_WINDOW_VULKAN = 0x10000000
SDL_WINDOW_RESIZABLE = 0x20
SDL_WINDOW_FULLSCREEN_DESKTOP = 0x1001


def add_ui_args(parser):
    ui = parser.add_argument_group("native driving window")
    ui.add_argument("--renderer", choices=("vulkan", "opengl"),
                    help="driving renderer (default Vulkan 1.3, OpenGL compatibility mode)")
    ui.add_argument("--windowed", action="store_true", help="drive in a resizable window instead of fullscreen")
    ui.add_argument("--size", metavar="WIDTHxHEIGHT", help="set windowed driving dimensions (default 1100x720)")
    ui.add_argument("--camera", choices=CAMERAS, help="initial view (defaults to linked AC camera or chase)")
    ui.add_argument("--render-scale", type=int, choices=(100, 75, 50), help="3D resolution in percent per axis")
    ui.add_argument("--shadows", choices=("high", "low", "off"), help="dynamic shadow quality")
    ui.add_argument("--fps", default=60, type=int, help="render frame rate cap")
    ui.add_argument("--volume", type=int, choices=range(101), metavar="0..100",
                    help="car audio volume in percent (0 mutes)")
    ui.add_argument(
        "--controls",
        default=str(library_root() / "controls.json"),
        help="axis/button profile; F2 writes completed calibration here",
    )
    ui.add_argument(
        "--axis",
        action="append",
        default=[],
        metavar="ROLE=DEVICE:AXIS:LOW:HIGH[:DEADZONE[:CENTER[:REFERENCE_DEG]]]",
        help="steering samples are right/left at REFERENCE_DEG from center, or full travel if omitted; pedals are released/pressed",
    )
    ui.add_argument(
        "--button",
        action="append",
        default=[],
        metavar="ROLE=DEVICE:BUTTON",
        help="bind a physical control, e.g. shift_up=0:5 or camera=0:hat0.1 (SDL hat mask)",
    )
    ui.add_argument(
        "--ui-frames", type=int, help="exit after rendering this many frames"
    )
    ui.add_argument("--screenshot", metavar="PNG", help="save the final rendered frame")


def set_window_icon(sdl, window):
    from PIL import Image

    with Image.open(APP_ICON) as image:
        icon = image.convert("RGBA").resize((128, 128), Image.Resampling.LANCZOS)
    rgba = C.create_string_buffer(icon.tobytes())
    masks = [0xff << (8 * n) for n in range(4)]
    if sys.byteorder == "big":
        masks.reverse()
    surface = sdl.CreateRGBSurfaceFrom(rgba, icon.width, icon.height, 32, icon.width * 4, *masks)
    if surface:
        try:
            sdl.SetWindowIcon(window, surface)
        finally:
            sdl.FreeSurface(surface)


class FrameSteps:
    """Schedule fixed simulation ticks without letting catch-up starve SDL events."""

    def __init__(self, dt, fps):
        self.dt = dt
        self.frame_period = 1 / fps
        self.pending = 0.

    def due(self, elapsed):
        self.pending = min(.25, self.pending + elapsed)
        budget = min(1/30, max(self.frame_period, .5*elapsed))
        deadline = time.monotonic() + budget
        while self.pending >= self.dt:
            self.pending -= self.dt
            yield
            if time.monotonic() >= deadline:
                break


def driving_context(sdl, title, width, height, mode):
    """Keep a compatibility context for the fixed-function mesh and HUD paths."""
    sdl.GL_SetAttribute(5, 1)  # double buffer
    sdl.GL_SetAttribute(6, 24)  # depth bits
    for major, minor in ((3, 0), (2, 1)):
        sdl.GL_SetAttribute(17, major)
        sdl.GL_SetAttribute(18, minor)
        window = sdl.CreateWindow(title, 0x2FFF0000, 0x2FFF0000, width, height, SDL_WINDOW_OPENGL | mode)
        if window:
            context = sdl.GL_CreateContext(window)
            if context:
                return window, context
            error = sdl.error()
            sdl.DestroyWindow(window)
        else:
            error = sdl.error()
    raise RuntimeError("OpenGL driving window: " + error)


def run_ui(sim, args):
    from driving_lab.audio.driving_audio import DrivingAudio
    from driving_lab.ui.launcher import read_selection, selection_volume, selection_graphics
    from driving_lab.session_conditions import saved_camera

    initial_camera = args.camera or saved_camera(sim.root)

    try:
        size = "1100x720" if args.size is None else args.size
        width, height = map(int, size.lower().split("x"))
    except ValueError as error:
        raise ValueError("--size must be WIDTHxHEIGHT") from error
    if not (320 <= width <= 7680 and 240 <= height <= 4320):
        raise ValueError("--size must be between 320x240 and 7680x4320")
    if not 1 <= args.fps <= 360 or (args.ui_frames is not None and args.ui_frames < 1):
        raise ValueError("--fps must be 1..360 and --ui-frames positive")
    renderer = getattr(args, "renderer", None) or os.environ.get("DRIVING_LAB_RENDERER", "vulkan")
    if renderer == "vulkan":
        from driving_lab.graphics.vulkan_view import VulkanView as View
    elif renderer == "opengl":
        from driving_lab.graphics.native_view import View
    else:
        raise ValueError("Expected opengl or vulkan for DRIVING_LAB_RENDERER")
    if renderer == "opengl" and os.environ.get("DRIVING_LAB_GL"):
        os.environ.setdefault("SDL_OPENGL_LIBRARY", os.environ["DRIVING_LAB_GL"])
    s = SDL(True)
    window = context = devices = view = audio = None
    try:
        mode = SDL_WINDOW_RESIZABLE if args.windowed or args.size is not None else SDL_WINDOW_FULLSCREEN_DESKTOP
        title = getattr(args, "window_title", "Driving Lab").encode("utf-8")
        if renderer == "vulkan":
            window = s.CreateWindow(title, 0x2FFF0000, 0x2FFF0000, width, height, SDL_WINDOW_VULKAN | mode)
            if not window:
                raise RuntimeError("Vulkan driving window: " + s.error())
        else:
            window, context = driving_context(s, title, width, height, mode)
            s.GL_SetSwapInterval(0)
        set_window_icon(s, window)
        devices = Devices(s)
        inputs = Inputs(devices, args)
        if sim.driveline:
            inputs.max_forward_gears = len(sim.driveline.ratios)
        saved = read_selection(sim.root / "selection.json")
        saved_shadows, saved_scale = selection_graphics(saved)
        sim.args.shadows = getattr(args, "shadows", None) or saved_shadows
        sim.args.render_scale = getattr(args, "render_scale", None) or saved_scale
        view = View(s, window, sim)
        volume = args.volume if args.volume is not None else selection_volume(saved)
        audio = DrivingAudio(sim, s, volume, initial_camera)
        view.ac_pause_menu = bool(inputs.defaults)
        view.key_labels = {role: " / ".join(keys) or "—" for role, keys in inputs.key_names.items()}
        event = C.create_string_buffer(64)
        frames = 0
        steps = FrameSteps(sim.dt, args.fps)
        previous = time.monotonic()
        paused = show_help = quit_request = False
        calibration = None
        camera_index = CAMERAS.index(initial_camera)
        cmd = {}
        editing = False
        def activate(action):
            nonlocal camera_index, paused, show_help
            if calibration or editing:
                return
            if action == "apps":
                view.apps_panel.toggle()
            elif action == "camera":
                camera_index += 1
            elif action == "help":
                show_help = not show_help
            elif action == "pause":
                paused = not paused
            elif action == "reset":
                sim.reset()
                audio.reset(sim, CAMERAS[camera_index % len(CAMERAS)])
                inputs.reset()
                steps.pending = 0.
            elif action in DRIVE_ACTIONS and not sim.use_scripted_input and not paused:
                inputs.action(action)

        while True:
            start = time.monotonic()
            elapsed = min(0.25, start - previous)
            previous = start
            while s.PollEvent(event):
                (kind,) = struct.unpack_from("=I", event.raw)
                panel = view.apps_panel
                if panel.visible:
                    win_w, win_h = C.c_int(), C.c_int()
                    s.GetWindowSize(window, C.byref(win_w), C.byref(win_h))
                    consumed = panel.event(kind, event.raw, (win_w.value, win_h.value), view.size)
                    if editing != panel.editing:
                        editing = panel.editing
                        (s.StartTextInput if editing else s.StopTextInput)()
                    if consumed:
                        continue
                if kind == 0x100 or (kind == 0x200 and event[12] == bytes([14])):
                    quit_request = True
                elif kind in (0x605, 0x606, 0x653, 0x654):
                    devices.refresh()
                elif kind == 0x300 and event[13] == b"\x00":
                    (key,) = struct.unpack_from("=i", event.raw, 16)
                    modifiers, = struct.unpack_from("=H", event.raw, 24)
                    action = inputs.key_action(key, modifiers)
                    if key == 41:
                        if calibration:
                            calibration = None
                        elif show_help:
                            show_help = False
                        elif view.ac_pause_menu:
                            paused = not paused
                        else:
                            quit_request = True
                    elif paused and view.ac_pause_menu and key in (40, 88):
                        quit_request = True
                    elif key == 59 and not sim.use_scripted_input:
                        calibration = None if calibration else Calibration(inputs)
                    elif calibration:
                        if key in (40, 88) and calibration.capture():
                            calibration = None
                    else:
                        activate(action)
                elif kind in BUTTON_EVENTS:
                    for action in inputs.button_event(kind, event.raw):
                        activate(action)
            s.JoystickUpdate()
            for action in inputs.poll_button_presses():
                activate(action)
            camera = CAMERAS[camera_index % len(CAMERAS)]
            audio.presentation(camera, bool(paused or calibration or editing or quit_request))
            keys = C.cast(s.GetKeyboardState(None), C.POINTER(C.c_uint8))
            if not (paused or calibration or quit_request or editing):
                for _ in steps.due(elapsed):
                    if sim.finished:
                        break
                    cmd = (
                        sim.control_at_time()
                        if sim.use_scripted_input
                        else inputs.command(keys, sim.dt, sim.steer_lock_deg)
                    )
                    sim.step(cmd)
                    audio.tick(sim, cmd, camera)
            else:
                steps.pending = 0.
            view.audio_notice = audio.notice
            view.render(camera, cmd, paused, calibration, show_help, elapsed)
            frames += 1
            done = (
                quit_request
                or sim.finished
                or (args.ui_frames and frames >= args.ui_frames)
            )
            if done and args.screenshot:
                view.screenshot(args.screenshot)
            view.present()
            if done:
                return
            time.sleep(max(0.0, 1 / args.fps - (time.monotonic() - start)))
    finally:
        if audio:
            audio.close()
        if view:
            view.close()
        if devices:
            devices.close()
        if context:
            s.GL_DeleteContext(context)
        if window:
            s.DestroyWindow(window)
        s.Quit()
