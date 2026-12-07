"""Model-specific trim and deterministic, state-driven instrument feedback.

Animation is visual only, except the existing physical spin-coater motor. In
particular we never teleport held samples or rotate centrifuge collision wells.
All animation clocks use simulation time, including resets and video capture.
"""

import math
from dataclasses import dataclass, field

import numpy as np
import sapien
from PIL import Image, ImageDraw, ImageFont

from ....asset_runtime.primitives import DARK, STEEL, actor, box, cylinder, material, ring
from ....config import asset_root
from .state import DisplayState, feedback_state

REFERENCES = {
    "mix_transfer": (
        "Vortex-Genie 2",
        "https://www.scientificindustries.com/products/vortex-genie-2",
    ),
    "thermal_cycler": (
        "Bio-Rad C1000",
        "https://www.bio-rad.com/webroot/web/pdf/lsr/literature/PN_10010305.pdf",
    ),
    "centrifuge": (
        "Eppendorf 5430",
        "https://www.eppendorf.com/es-en/Products/Centrifugation/Microcentrifuges/Centrifuge-5430-5430R-p-PF-241000",
    ),
    "slide_cleaning": (
        "Elmasonic S 30 H",
        "https://www.elma-ultrasonic.com/fileadmin/downloads/Produktprofile/Produktprofile_EN/Ultraschallgeraete/Elmasonic_S/PP_Elmasonic_S30H_EN.pdf",
    ),
    "spin_coating": (
        "Laurell WS-650Mz-23NPP",
        "https://www.laurell.com/literature/brochures/Laurell-650-Advantage.pdf",
    ),
    "slide_drying": (
        "BINDER ED 56",
        "https://www.binder-world.com/int-en/products/drying-ovens/product/ed-56",
    ),
    "flash": ("Custom flash chamber", None),
    "fpga_test": (
        "Basys 3 protocol reference",
        "https://digilent.com/reference/_media/basys3:basys3_rm.pdf",
    ),
}


def _font(size):
    try:
        return ImageFont.truetype("DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default(size=size)


def panel_image(title, state=None, subtitle="REFERENCE MODEL / SIM"):
    """Readable screen/nameplate artwork generated locally, no vendor artwork."""
    if title == "Bio-Rad C1000":
        im = Image.new("RGBA", (640, 360), (239, 242, 232, 255))
        d = ImageDraw.Draw(im)
        mode = getattr(state, "mode", "off")
        d.rectangle((0, 0, 639, 36), fill="#2077ad")
        protocol = "C1000  Run Test Protocol" if mode == "run" else "C1000  Protocol Ready"
        d.text((16, 9), protocol, font=_font(20), fill="#ffffff")
        d.rectangle((44, 53, 620, 279), fill="#fbfcf8", outline="#52616b", width=2)
        for y in range(74, 267, 32):
            d.line((48, y, 618, y), fill="#d4dadd", width=1)
        for x in range(70, 615, 82):
            d.line((x, 55, x, 278), fill="#e1e5e6", width=1)
        colors = ("#4c78c8", "#9e65ba", "#4caaa1", "#4f9b62", "#d09947")
        for track, color in enumerate(colors):
            points = []
            for index in range(45):
                x = 52 + index * 12
                progress = index / 44
                y = 100 + track * 13 + 76 * progress + 17 * math.sin(progress * 5.3 + track * 0.7)
                points.append((x, y))
            d.line(points, fill=color, width=3)
        d.rectangle((0, 286, 639, 324), fill="#81bb43")
        for x in (0, 160, 320, 480, 639):
            d.line((x, 286, x, 324), fill="#5b982e", width=2)
        d.text((18, 333), "F1       F2       F3       F4", font=_font(15), fill="#34434c")
        return np.asarray(im).copy()

    im = Image.new("RGBA", (640, 256), (11, 18, 24, 255))
    d = ImageDraw.Draw(im)
    if state is None:
        d.text((24, 35), title, font=_font(32), fill="#dbe4e9")
        d.line((24, 94, 615, 94), fill="#526674", width=2)
        d.text((24, 126), subtitle, font=_font(23), fill="#aebfc9")
    elif state.mode != "off":
        color = (
            "#ff665b"
            if state.mode == "fault"
            else "#65e8af"
            if state.mode == "complete"
            else "#86dfff"
        )
        d.text((20, 12), title, font=_font(25), fill="#bdcad6")
        d.text(
            (20, 61),
            {
                "run": "RUNNING",
                "complete": "COMPLETE",
                "fault": "INTERLOCK / STOP",
                "powered": "POWER ON",
                "ready": "READY",
                "configuring": "CONFIGURING",
            }.get(state.mode, state.mode.upper()),
            font=_font(42),
            fill=color,
        )
        d.text(
            (22, 130),
            "SIM PROGRAM" if state.mode != "fault" else "CHECK LOAD / LID",
            font=_font(23),
            fill="#9aafbc",
        )
        d.rounded_rectangle((22, 191, 618, 223), radius=6, fill="#253743")
        if state.progress:
            d.rounded_rectangle(
                (22, 191, 22 + int(596 * state.progress / 10), 223), radius=6, fill=color
            )
    return np.asarray(im).copy()


def _plane_file():
    path = asset_root() / "generated" / "instrument_panel_v1.obj"
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            "v -0.5 -0.5 0\nv 0.5 -0.5 0\nv 0.5 0.5 0\nv -0.5 0.5 0\n"
            "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 0 1\n"
            "f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n"
        )
    return str(path)


def _texture(array):
    # SAPIEN already handles the OBJ-to-image UV convention.
    return sapien.render.RenderTexture2D(array, "R8G8B8A8Unorm", srgb=True)


def _panel(scene, name, title, width, height, initial, state=None):
    mat = material((1, 1, 1, 1))
    mat.roughness = 0.25
    mat.metallic = 0
    mat.base_color_texture = _texture(panel_image(title, state))

    def draw(b):
        if state is not None:
            box(
                b,
                (width / 2 + 0.004, height / 2 + 0.004, 0.0015),
                (0, 0, -0.0017),
                DARK,
                collision=False,
            )
        b.add_visual_from_file(_plane_file(), scale=[width, height, 1], material=mat)

    panel = actor(scene, name, draw, initial)
    # Shape materials are the authoritative live renderer instances.
    mats = []
    for body in panel._bodies:
        render = body.entity.find_component_by_type(sapien.render.RenderBodyComponent)
        if render:
            mats.extend(
                shape.material
                for shape in render.render_shapes
                if isinstance(shape, sapien.render.RenderShapeTriangleMesh)
            )
    return panel, mats


@dataclass
class Appearance:
    kind: str
    title: str
    trim: object
    screen: object = None
    screen_pose: object = None
    screen_parent: object = None
    screen_materials: list = field(default_factory=list)
    badge: object = None
    badge_pose: object = None
    ripple: object = None
    time: float = 0
    angle: float = 0
    state: DisplayState = field(default_factory=DisplayState)
    textures: dict = field(default_factory=dict)


def build_feedback(scene, s, kind=None):
    kind = kind or s.task
    title, source = REFERENCES[kind]
    imported = (s.asset_metadata or {}).get("source") == "AtomBridge local reconstruction"
    if not imported and kind == "thermal_cycler":
        title = "Bio-Rad T100"
        source = "https://www.bio-rad.com/sites/default/files/2021-08/10000145577.pdf"
    elif not imported and kind == "centrifuge":
        title = "Eppendorf 5425"
        source = "https://www.eppendorf.com/ar-en/Products/Centrifugation/Centrifuges/Centrifuge-5425-5425R-p-PF-934144"
    s.asset_metadata = s.asset_metadata or {}
    s.asset_metadata["appearance"] = {
        "reference_model": title,
        "reference_url": source,
        "fidelity": "Source mesh with reconstructed physical control panel"
        if imported and kind == "thermal_cycler"
        else "Source mesh with animated visual component"
        if imported
        else "Reference-inspired scaled task geometry; not manufacturer CAD or dimensionally exact",
        "feedback": "Simulation-time display, button press and reset; only RUN connects to task logic",
    }
    w, d, h = s.instrument_size or (0.122, 0.165, 0.165)
    initial = sapien.Pose(s.world([0, 0, 0.76]))
    front_q = [math.sqrt(0.5), math.sqrt(0.5), 0, 0]

    def trim(b):
        # Imported instruments already have mouldings and controls in their mesh.
        if imported:
            return
        for x in (-w * 0.39, w * 0.39):
            for y in (-d * 0.37, d * 0.37):
                cylinder(b, 0.011, 0.004, (x, y, 0.0045), DARK, collision=False)
        shell_h = 0.024 if kind == "fpga_test" else 0.05 if kind == "spin_coating" else h
        for side in (-1, 1):
            for z in np.linspace(0.009, min(0.095, shell_h * 0.8), 7):
                box(
                    b,
                    (0.0005, d * 0.19, 0.0014),
                    (side * (w / 2 + 0.0006), d * 0.16, z),
                    DARK,
                    collision=False,
                )
            for y in (-d * 0.37, d * 0.37):
                box(
                    b,
                    (0.0007, 0.0022, 0.0022),
                    (side * (w / 2 + 0.0009), y, 0.018),
                    STEEL,
                    collision=False,
                )
        if kind != "fpga_test":
            # A rear IEC inlet and rocker add believable service connections.
            box(b, (0.014, 0.001, 0.010), (-w * 0.25, d / 2 + 0.001, 0.027), DARK, collision=False)
            box(
                b,
                (0.006, 0.0015, 0.008),
                (-w * 0.25 + 0.035, d / 2 + 0.001, 0.027),
                DARK,
                collision=False,
            )
        if kind == "slide_cleaning":
            for x in (-0.105, 0.105):
                # Analog temperature/time dials match the S-series family.
                pose = sapien.Pose([x, -0.143, 0.083], front_q)
                b.add_cylinder_visual(
                    pose=pose * sapien.Pose(q=[math.sqrt(0.5), 0, math.sqrt(0.5), 0]),
                    radius=0.012,
                    half_length=0.004,
                    material=material(DARK),
                )
                box(
                    b,
                    (0.0012, 0.001, 0.006),
                    (x, -0.149, 0.088),
                    (0.85, 0.87, 0.89, 1),
                    collision=False,
                )
        if kind == "spin_coating":
            for x in (0.04, 0.06, 0.08):
                for z in (0.075, 0.095):
                    box(
                        b,
                        (0.006, 0.001, 0.006),
                        (x, -0.162, z),
                        (0.65, 0.69, 0.7, 1),
                        collision=False,
                    )
        if kind == "flash":
            for x in (-0.07, 0.07):
                box(b, (0.012, 0.009, 0.008), (x, 0.132, 0.177), STEEL, collision=False)

    trim_actor = actor(scene, s.prefix + "instrument_trim", trim, initial)
    app = s.appearance = Appearance(kind, title, trim_actor)
    if kind != "mix_transfer":
        width, height = 0.092, 0.037
        p = [-0.035, -d / 2 - 0.0035, min(0.095, h * 0.5)]
        q = front_q
        if kind == "thermal_cycler" and imported:
            # Keep the display on the left side of the source panel frame and
            # leave the button layout room to its right.
            m = np.eye(4)
            m[:3, :3] = s.button_rotation
            m[:3, :2] *= -1  # The imported button frame points left/down.
            m[:3, 3] = np.asarray(s.panel_local) + [-0.14, 0, 0]
            m[:3, 3] += m[:3, 1] * 0.022 + 0.002 * s.button_normal
            width, height = 0.135, 0.075
            app.screen_pose = sapien.Pose(m)
        elif kind == "centrifuge" and imported:
            p, width, height = [0.012, -0.177, 0.215], 0.155, 0.027
            q = [math.cos(0.54), math.sin(0.54), 0, 0]
        elif kind == "slide_cleaning":
            p, width, height = [-0.025, -0.145, 0.083], 0.066, 0.033
        elif kind == "flash":
            p = [-0.038, -0.144, 0.070]
        elif kind == "spin_coating":
            p, width, height = [-0.045, -0.163, 0.096], 0.098, 0.043
        elif kind == "slide_drying":
            # Follow the door, not the stationary cabinet root.
            app.screen_parent = s.lid
            p, width, height = [0.065, -0.0125, 0.232], 0.078, 0.023
        elif kind == "fpga_test":
            app.screen_parent = s.fixtures["controller"]
            p, q, width, height = [-0.025, 0.015, 0.0755], [1, 0, 0, 0], 0.108, 0.058
        app.screen_pose = app.screen_pose or sapien.Pose(p, q)
        app.screen, app.screen_materials = _panel(
            scene, s.prefix + "live_display", title, width, height, initial, DisplayState()
        )
    # Small reference nameplate: labels explicitly mark scaled reference models.
    badge_z = 0.025 if kind != "mix_transfer" else 0.108
    app.badge_pose = sapien.Pose([0, -d / 2 - 0.003, badge_z], front_q)
    if not imported:
        app.badge, _ = _panel(
            scene, s.prefix + "model_label", title, min(w * 0.64, 0.15), 0.025, initial
        )
    if kind == "slide_cleaning":

        def ripples(b):
            for r in (0.065, 0.085, 0.105):
                ring(
                    b, r, 0.0008, 0.00025, 0, (0.65, 0.87, 0.93, 0.4), segments=48, collision=False
                )

        app.ripple = actor(scene, s.prefix + "ultrasonic_ripples", ripples, initial)
    if s.flash:
        build_feedback(scene, s.flash, "flash")
    if s.dryer:
        build_feedback(scene, s.dryer, "slide_drying")


def update_feedback(s, state, facts=None, dt=0, reset=False):
    app = s.appearance
    if app is None:
        return
    if reset:
        app.time = app.angle = 0
    else:
        app.time += dt
    status = feedback_state(app.kind, state, facts)
    base = sapien.Pose(s.instrument_point([0, 0, 0]))
    app.trim.set_pose(base)
    if app.badge is not None:
        app.badge.set_pose(base * app.badge_pose)
    if app.screen:
        parent = app.screen_parent.pose.sp if app.screen_parent is not None else base
        app.screen.set_pose(parent * app.screen_pose)
        key = (status.mode, status.progress)
        if reset or status != app.state:
            if key not in app.textures and app.screen_materials:
                app.textures[key] = _texture(panel_image(app.title, status))
            for mat in app.screen_materials:
                mat.base_color_texture = app.textures[key]
                mat.emission_texture = app.textures[key]
                mat.emission = [0, 0, 0, 1] if status.mode == "off" else [0.65, 0.65, 0.65, 1]
    if s.moving_visual is not None:
        if app.kind == "mix_transfer":
            # Deliberately slowed 3.7 Hz for 20 Hz RGB capture; real speed is not
            # claimed. The 1.2 mm eccentric orbit affects only the rubber head.
            phase = 2 * math.pi * 3.7 * app.time
            shift = (
                np.array([0.0012 * math.cos(phase), 0.0012 * math.sin(phase), 0])
                if status.moving
                else np.zeros(3)
            )
            s.moving_visual.set_pose(base * sapien.Pose(shift))
        else:
            app.angle = (app.angle + (6 * dt if status.moving else 0)) % (2 * math.pi)
            center = np.asarray(s.moving_center)
            turn = sapien.Pose(q=[math.cos(app.angle / 2), 0, 0, math.sin(app.angle / 2)])
            s.moving_visual.set_pose(base * sapien.Pose(center) * turn * sapien.Pose(-center))
    if app.ripple:
        app.ripple.set_pose(
            base * sapien.Pose([0, 0, 0.1415 + 0.0003 * math.sin(app.time * 23)])
            if status.moving
            else sapien.Pose(s.world([0, 0, -2]))
        )
    app.state = status
    if s.flash:
        update_feedback(s.flash, state, facts, dt, reset)
    if s.dryer:
        update_feedback(s.dryer, state, facts, dt, reset)
