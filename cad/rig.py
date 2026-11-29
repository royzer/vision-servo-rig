"""
AI-generated blob of code

Parametric PETG visual-servo rig; all dimensions are millimetres.

Geometry is pure and expressed in assembly coordinates (Z up, mast at +Y).
Importing this module does not export files or contact the viewer.
"""

from argparse import ArgumentParser
from dataclasses import dataclass
from math import radians, sqrt, tan
from pathlib import Path

from build123d import (
    Align, Axis, Box, Circle, Cylinder, Face, Line, Part, Plane, Polygon, Pos, Rot, Sphere,
    ThreePointArc, Wire, offset, revolve, section,
    export_step, export_stl, extrude, import_step,
)


@dataclass(frozen=True)
class MountConfig:
    """Measured hardware and print fits; replace provisional values before printing."""

    base_width: float = 220
    base_depth: float = 240
    base_thickness: float = 12
    base_center_y: float = 10
    scene_size: float = 200
    ball_diameter: float = 40
    ball_orbit_radius: float = 80
    motor_width: float = 42.3
    motor_height: float = 23
    motor_boss_diameter: float = 22
    motor_boss_height: float = 2
    shaft_diameter: float = 5
    shaft_flat_y: float = -2
    shaft_projection: float = 20
    motor_side_clearance: float = 0.2
    motor_pocket_depth: float = 6
    trough_center_radius: float = 75
    trough_radial_width: float = 50
    trough_depth: float = 5
    connector_width: float = 16
    connector_height: float = 10
    connector_projection: float = 12
    connector_bottom_offset: float = 2
    connector_center_x: float = 0
    connector_clearance: float = 1
    cable_bend_radius: float = 6
    cable_bundle_width: float = 6
    cable_bundle_thickness: float = 2
    cable_groove_width: float = 8
    cable_groove_depth: float = 3
    tape_recess_width: float = 14
    tape_recess_depth: float = 10
    tape_recess_thickness: float = 0.3
    tape_recess_positions: tuple[float, ...] = (50, 95)
    mast_y: float = 114
    mast_width: float = 28
    mast_depth: float = 24
    mast_section_length: float = 140
    joint_width: float = 20
    joint_depth: float = 12
    joint_engagement: float = 40
    joint_clearance: float = 0.2
    wedge_slot_width: float = 6.4
    wedge_slot_height: float = 4.4
    wedge_tip_height: float = 3.8
    wedge_tail_height: float = 4.6
    wedge_width: float = 6
    wedge_length: float = 36
    base_brace_reach: float = 48
    arm_width: float = 28
    arm_thickness: float = 12
    arm_shoulder_thickness: float = 6
    arm_brace_reach: float = 40
    camera_side_clearance: float = 0.2
    camera_wall: float = 4
    camera_lip_thickness: float = 3
    camera_lip_overlap: float = 2
    lens_height_above_base: float = 450
    camera_diagonal_fov: float = 55
    image_aspect_ratio: float = 16 / 9
    arrow_length: float = 45
    arrow_width: float = 10
    arrow_head_width: float = 20
    arrow_head_length: float = 15
    arrow_thickness: float = 3
    hub_radius: float = 7
    hub_engagement: float = 10
    hub_clearance: float = 0.05
    hub_sample_clearances: tuple[float, ...] = (0, 0.05, 0.10)
    hub_slit_width: float = 0.8
    sample_wall: float = 4
    print_envelope: float = 256

    @property
    def motor_bottom_z(self) -> float:
        """Seat the motor on the supporting pocket floor."""
        return self.base_thickness - self.motor_pocket_depth

    @property
    def motor_face_z(self) -> float:
        """Locate the metal face above the playing surface."""
        return self.motor_bottom_z + self.motor_height

    @property
    def mast_top_z(self) -> float:
        """Locate the arm seat after three mast sections."""
        return self.base_thickness + self.joint_engagement + 3 * self.mast_section_length

    @property
    def lens_z(self) -> float:
        """Keep the optical datum at the requested height above the base top."""
        return self.base_thickness + self.lens_height_above_base

    @property
    def arrow_bottom_z(self) -> float:
        """Seat the blind hub on the shaft tip with ten millimetres of engagement."""
        return self.motor_face_z + self.shaft_projection - self.hub_engagement

    @property
    def trough_inner_radius(self) -> float:
        """Keep motor seating and cable passage on the central island."""
        return self.trough_center_radius - self.trough_radial_width / 2

    @property
    def trough_bottom_z(self) -> float:
        """Locate the lowest ball contact surface above the concealed wires."""
        return self.base_thickness - self.trough_depth

    @property
    def trough_arc_radius(self) -> float:
        """Derive the circular guide curvature from its width and sagitta."""
        return (self.trough_radial_width ** 2 / (8 * self.trough_depth)
                + self.trough_depth / 2)


@dataclass(frozen=True)
class MotorGeometry:
    """Manufacturer solid with body bottom at Z=0, shaft up and connector at +Y.

    body_profile is the filled outer body outline in the XY plane, in mm.
    Treat both shapes as immutable; placement helpers return transformed copies.
    """

    reference_solid: Part
    body_profile: Face


def load_motor_geometry(step_path="third-party/motor.STEP"):
    """Load the authoritative motor; relative paths resolve against this module.

    Missing files and invalid or non-solid geometry fail explicitly.
    1. Import and validate the complete manufacturer solid.
    2. Orient the motor for upward operation and extract the body outline 2 mm
       below its metal face, filling screw holes for an uninterrupted pocket.
    """
    # 1
    step_path = Path(step_path)
    if not step_path.is_absolute():
        step_path = Path(__file__).resolve().parent / step_path
    motor_solid = import_step(step_path)
    if (motor_solid is None or not motor_solid.is_valid
            or len(motor_solid.solids()) != 1 or motor_solid.volume <= 0):
        raise ValueError("Manufacturer motor STEP must contain one valid solid")
    # 2
    normalized_motor = Pos(0, 0, 23) * Rot(180, 0, 0) * motor_solid
    body_sections = section(normalized_motor, Plane.XY.offset(21)).faces()
    if not body_sections:
        raise ValueError("Manufacturer motor STEP has no body section below the metal face")
    body_section = max(body_sections, key=lambda face: face.area)
    body_profile = Pos(0, 0, -21) * Face(body_section.outer_wire())
    if not body_profile.is_valid or body_profile.area <= 0:
        raise ValueError("Manufacturer motor STEP has an invalid body outline")
    return MotorGeometry(Part([normalized_motor]), body_profile)


@dataclass(frozen=True)
class CameraGeometry:
    """Complete C270 in mm, front lens face centered at the origin, looking along -Z.

    housing_profile is the filled front outer outline on XY; front_z and
    housing_depth locate its bezel and back relative to the lens. Treat shapes
    as read-only; the attached stand retains the supplied STEP pose.
    """

    reference_solid: Part
    housing_profile: Face
    front_z: float
    housing_depth: float


def load_camera_geometry(step_path="third-party/camera.STEP"):
    """Load the supplied C270, failing on missing or incompatible geometry.

    Relative paths resolve against this module; returns read-only geometry in mm.
    1. Flatten the STEP assembly to preserve all component placements.
    2. Normalize about the recessed lens face with its optical axis downward.
    3. Fill the housing's front outer wire for an uninterrupted fitted pocket.
    """
    # 1
    step_path = Path(step_path)
    if not step_path.is_absolute():
        step_path = Path(__file__).resolve().parent / step_path
    camera_assembly = import_step(step_path)
    if (camera_assembly is None or not camera_assembly.is_valid
            or len(camera_assembly.solids()) != 13
            or any(not solid.is_valid or solid.volume <= 0
                   for solid in camera_assembly.solids())):
        raise ValueError("C270 STEP must contain 13 valid solids including its stand")
    camera_solids = camera_assembly.solids()
    flattened_camera = Part(camera_solids)
    # 2
    lens_candidates = [solid for solid in camera_solids
                       if abs(solid.bounding_box().size.X - 11) < 1e-5
                       and abs(solid.bounding_box().size.Z - 11) < 1e-5
                       and abs(solid.bounding_box().size.Y - 0.125) < 1e-5]
    if len(lens_candidates) != 1:
        raise ValueError("C270 STEP must identify one 11 mm recessed lens")
    lens_bounds = lens_candidates[0].bounding_box()
    lens_center = lens_bounds.center()
    normalized_camera = Rot(-90, 0, 0) * Pos(
        -lens_center.X, -lens_bounds.max.Y, -lens_center.Z) * flattened_camera
    # 3
    housing = max(normalized_camera.solids(), key=lambda solid: solid.volume)
    front_face = max((face for face in housing.faces()
                      if face.normal_at().Z < -0.999), key=lambda face: face.area)
    front_z = front_face.center().Z
    housing_profile = Pos(0, 0, -front_z) * Face(front_face.outer_wire())
    if not housing_profile.is_valid or housing_profile.area <= 0:
        raise ValueError("C270 STEP has an invalid front outline")
    return CameraGeometry(normalized_camera, housing_profile, front_z,
                          housing.bounding_box().max.Z - front_z)


def offset_camera_profile(camera_geometry, clearance):
    """Offset the housing outline in mm with STEP-compatible curved edges."""
    # OCC offset curves need spline conversion to survive STEP export as closed shells.
    return offset(camera_geometry.housing_profile, amount=clearance).to_splines(tolerance=1e-6)


def make_camera_pocket_profile(config, camera_geometry):
    """Provide the selected per-side clearance around the actual camera housing."""
    return offset_camera_profile(camera_geometry, config.camera_side_clearance)


def make_camera_aperture_profile(config, camera_geometry):
    """Leave the lens and microphone open while supporting the bezel perimeter."""
    return offset_camera_profile(camera_geometry, -config.camera_lip_overlap)


def make_camera_cradle(config, camera_geometry):
    """Support the bezel on a lip and guide upward removal with the stand attached.

    The straight walls end at the housing back; the back stays open for the
    stand, USB cable and optional tape. Returns a new assembly-coordinate solid.
    """
    pocket_profile = make_camera_pocket_profile(config, camera_geometry)
    outer_profile = offset_camera_profile(
        camera_geometry, config.camera_side_clearance + config.camera_wall)
    bezel_z = config.lens_z + camera_geometry.front_z
    walls = Pos(0, 0, bezel_z) * extrude(
        outer_profile - pocket_profile, amount=camera_geometry.housing_depth, dir=(0, 0, 1))
    lip = Pos(0, 0, bezel_z - config.camera_lip_thickness) * extrude(
        outer_profile - make_camera_aperture_profile(config, camera_geometry),
        amount=config.camera_lip_thickness, dir=(0, 0, 1))
    return walls + lip


def make_camera_insertion_envelope(config, camera_geometry):
    """Conservatively sweep the full camera upward 100 mm for removal verification.

    The housing follows its filled outline with 0.01 mm allowance for STEP surface
    variation. Other components use their bounding boxes, including the attached
    stand. Returns overlapping envelope solids in assembly coordinates.
    """
    housing = max(camera_geometry.reference_solid.solids(), key=lambda solid: solid.volume)
    housing_sweep = Pos(0, 0, config.lens_z + camera_geometry.front_z) * extrude(
        offset_camera_profile(camera_geometry, 0.01),
        amount=camera_geometry.housing_depth + 100, dir=(0, 0, 1))
    component_sweeps = []
    for component in camera_geometry.reference_solid.solids():
        if component == housing:
            continue
        bounds = component.bounding_box()
        component_sweeps.append(box_at(
            bounds.size.X, bounds.size.Y, bounds.size.Z + 100,
            bounds.center().X, bounds.center().Y, config.lens_z + bounds.min.Z))
    return Part([housing_sweep, *component_sweeps])


def make_motor_pocket_profile(config, motor_geometry):
    """Clear the body outline, including the STEP's 0.01 mm wider middle section."""
    return offset(motor_geometry.body_profile, amount=config.motor_side_clearance + 0.01)


def make_motor_pocket(config, motor_geometry):
    """Keep the seat open vertically so the complete motor can be lifted out."""
    return Pos(0, 0, config.motor_bottom_z) * extrude(
        make_motor_pocket_profile(config, motor_geometry),
        amount=config.motor_height + config.motor_pocket_depth)


@dataclass(frozen=True)
class PrintablePart:
    """One connected assembly solid and its Euler print rotation in degrees.

    Shapes remain in assembly coordinates. Exports rotate and place their bounding
    boxes at the print-bed origin. Fit samples are excluded from the assembly.
    """

    shape: Part
    print_rotation: tuple[float, float, float] = (0, 0, 0)
    is_fit_sample: bool = False


def box_at(width, depth, height, center_x=0, center_y=0, bottom_z=0):
    """Place a rectangular structural feature by its footprint and bottom height."""
    return Pos(center_x, center_y, bottom_z) * Box(
        width, depth, height, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )


def cylinder_at(radius, height, center_x=0, center_y=0, bottom_z=0):
    """Place a shaft, bore or screw envelope on the upward motor axis."""
    return Pos(center_x, center_y, bottom_z) * Cylinder(
        radius, height, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )


def make_joint(config, bottom_z, female=False):
    """Create an asymmetric rectangular key or its matching clearance pocket."""
    clearance = config.joint_clearance if female else 0
    joint = box_at(config.joint_width + 2 * clearance,
                   config.joint_depth + 2 * clearance,
                   config.joint_engagement, center_y=config.mast_y, bottom_z=bottom_z)
    return joint


def make_wedge_slot(config, joint_bottom_z):
    """Let a transverse removable wedge retain the inserted frame key."""
    return box_at(config.mast_width + 4, config.wedge_slot_width,
                  config.wedge_slot_height, center_y=config.mast_y,
                  bottom_z=joint_bottom_z + config.joint_engagement / 2
                  - config.wedge_slot_height / 2)


def make_base(config, motor_geometry):
    """Support the motor and ball scene with concealed wiring and a removable mast.

    1. Join the playing surface and braced mast socket.
    2. Cut the circular ball trough, frame joints, motor seat and connector clearance.
    3. Route the motor cable downward and retain it below the playing surface.
    """
    # 1
    base = box_at(config.base_width, config.base_depth, config.base_thickness,
                  center_y=config.base_center_y)
    socket = box_at(config.mast_width, config.mast_depth, config.joint_engagement,
                    center_y=config.mast_y, bottom_z=config.base_thickness)
    for side_sign in (-1, 1):
        brace_profile = Plane.XZ * Polygon(
            (side_sign * config.mast_width / 2, config.base_thickness),
            (side_sign * config.base_brace_reach, config.base_thickness),
            (side_sign * config.mast_width / 2,
             config.base_thickness + config.joint_engagement), align=None)
        socket += Pos(0, config.mast_y + config.mast_depth / 2, 0) * extrude(
            brace_profile, amount=config.mast_depth, dir=(0, -1, 0))
    base += socket
    # 2
    base -= make_ball_trough(config)
    base -= make_joint(config, config.base_thickness, female=True)
    base -= make_wedge_slot(config, config.base_thickness)
    base -= make_motor_pocket(config, motor_geometry)
    base -= make_connector_envelope(config, motor_geometry, config.connector_clearance)
    # 3
    base -= make_cable_opening(config, motor_geometry)
    rear_edge_y = config.base_center_y + config.base_depth / 2
    opening_front_y = make_motor_pocket_profile(config, motor_geometry).bounding_box().max.Y
    base -= box_at(config.cable_groove_width, rear_edge_y - opening_front_y,
                   config.cable_groove_depth, config.connector_center_x,
                   (rear_edge_y + opening_front_y) / 2)
    for tape_center_y in config.tape_recess_positions:
        base -= box_at(config.tape_recess_width, config.tape_recess_depth,
                       config.tape_recess_thickness, config.connector_center_x,
                       tape_center_y)
    return base


def make_ball_trough(config):
    """Revolve a shallow circular guide so balls settle toward the nominal orbit."""
    inner_radius = config.trough_inner_radius
    outer_radius = inner_radius + config.trough_radial_width
    profile = Face(Wire([
        ThreePointArc((inner_radius, 0, config.base_thickness),
                      (config.trough_center_radius, 0, config.trough_bottom_z),
                      (outer_radius, 0, config.base_thickness)),
        Line((outer_radius, 0, config.base_thickness),
             (inner_radius, 0, config.base_thickness)),
    ]))
    return revolve(profile, axis=Axis.Z)


def ball_contact_center_z(config, center_radius):
    """Return a ball center height in mm for internal tangency to the trough arc.

    The ball must fit the arc and contact within its radial edges; otherwise raise
    ValueError. This pure calculation also sets preview and full-sweep heights.
    """
    ball_radius = config.ball_diameter / 2
    center_offset = center_radius - config.trough_center_radius
    tangent_radius = config.trough_arc_radius - ball_radius
    if (tangent_radius <= 0 or abs(center_offset) >= tangent_radius
            or abs(center_offset) * config.trough_arc_radius / tangent_radius
            > config.trough_radial_width / 2):
        raise ValueError("Ball cannot contact within the trough arc")
    return (config.trough_bottom_z + config.trough_arc_radius
            - sqrt(tangent_radius ** 2 - center_offset ** 2))


def make_ball_sweep(config, center_radius):
    """Cover every azimuth of a ball orbit at its curved-surface contact height."""
    profile = Plane.XZ * Pos(center_radius, ball_contact_center_z(config, center_radius)) * Circle(
        config.ball_diameter / 2)
    return revolve(profile, axis=Axis.Z)


def make_connector_envelope(config, motor_geometry, clearance=0):
    """Reserve the provisional plugged housing on the motor's rear (+Y) face."""
    return box_at(config.connector_width + 2 * clearance,
                  config.connector_projection + 2 * clearance,
                  config.connector_height + 2 * clearance,
                  config.connector_center_x,
                  motor_geometry.body_profile.bounding_box().max.Y + config.connector_projection / 2,
                  config.motor_bottom_z + config.connector_bottom_offset - clearance)


def make_cable_opening(config, motor_geometry):
    """Pass the plug and its first wire bend down inside the ball orbit."""
    opening_front_y = make_motor_pocket_profile(config, motor_geometry).bounding_box().max.Y
    opening_rear_y = (opening_front_y + config.connector_projection
                      + config.connector_clearance + config.cable_bend_radius)
    return box_at(config.connector_width + 2 * config.connector_clearance,
                  opening_rear_y - opening_front_y,
                  config.base_thickness, config.connector_center_x,
                  (opening_rear_y + opening_front_y) / 2)


def ball_sweep_radii(config):
    """Sample the full intended ten millimetre radial band at five contact positions."""
    return tuple(config.ball_orbit_radius - offset for offset in (10, 7.5, 5, 2.5, 0))


def make_ball_orbit_envelope(config):
    """Conservatively cover a 40 mm ball at all center radii from 70 to 80 mm."""
    ball_radius = config.ball_diameter / 2
    envelope_height = max(ball_contact_center_z(config, center_radius) + ball_radius
                          for center_radius in ball_sweep_radii(config)) - config.trough_bottom_z
    return cylinder_at(config.ball_orbit_radius + ball_radius, envelope_height,
                       bottom_z=config.trough_bottom_z) - cylinder_at(
        config.ball_orbit_radius - 10 - ball_radius, envelope_height,
        bottom_z=config.trough_bottom_z)


def make_mast_section(config, section_index):
    """Extend the mast with a bottom key and a top socket; index is zero through two."""
    body_bottom_z = (config.base_thickness + config.joint_engagement
                     + section_index * config.mast_section_length)
    socket_bottom_z = body_bottom_z + config.mast_section_length - config.joint_engagement
    mast = box_at(config.mast_width, config.mast_depth, config.mast_section_length,
                  center_y=config.mast_y, bottom_z=body_bottom_z)
    mast += make_joint(config, body_bottom_z - config.joint_engagement)
    mast -= make_joint(config, socket_bottom_z, female=True)
    mast -= make_wedge_slot(config, body_bottom_z - config.joint_engagement)
    mast -= make_wedge_slot(config, socket_bottom_z)
    return mast


def make_camera_mount(config, camera_geometry):
    """Join the fitted cradle to a braced keyed arm without attachment hardware.

    1. Build the keyed shoulder and lower beam with positive cradle-wall overlap.
    2. Brace the mast joint while preserving the socket fit and wedge passage.
    3. Fuse the full open-back camera cradle into the arm.
    """
    # 1
    arm = make_joint(config, config.mast_top_z - config.joint_engagement)
    arm += box_at(config.mast_width, config.mast_depth, config.arm_shoulder_thickness,
                  center_y=config.mast_y, bottom_z=config.mast_top_z)
    arm_front_y = make_camera_pocket_profile(config, camera_geometry).bounding_box().max.Y
    arm_rear_y = config.mast_y + max(config.mast_depth / 2, config.arm_brace_reach)
    arm += box_at(config.arm_width, arm_rear_y - arm_front_y, config.arm_thickness,
                  center_y=(arm_front_y + arm_rear_y) / 2,
                  bottom_z=config.mast_top_z)
    # 2
    brace_profile = Plane.YZ * Polygon(
        (config.mast_y, config.mast_top_z - config.arm_brace_reach),
        (config.mast_y, config.mast_top_z + config.arm_thickness),
        (config.mast_y + config.arm_brace_reach,
         config.mast_top_z + config.arm_thickness), align=None)
    arm += Pos(-config.joint_width / 2, 0, 0) * extrude(
        brace_profile, amount=config.joint_width, dir=(1, 0, 0))
    # The brace must not widen the inserted key into the socket walls.
    arm -= box_at(config.mast_width + 2, config.mast_depth,
                  config.joint_engagement, center_y=config.mast_y,
                  bottom_z=config.mast_top_z - config.joint_engagement) - make_joint(
                      config, config.mast_top_z - config.joint_engagement)
    arm -= make_wedge_slot(config, config.mast_top_z - config.joint_engagement)
    # 3
    return arm + make_camera_cradle(config, camera_geometry)


def make_locking_wedge(config, joint_bottom_z):
    """Provide a tapered transverse key with a pull tab for reversible mast retention."""
    wedge_start_x = -config.wedge_length / 2
    slot_bottom_z = joint_bottom_z + config.joint_engagement / 2 - config.wedge_slot_height / 2
    profile = Plane.XZ * Polygon(
        (wedge_start_x, slot_bottom_z), (-wedge_start_x, slot_bottom_z),
        (-wedge_start_x, slot_bottom_z + config.wedge_tip_height),
        (wedge_start_x, slot_bottom_z + config.wedge_tail_height), align=None)
    wedge = Pos(0, config.mast_y + config.wedge_width / 2, 0) * extrude(
        profile, amount=config.wedge_width, dir=(0, -1, 0))
    wedge += box_at(4, config.wedge_width, 8,
                    wedge_start_x - 1, config.mast_y, slot_bottom_z - 1)
    return wedge


def make_shaft_profile(config, clearance):
    """Offset both the shaft radius and flat outward by the selected per-surface fit."""
    radius = config.shaft_diameter / 2 + clearance
    shaft = cylinder_at(radius, config.hub_engagement)
    return shaft & box_at(2 * radius, 2 * radius, config.hub_engagement,
                          center_y=config.shaft_flat_y - clearance + radius)


def make_arrow(config, clearance=None, sample=False):
    """Build a blind D hub with a compliant slit, optionally including the horizontal arrow."""
    clearance = config.hub_clearance if clearance is None else clearance
    hub = cylinder_at(config.hub_radius, config.hub_engagement + config.arrow_thickness)
    hub -= make_shaft_profile(config, clearance)
    hub -= box_at(config.hub_radius + 1, config.hub_slit_width, config.hub_engagement,
                  center_x=-(config.hub_radius + 1) / 2)
    if not sample:
        arrow_profile = Polygon(
            (0, -config.arrow_width / 2),
            (config.arrow_length - config.arrow_head_length, -config.arrow_width / 2),
            (config.arrow_length - config.arrow_head_length, -config.arrow_head_width / 2),
            (config.arrow_length, 0),
            (config.arrow_length - config.arrow_head_length, config.arrow_head_width / 2),
            (config.arrow_length - config.arrow_head_length, config.arrow_width / 2),
            (0, config.arrow_width / 2), align=None)
        hub += Pos(0, 0, config.hub_engagement) * extrude(
            arrow_profile, amount=config.arrow_thickness)
    return Pos(0, 0, config.arrow_bottom_z) * hub


def make_frame_samples(config):
    """Reproduce full engagement, socket wall and wedge fits before committing to the mast."""
    sample_bottom_z = config.base_thickness
    socket = box_at(config.mast_width, config.mast_depth,
                    config.joint_engagement + config.sample_wall,
                    center_y=config.mast_y, bottom_z=sample_bottom_z - config.sample_wall)
    socket -= make_joint(config, sample_bottom_z, female=True)
    socket -= make_wedge_slot(config, sample_bottom_z)
    key = make_joint(config, sample_bottom_z)
    key += box_at(config.mast_width, config.mast_depth, config.sample_wall,
                  center_y=config.mast_y, bottom_z=sample_bottom_z + config.joint_engagement)
    key -= make_wedge_slot(config, sample_bottom_z)
    return socket, key


def build_parts(config, motor_geometry, camera_geometry):
    """Return named printable parts without I/O; names are stable export filenames.

    1. Reject hardware dimensions that cannot form a usable rig.
    2. Build the rig and four removable frame locks.
    3. Add representative motor mount, joint, camera and shaft-fit samples.
    config supplies mm dimensions; motor_geometry and camera_geometry are loaded by
    the caller and shared read-only. Returns new shapes in assembly coordinates.
    """
    # 1
    validate_config(config, motor_geometry, camera_geometry)
    # 2
    parts = {
        "base": PrintablePart(make_base(config, motor_geometry)),
        "camera_mount": PrintablePart(make_camera_mount(config, camera_geometry), (0, 90, 0)),
        "arrow": PrintablePart(make_arrow(config), (180, 0, 0)),
    }
    for section_index in range(3):
        parts[f"mast_{section_index + 1}"] = PrintablePart(
            make_mast_section(config, section_index), (0, 90, 0))
    for joint_index in range(4):
        joint_bottom_z = config.base_thickness + joint_index * config.mast_section_length
        parts[f"locking_wedge_{joint_index + 1}"] = PrintablePart(
            make_locking_wedge(config, joint_bottom_z), (90, 0, 0))
    # 3
    parts["fit_motor_mount"] = PrintablePart(
        parts["base"].shape & box_at(100, 100, config.base_thickness),
        is_fit_sample=True)
    socket_sample, key_sample = make_frame_samples(config)
    parts["fit_frame_socket"] = PrintablePart(socket_sample, (0, 90, 0), True)
    parts["fit_frame_key"] = PrintablePart(key_sample, (0, 90, 0), True)
    parts["fit_frame_wedge"] = PrintablePart(
        make_locking_wedge(config, config.base_thickness), (90, 0, 0), True)
    parts["fit_camera_mount"] = PrintablePart(
        make_camera_cradle(config, camera_geometry), (0, 90, 0), True)
    for clearance in config.hub_sample_clearances:
        parts[f"fit_hub_{clearance:.2f}"] = PrintablePart(
            make_arrow(config, clearance, sample=True), (180, 0, 0), True)
    return parts


def orient_for_print(printable_part):
    """Return a new shape rotated for printing with its bounding-box minimum at (0, 0, 0)."""
    oriented = Rot(*printable_part.print_rotation) * printable_part.shape
    minimum = oriented.bounding_box().min
    return Pos(-minimum.X, -minimum.Y, -minimum.Z) * oriented


def validate_config(config, motor_geometry, camera_geometry):
    """Reject unsafe mm dimensions and fits against read-only hardware outlines.

    Both hardware geometries are read-only dependencies. Raises ValueError when
    dimensions cannot form usable seating, joints, cable routing or a ball guide.
    """
    positive_dimensions = (
        config.base_width, config.base_depth, config.base_thickness,
        config.motor_width, config.motor_height, config.shaft_diameter,
        config.joint_width, config.joint_depth, config.joint_engagement,
        config.mast_section_length, config.camera_wall, config.hub_engagement,
        config.camera_lip_thickness, config.camera_lip_overlap,
        config.trough_center_radius, config.trough_radial_width, config.trough_depth,
        config.ball_diameter,
    )
    if min(positive_dimensions) <= 0:
        raise ValueError("Structural and hardware dimensions must be positive")
    if not -config.shaft_diameter / 2 < config.shaft_flat_y < config.shaft_diameter / 2:
        raise ValueError("The shaft flat must lie inside the shaft diameter")
    if not 0 <= config.hub_clearance < config.hub_radius - config.shaft_diameter / 2:
        raise ValueError("Hub clearance must leave a positive hub wall")
    if config.joint_clearance < 0 or min(
        config.mast_width - config.joint_width - 2 * config.joint_clearance,
        config.mast_depth - config.joint_depth - 2 * config.joint_clearance,
        config.mast_section_length - config.joint_engagement,
    ) <= 0:
        raise ValueError("Frame sockets need positive walls and section length")
    if config.mast_section_length + config.joint_engagement >= 220:
        raise ValueError("Each mast section including its key must be shorter than 220 mm")
    if config.shaft_projection < config.hub_engagement:
        raise ValueError("The shaft must accommodate the full hub engagement")
    if not 0 < config.motor_pocket_depth <= config.base_thickness - 3:
        raise ValueError("Motor pocket must leave at least 3 mm supporting floor")
    if not 0 < config.cable_groove_depth <= config.trough_bottom_z - 2.5:
        raise ValueError("Cable groove must leave at least 2.5 mm playing surface")
    if (min(config.connector_width, config.connector_height, config.connector_projection,
            config.cable_bend_radius,
            config.cable_bundle_width, config.cable_bundle_thickness,
            config.tape_recess_width, config.tape_recess_depth,
            config.tape_recess_thickness) <= 0
            or min(config.motor_side_clearance, config.connector_clearance,
                   config.connector_bottom_offset) < 0):
        raise ValueError("Motor pocket, connector and cable dimensions need positive fits")
    if (config.cable_bundle_width > config.cable_groove_width
            or config.cable_bundle_thickness > config.cable_groove_depth
            or config.tape_recess_thickness > config.trough_bottom_z - 2.5):
        raise ValueError("Cable and tape must fit beneath a continuous playing surface")
    pocket_bounds = make_motor_pocket_profile(config, motor_geometry).bounding_box()
    pocket_corner_radius = max(sqrt(x ** 2 + y ** 2)
                               for x in (pocket_bounds.min.X, pocket_bounds.max.X)
                               for y in (pocket_bounds.min.Y, pocket_bounds.max.Y))
    if (config.trough_depth >= config.trough_radial_width / 2
            or config.trough_bottom_z < 2.5
            or config.trough_inner_radius <= pocket_corner_radius
            or config.trough_center_radius + config.trough_radial_width / 2
            > min(config.base_width / 2, config.base_depth / 2 - abs(config.base_center_y))):
        raise ValueError("Trough needs shallow curvature, a central island and supporting material")
    for center_radius in ball_sweep_radii(config):
        ball_contact_center_z(config, center_radius)
    inner_orbit_radius = config.trough_inner_radius
    opening_bounds = make_cable_opening(config, motor_geometry).bounding_box()
    opening_outer_x = max(abs(opening_bounds.min.X), abs(opening_bounds.max.X))
    if (inner_orbit_radius <= 0 or sqrt(opening_outer_x ** 2
                                      + opening_bounds.max.Y ** 2) >= inner_orbit_radius):
        raise ValueError("Connector cable opening extends into the ball path")
    if config.camera_side_clearance < 0:
        raise ValueError("Camera pocket clearance must be nonnegative")
    if config.camera_lip_overlap >= min(camera_geometry.housing_profile.bounding_box().size.X,
                                        camera_geometry.housing_profile.bounding_box().size.Y) / 2:
        raise ValueError("Camera lip must leave an open optical aperture")
    aperture = make_camera_aperture_profile(config, camera_geometry)
    if not aperture.faces() or aperture.area <= 0:
        raise ValueError("Camera lip must leave an open optical aperture")
    if config.lens_z <= config.base_thickness:
        raise ValueError("The lens must be above the playing surface")


def validate_parts(parts, config, motor_geometry, camera_geometry):
    """Reject disconnected/invalid solids, oversize prints and unsafe assembly envelopes.

    1. Check all solids and their selected print orientations.
    2. Check the continuous arrow sweep against the stationary rig and motor hardware.
    3. Check the ball workspace against the frame, motor and base boundaries.
    4. Check actual motor insertion and shaft fits against the printed solids.
    5. Check camera seating, upward removal and the downward optical aperture.
    parts and both hardware geometries are read-only; raises ValueError on unsafe geometry.
    Wedges intentionally interfere at their thick ends to lock the joints.
    """
    # 1
    for name, printable in parts.items():
        shape = printable.shape
        if not shape.is_valid or len(shape.solids()) != 1 or shape.volume <= 0:
            raise ValueError(f"{name}: expected one valid connected positive-volume solid")
        print_size = orient_for_print(printable).bounding_box().size
        if max(print_size) > config.print_envelope + 1e-6:
            raise ValueError(f"{name}: print envelope exceeded: {print_size}")
    # 2
    hub_sweep = cylinder_at(config.hub_radius, config.hub_engagement,
                            bottom_z=config.arrow_bottom_z)
    blade_sweep = cylinder_at(config.arrow_length, config.arrow_thickness,
                              bottom_z=config.arrow_bottom_z + config.hub_engagement)
    for name, printable in parts.items():
        if printable.is_fit_sample or name == "arrow" or name.startswith("locking_wedge"):
            continue
        if (printable.shape & (hub_sweep + blade_sweep)).volume > 1e-6:
            raise ValueError(f"Arrow full rotation intersects {name}")
    if (make_connector_envelope(config, motor_geometry) & (hub_sweep + blade_sweep)).volume > 1e-6:
        raise ValueError("Arrow full rotation intersects connector")
    if config.arrow_bottom_z < config.motor_face_z + config.motor_boss_height:
        raise ValueError("Arrow hub intersects the motor boss")
    # 3
    ball_radius = config.ball_diameter / 2
    workspace = box_at(config.scene_size, config.scene_size,
                       make_ball_orbit_envelope(config).bounding_box().size.Z,
                       bottom_z=config.trough_bottom_z)
    for name in ("mast_1", "mast_2", "mast_3", "camera_mount"):
        if (parts[name].shape & workspace).volume > 1e-6:
            raise ValueError(f"Ball scene intersects {name}")
    if config.ball_orbit_radius + ball_radius > config.scene_size / 2:
        raise ValueError("Ball orbit extends beyond the scene")
    orbit = make_ball_orbit_envelope(config)
    motor = Pos(0, 0, config.motor_bottom_z) * motor_geometry.reference_solid
    for name, shape in (("motor", motor),
                        ("connector", make_connector_envelope(config, motor_geometry, config.connector_clearance))):
        if (shape & orbit).volume > 1e-6:
            raise ValueError(f"Ball orbit intersects {name}")
    structural_base = parts["base"].shape - box_at(
        config.base_width, config.base_depth, config.base_thickness,
        center_y=config.base_center_y)
    if (structural_base & workspace).volume > 1e-6:
        raise ValueError("Ball scene intersects base")
    for center_radius in ball_sweep_radii(config):
        sweep = make_ball_sweep(config, center_radius)
        for name, printable in parts.items():
            if printable.is_fit_sample or name == "arrow" or name.startswith("locking_wedge"):
                continue
            if (sweep & printable.shape).volume > 1e-6:
                raise ValueError(f"Ball sweep intersects {name}")
    base_bounds = parts["base"].shape.bounding_box()
    if (base_bounds.min.X > -config.scene_size / 2
            or base_bounds.max.X < config.scene_size / 2
            or base_bounds.min.Y > -config.scene_size / 2
            or base_bounds.max.Y < config.scene_size / 2):
        raise ValueError("Base does not contain the ball scene")

    # 4
    for rise in (0, 2, config.motor_pocket_depth, config.base_thickness, config.motor_height):
        if (Pos(0, 0, rise) * motor & parts["base"].shape).volume > 1e-6:
            raise ValueError("Manufacturer motor intersects base during vertical insertion")
    for name, printable in parts.items():
        if name == "arrow" or name.startswith("fit_hub_"):
            if (motor & printable.shape).volume > 1e-6:
                raise ValueError(f"Manufacturer shaft intersects {name}")

    # 5
    camera = Pos(0, 0, config.lens_z) * camera_geometry.reference_solid
    insertion_envelope = make_camera_insertion_envelope(config, camera_geometry)
    for name in ("camera_mount", "fit_camera_mount"):
        if (camera & parts[name].shape).volume > 1e-6:
            raise ValueError(f"Camera or attached stand intersects {name} when seated")
        if (insertion_envelope & parts[name].shape).volume > 1e-6:
            raise ValueError(f"Camera or attached stand intersects {name} during insertion")
        aperture = Pos(0, 0, config.lens_z + camera_geometry.front_z
                       - config.camera_lip_thickness) * extrude(
                           make_camera_aperture_profile(config, camera_geometry),
                           amount=config.camera_lip_thickness, dir=(0, 0, 1))
        if (aperture & parts[name].shape).volume > 1e-6:
            raise ValueError(f"Camera optical aperture intersects {name}")


def export_parts(parts, artefact_root):
    """Write STL and STEP files in print orientation and return their paths by part name.

    Relative roots resolve against this CAD directory, independent of working
    directory. Creates directories and overwrites same-name exports. Raises on
    failed exports, empty files or invalid STEP round trips.
    1. Resolve/create the output directories.
    2. Remove obsolete bracket and camera exports, then export and verify each STEP round trip.
    """
    # 1
    artefact_root = Path(artefact_root)
    if not artefact_root.is_absolute():
        artefact_root = Path(__file__).resolve().parent / artefact_root
    for file_format in ("stl", "step"):
        (artefact_root / file_format).mkdir(parents=True, exist_ok=True)
    # 2
    for file_format in ("stl", "step"):
        for obsolete_name in ("motor_bracket", "camera_arm", "camera_paddle", "camera_keeper",
                              "fit_camera_paddle", "fit_camera_keeper"):
            (artefact_root / file_format / f"{obsolete_name}.{file_format}").unlink(missing_ok=True)
    paths = {}
    for name, printable in parts.items():
        shape = orient_for_print(printable)
        stl_path = artefact_root / "stl" / f"{name}.stl"
        step_path = artefact_root / "step" / f"{name}.step"
        if not export_stl(shape, stl_path, tolerance=0.02) or not export_step(shape, step_path):
            raise RuntimeError(f"{name}: export failed")
        if min(stl_path.stat().st_size, step_path.stat().st_size) <= 0:
            raise RuntimeError(f"{name}: empty export")
        round_trip = import_step(step_path)
        if (not round_trip.is_valid or len(round_trip.solids()) != 1
                or abs(round_trip.volume - shape.volume) > max(1e-4, shape.volume * 1e-6)
                or (round_trip.bounding_box().size - shape.bounding_box().size).length > 1e-4):
            raise RuntimeError(f"{name}: STEP round trip changed geometry")
        paths[name] = (stl_path, step_path)
    return paths


def camera_view_size(config):
    """Estimate scene width/height from diagonal FOV and lens distance, without lens distortion."""
    diagonal = 2 * (config.lens_z - config.base_thickness) * tan(
        radians(config.camera_diagonal_fov / 2))
    height = diagonal / sqrt(1 + config.image_aspect_ratio ** 2)
    return height * config.image_aspect_ratio, height


def make_preview_references(config, motor_geometry, camera_geometry):
    """Return named assembly references without I/O, using read-only hardware geometry.

    Places both complete STEP references at their configured datums in mm. Motor
    connector and cable envelopes remain provisional. Returned shapes are for
    display only and are never exported.
    """
    motor = Pos(0, 0, config.motor_bottom_z) * motor_geometry.reference_solid
    cable_drop_y = (make_motor_pocket_profile(config, motor_geometry).bounding_box().max.Y
                    + config.connector_projection
                    + config.cable_bend_radius / 2)
    rear_edge_y = config.base_center_y + config.base_depth / 2
    cable = box_at(config.cable_bundle_width, config.cable_bundle_thickness,
                   config.motor_bottom_z + config.connector_bottom_offset
                   + config.connector_height / 2,
                   config.connector_center_x, cable_drop_y)
    cable += box_at(config.cable_bundle_width, rear_edge_y - cable_drop_y,
                    config.cable_bundle_thickness, config.connector_center_x,
                    (rear_edge_y + cable_drop_y) / 2)
    return {
        "reference_motor": motor,
        "reference_connector": make_connector_envelope(config, motor_geometry),
        "reference_cable": cable,
        "reference_webcam": Pos(0, 0, config.lens_z) * camera_geometry.reference_solid,
        "reference_ball": Pos(config.ball_orbit_radius, 0,
                              ball_contact_center_z(config, config.ball_orbit_radius)) * Sphere(
                                  config.ball_diameter / 2),
        "reference_workspace": box_at(config.scene_size, config.scene_size, 0.1,
                                       bottom_z=config.base_thickness),
    }


def show_assembly(parts, config, motor_geometry, camera_geometry):
    """Send parts and both complete hardware references to the viewer at port 3939.

    Parts use assembly coordinates in mm; fit samples are omitted. Requires a
    running ocp_viewer; connection failures are reported by the viewer client.
    """
    from ocp_viewer import Camera, show

    assembly = {name: printable.shape for name, printable in parts.items()
                if not printable.is_fit_sample}
    references = make_preview_references(config, motor_geometry, camera_geometry)
    show(*assembly.values(), *references.values(),
         names=[*assembly, *references],
         alphas=[1.0] * len(assembly) + [0.6, 0.7, 0.7, 0.6, 0.7, 0.15],
         port=3939, axes=True, grid=True, reset_camera=Camera.RESET)


def main():
    """Generate a checked print set and optionally display the assembled learning rig.

    1. Read the headless option and construct the configured geometry.
    2. Validate and export parts, stopping on any failed check.
    3. Report framing and optionally update the viewer.
    """
    # 1
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--no-viewer", action="store_true", help="Export without contacting the viewer")
    arguments = parser.parse_args()
    config = MountConfig()
    motor_geometry = load_motor_geometry()
    camera_geometry = load_camera_geometry()
    parts = build_parts(config, motor_geometry, camera_geometry)
    # 2
    validate_parts(parts, config, motor_geometry, camera_geometry)
    exported_paths = export_parts(parts, "artefacts")
    # 3
    view_width, view_height = camera_view_size(config)
    print(f"Validated and exported {len(exported_paths)} parts to cad/artefacts/{{stl,step}}")
    print(f"Lens height: {config.lens_z - config.base_thickness:.0f} mm; "
          f"estimated view: {view_width:.0f} x {view_height:.0f} mm")
    if not arguments.no_viewer:
        show_assembly(parts, config, motor_geometry, camera_geometry)


if __name__ == "__main__":
    main()
