//! Gear Joint: two round discs hang off pivot posts, rotations coupled 2:1.
//! Disc1 is driven directly with an angular velocity; the gear drags disc2
//! along at twice the rate, counter-rotating. Both discs also get a hinge
//! each, which the gear needs as reference.
use bevy::prelude::*;

use bevy_jolt::{
    JointSpace, JoltAngularVelocity, JoltBody, JoltDebugPlugin, JoltJoint, JoltPlugin, JoltShape,
};

const DISC1_POS: Vec3 = Vec3::new(-0.65, 3.0, 0.0);
const DISC2_POS: Vec3 = Vec3::new(0.65, 3.0, 0.0);
const DISC1_RADIUS: f32 = 0.8;
const DISC2_RADIUS: f32 = 0.4;
const DRIVE_RATE: f32 = 2.0;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(JoltPlugin::new().with_physics_hz(60.0))
        .add_plugins(JoltDebugPlugin)
        .add_systems(Startup, spawn_scene)
        .run();
}

fn spawn_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // Camera: face-on, 5 m out at 5.5 m up, looking at the discs.
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(0.0, 5.5, 5.0).looking_at(Vec3::new(0.0, 3.0, 0.0), Dir3::Y),
    ));
    // Directional light.
    commands.spawn((
        DirectionalLight {
            illuminance: 3000.0,
            ..default()
        },
        Transform::from_xyz(4.0, 8.0, 6.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    // Floor: 200 x 2 x 200 m fixed slab.
    let floor = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(200.0, 2.0, 200.0))),
            MeshMaterial3d(materials.add(Color::srgb(0.35, 0.35, 0.38))),
            Transform::from_xyz(0.0, -1.0, 0.0),
            JoltBody::fixed(0),
            JoltShape::box_shape(Vec3::new(100.0, 1.0, 100.0)),
        ))
        .id();
    // On-screen title.
    commands.spawn((
        Text::new("Gear Constraint"),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(12.0),
            left: Val::Px(16.0),
            ..default()
        },
    ));

    // Face-on discs: tip both physics and mesh 90° about X so the cylinder
    // axis (Y) points at the camera (Z). Spawn rotation now reaches the
    // physics body, so both stay tipped. Hinges, gear, and drive all run on
    // Z to match the tipped axis.
    let face_rotation = Quat::from_rotation_x(core::f32::consts::FRAC_PI_2);
    let disc1_mesh = meshes.add(Cylinder::new(DISC1_RADIUS, 0.15));
    let disc1_face = materials.add(Color::srgb(0.8, 0.7, 0.2));
    // Disc 1: large driven disc hanging off hinge 1.
    let disc1 = commands
        .spawn((
            Transform::from_translation(DISC1_POS).with_rotation(face_rotation),
            JoltBody::dynamic(0),
            JoltShape::cylinder(0.075, DISC1_RADIUS),
            JoltAngularVelocity {
                angular_velocity: Vec3::Z * DRIVE_RATE,
            },
            Mesh3d(disc1_mesh),
            MeshMaterial3d(disc1_face),
            // Spoke near the rim, sitting just off the front face (local +Y
            // is the disc axis: the tipped body maps it toward the camera).
            children![(
                Mesh3d(meshes.add(Cuboid::new(0.18, 0.12, 0.18))),
                MeshMaterial3d(materials.add(Color::srgb(0.9, 0.15, 0.15))),
                Transform::from_xyz(DISC1_RADIUS * 0.6, 0.14, 0.0),
            )],
        ))
        .id();
    let disc2_mesh = meshes.add(Cylinder::new(DISC2_RADIUS, 0.15));
    let disc2_face = materials.add(Color::srgb(0.2, 0.7, 0.8));
    // Disc 2: small disc gear-coupled to disc 1 at 2:1.
    let disc2 = commands
        .spawn((
            Transform::from_translation(DISC2_POS).with_rotation(face_rotation),
            JoltBody::dynamic(0),
            JoltShape::cylinder(0.075, DISC2_RADIUS),
            Mesh3d(disc2_mesh),
            MeshMaterial3d(disc2_face),
            children![(
                Mesh3d(meshes.add(Cuboid::new(0.14, 0.12, 0.14))),
                MeshMaterial3d(materials.add(Color::srgb(0.15, 0.9, 0.3))),
                Transform::from_xyz(DISC2_RADIUS * 0.6, 0.14, 0.0),
            )],
        ))
        .id();
    // Hinge 1: pins disc 1 to the floor at its hub.
    let hinge1 = commands
        .spawn(JoltJoint::hinge(
            floor,
            disc1,
            DISC1_POS,
            Dir3::Z,
            Dir3::X,
            Dir3::Z,
            Dir3::X,
            JointSpace::World,
        ))
        .id();
    // Hinge 2: pins disc 2 to the floor at its hub.
    let hinge2 = commands
        .spawn(JoltJoint::hinge(
            floor,
            disc2,
            DISC2_POS,
            Dir3::Z,
            Dir3::X,
            Dir3::Z,
            Dir3::X,
            JointSpace::World,
        ))
        .id();
    // Gear joint: couples disc 1 to disc 2 at a 2:1 ratio.
    commands.spawn(JoltJoint::gear(
        disc1,
        disc2,
        Dir3::Z,
        2.0,
        hinge1,
        hinge2,
        JointSpace::World,
    ));
}
