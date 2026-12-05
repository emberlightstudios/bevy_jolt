//! Path (track) joints: six carts ride the same looping oval Hermite
//! spline, one per [`PathRotation`] mode, staggered around the track.
//! Waypoints become knots via `path_knots_from_waypoints`
//! (central-difference tangents, up normals).

use bevy::prelude::*;
use bevy_jolt::{
    JointMotor, JointSpace, JoltBody, JoltDebugPlugin, JoltJoint, JoltJointId, JoltMotorDrive,
    JoltPlugin, JoltShape, PathRotation,
};

/// Oval waypoints (x/z plane) lifted to cart height: the Hermite builder
/// turns these into spline knots. `looping` closes the track.
const WAYPOINTS: [Vec3; 6] = [
    Vec3::new(-3.0, 3.5, 0.0),
    Vec3::new(-1.5, 3.5, 1.5),
    Vec3::new(1.5, 3.5, 1.5),
    Vec3::new(3.0, 3.5, 0.0),
    Vec3::new(1.5, 3.5, -1.5),
    Vec3::new(-1.5, 3.5, -1.5),
];

/// One cart per rotation mode: label, mode, and tint. Stagger index spaces
/// them around the loop so they don't pile up.
const CARTS: [(&str, PathRotation, Color); 6] = [
    ("free", PathRotation::Free, Color::srgb(0.7, 0.3, 0.9)),
    (
        "tangent",
        PathRotation::AroundTangent,
        Color::srgb(0.9, 0.5, 0.2),
    ),
    (
        "normal",
        PathRotation::AroundNormal,
        Color::srgb(0.2, 0.7, 0.9),
    ),
    (
        "binormal",
        PathRotation::AroundBinormal,
        Color::srgb(0.3, 0.9, 0.4),
    ),
    ("to-path", PathRotation::ToPath, Color::srgb(0.9, 0.9, 0.3)),
    (
        "full",
        PathRotation::FullyConstrained,
        Color::srgb(0.9, 0.3, 0.4),
    ),
];

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(JoltPlugin::new().with_physics_hz(60.0))
        .add_plugins(JoltDebugPlugin)
        .add_systems(Startup, spawn_scene)
        .add_systems(PostUpdate, draw_track)
        .run();
}

#[derive(Resource)]
struct Demo {
    joints: Vec<Entity>,
}
fn spawn_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // Camera: looks down on the oval track from 10 m up and 10 m back.
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(0.0, 10.5, 10.0).looking_at(Vec3::new(0.0, 3.0, 0.0), Dir3::Y),
    ));
    // Directional light: key light from over the camera's shoulder.
    commands.spawn((
        DirectionalLight {
            illuminance: 3000.0,
            ..default()
        },
        Transform::from_xyz(4.0, 8.0, 6.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    // Floor: 200 x 2 x 200 m fixed slab.
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(200.0, 2.0, 200.0))),
        MeshMaterial3d(materials.add(Color::srgb(0.35, 0.35, 0.38))),
        Transform::from_xyz(0.0, -1.0, 0.0),
        JoltBody::fixed(0),
        JoltShape::box_shape(Vec3::new(100.0, 1.0, 100.0)),
    ));
    // HUD: on-screen label naming the demo.
    commands.spawn((
        Text::new("Path Constraint"),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(12.0),
            left: Val::Px(16.0),
            ..default()
        },
    ));

    // Anchor defines the path-local frame but must not sit on the track:
    // carts would collide with it at the seam. Park it inside the oval.
    let anchor = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(0.4, 0.4, 0.4))),
            MeshMaterial3d(materials.add(Color::srgb(0.5, 0.5, 0.55))),
            Transform::from_xyz(0.0, 3.5, 0.0),
            JoltBody::fixed(0),
            JoltShape::box_shape(Vec3::splat(0.2)),
        ))
        .id();
    // One cart per rotation mode, staggered one waypoint apart so they
    // spread around the loop instead of stacking at the start.
    let cart_mesh = meshes.add(Cuboid::new(0.7, 0.7, 0.7));
    let mut joints = Vec::with_capacity(CARTS.len());
    for (cart_index, (_, cart_rotation, cart_color)) in CARTS.iter().enumerate() {
        let start_position = WAYPOINTS[cart_index % WAYPOINTS.len()];
        let cart = commands
            .spawn((
                Mesh3d(cart_mesh.clone()),
                MeshMaterial3d(materials.add(*cart_color)),
                Transform::from_translation(start_position),
                JoltBody::dynamic(0),
                JoltShape::box_shape(Vec3::splat(0.35)),
            ))
            .id();
        joints.push(
            commands
                .spawn((
                    JoltJoint::path_waypoints(
                        anchor,
                        cart,
                        &WAYPOINTS,
                        true,
                        JointMotor {
                            frequency_hz: 8.0,
                            damping: 1.0,
                            force_limit: 1.0e6,
                        },
                        *cart_rotation,
                        JointSpace::World,
                    ),
                    JoltMotorDrive(2.0),
                ))
                .id(),
        );
    }
    commands.insert_resource(Demo { joints });
}

fn draw_track(demo: Res<Demo>, joint_query: Query<(), With<JoltJointId>>, mut gizmos: Gizmos) {
    if demo
        .joints
        .iter()
        .all(|joint| joint_query.get(*joint).is_err())
    {
        return;
    }
    for i in 0..WAYPOINTS.len() {
        let from = WAYPOINTS[i];
        let to = WAYPOINTS[(i + 1) % WAYPOINTS.len()];
        gizmos.line(from, to, Color::srgb(0.8, 0.5, 1.0));
    }
}
