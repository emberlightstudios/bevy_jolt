//! Distance (rope) joint: a ball tethered to an anchor stays in its length
//! band. Re-kicked every 10s so the swing loops.

use bevy::prelude::*;
use bevy_jolt::{
    JointSpace, JoltBody, JoltDebugPlugin, JoltImpulse, JoltJoint, JoltJointId, JoltPlugin,
    JoltShape,
};

const ANCHOR: Vec3 = Vec3::new(0.0, 5.0, 0.0);
const BALL_SPAWN: Vec3 = Vec3::new(1.2, 3.4, 0.0);
const KICK_EVERY_N_TICKS: u32 = 300;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(JoltPlugin::new().with_physics_hz(60.0))
        .add_plugins(JoltDebugPlugin)
        .add_systems(Startup, spawn_scene)
        .add_systems(FixedUpdate, kick_ball)
        .add_systems(PostUpdate, draw_link)
        .run();
}

#[derive(Resource)]
struct Demo {
    anchor: Entity,
    ball: Entity,
    joint: Entity,
    kick_in: u32,
}

fn spawn_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // Camera: 10 m out at 3.5 m up, looking at the anchor.
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(0.0, 3.5, 10.0).looking_at(Vec3::new(0.0, 3.0, 0.0), Dir3::Y),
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
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(200.0, 2.0, 200.0))),
        MeshMaterial3d(materials.add(Color::srgb(0.35, 0.35, 0.38))),
        Transform::from_xyz(0.0, -1.0, 0.0),
        JoltBody::fixed(0),
        JoltShape::box_shape(Vec3::new(100.0, 1.0, 100.0)),
    ));
    // On-screen title.
    commands.spawn((
        Text::new("distance (rope)"),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(12.0),
            left: Val::Px(16.0),
            ..default()
        },
    ));

    // Anchor: fixed 0.4 m cube the bob hangs from.
    let anchor = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(0.4, 0.4, 0.4))),
            MeshMaterial3d(materials.add(Color::srgb(0.5, 0.5, 0.55))),
            Transform::from_translation(ANCHOR),
            JoltBody::fixed(0),
            JoltShape::box_shape(Vec3::splat(0.2)),
        ))
        .id();
    // Bob: dynamic sphere on the distance joint.
    let ball = commands
        .spawn((
            Mesh3d(meshes.add(Sphere::new(0.3))),
            MeshMaterial3d(materials.add(Color::srgb(0.9, 0.5, 0.15))),
            Transform::from_translation(BALL_SPAWN),
            JoltBody::dynamic(0),
            JoltShape::sphere(0.3),
        ))
        .id();
    // Distance joint: tethers the bob to the anchor within 2.5 m.
    let joint = commands
        .spawn(JoltJoint::distance(
            anchor,
            ball,
            ANCHOR,
            BALL_SPAWN,
            0.0,
            2.5,
            JointSpace::World,
        ))
        .id();
    commands.insert_resource(Demo {
        anchor,
        ball,
        joint,
        kick_in: KICK_EVERY_N_TICKS,
    });
}

fn kick_ball(
    mut demo: ResMut<Demo>,
    joint_query: Query<(), With<JoltJointId>>,
    mut commands: Commands,
) {
    if joint_query.get(demo.joint).is_err() {
        return;
    }
    demo.kick_in = demo.kick_in.saturating_sub(1);
    if demo.kick_in == 0 {
        commands.trigger(JoltImpulse::linear(demo.ball, Vec3::new(0.0, 2000.0, 0.0)));
        demo.kick_in = KICK_EVERY_N_TICKS;
        println!("kicked the ball");
    }
}

fn draw_link(
    demo: Res<Demo>,
    transform_query: Query<&Transform>,
    joint_query: Query<(), With<JoltJointId>>,
    mut gizmos: Gizmos,
) {
    if joint_query.get(demo.joint).is_err() {
        return;
    }
    let (Ok(anchor), Ok(ball)) = (
        transform_query.get(demo.anchor),
        transform_query.get(demo.ball),
    ) else {
        return;
    };
    gizmos.line(
        anchor.translation,
        ball.translation,
        Color::srgb(1.0, 0.9, 0.2),
    );
}
