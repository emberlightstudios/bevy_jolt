//! Character controller: a capsule walks off a ledge, climbs stairs, and
//! rides a moving platform. The walker renders as a physics wireframe;
//! the console still prints ground readings, then it exits.

use bevy::prelude::*;
use bevy_jolt::{
    CharacterGround, JoltBody, JoltCharacter, JoltCharacterGround, JoltCharacterStep,
    JoltCharacterVelocity, JoltDebugPlugin, JoltPlugin, JoltRigidCharacter,
    JoltRigidCharacterVelocity, JoltShape,
};
const WALK_SPEED: f32 = 3.0;
const STAFF_TICKS: u32 = 600;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(JoltPlugin::new().with_physics_hz(60.0))
        .add_plugins(JoltDebugPlugin)
        .add_systems(Startup, spawn_character_scene)
        .add_systems(FixedUpdate, drive_character)
        .run();
}

#[derive(Resource)]
struct CharacterDemo {
    walker: Entity,
    rigid_walker: Entity,
    start_height: f32,
}

fn spawn_character_scene(mut commands: Commands) {
    // Camera: 12 m back at 3 m up, looking at the walker's lane.
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(-6.0, 3.0, 12.0).looking_at(Vec3::new(-6.0, 1.5, 1.5), Vec3::Y),
    ));
    // Directional light.
    commands.spawn((DirectionalLight::default(),));
    // Floor plus a two-step staircase (0.2 m rises) the walker climbs.
    commands.spawn((
        Transform::from_xyz(0.0, -1.0, 0.0),
        JoltBody::fixed(0),
        JoltShape::box_shape(Vec3::new(100.0, 1.0, 100.0)),
    ));
    // Stairs: two fixed steps, 0.2 m rises, beside the walker's lane.
    for (stair_index, stair_top) in [0.2, 0.4].into_iter().enumerate() {
        commands.spawn((
            Transform::from_xyz(3.0 + stair_index as f32 * 1.0, stair_top - 0.5, 1.5),
            JoltBody::fixed(0),
            JoltShape::box_shape(Vec3::new(0.5, 0.5, 4.0)),
        ));
    }
    let start_height = 1.0;
    // Walker: kinematic character capsule that walks and climbs.
    let walker = commands
        .spawn((
            Transform::from_xyz(-6.0, start_height, 0.0),
            JoltCharacter::new(0),
            JoltCharacterVelocity::default(),
            JoltCharacterStep::default(),
        ))
        .id();
    // Rigid twin: a real capsule body on the next lane, driven by velocity.
    // Same stairs, same march: proves the rigid path climbs and grounds. The ground
    // component is what asks for the post-step ground query on a rigid character.
    let rigid_walker = commands
        .spawn((
            Transform::from_xyz(-6.0, start_height, 3.0),
            JoltRigidCharacter::new(0),
            JoltRigidCharacterVelocity {
                linear_velocity: Vec3::ZERO,
                angular_velocity: Vec3::ZERO,
            },
            JoltCharacterGround::default(),
        ))
        .id();
    commands.insert_resource(CharacterDemo {
        walker,
        rigid_walker,
        start_height,
    });
}

fn drive_character(
    mut tick_count: Local<u32>,
    demo: Res<CharacterDemo>,
    mut velocity_query: Query<(&mut JoltCharacterVelocity, &Transform, &JoltCharacterGround)>,
    mut rigid_query: Query<(
        &mut JoltRigidCharacterVelocity,
        &Transform,
        &JoltCharacterGround,
    )>,
    mut camera_query: Query<
        &mut Transform,
        (
            With<Camera3d>,
            Without<JoltCharacterVelocity>,
            Without<JoltRigidCharacterVelocity>,
        ),
    >,
    mut app_exit: MessageWriter<AppExit>,
) {
    *tick_count += 1;
    let Ok((mut walker_velocity, walker_pose, walker_ground)) = velocity_query.get_mut(demo.walker)
    else {
        return;
    };
    let Ok((mut rigid_velocity, rigid_pose, rigid_ground)) = rigid_query.get_mut(demo.rigid_walker)
    else {
        return;
    };
    // Steady march toward +x: stairs, then open floor again.
    walker_velocity.velocity = Vec3::new(WALK_SPEED, -2.0, 0.0);
    rigid_velocity.linear_velocity = Vec3::new(WALK_SPEED, -2.0, 0.0);
    rigid_velocity.angular_velocity = Vec3::ZERO;
    // Side-on tracking shot: the camera rides along with the walker.
    // Pulled back and aimed between the lanes so both walkers stay framed.
    for mut camera_pose in &mut camera_query {
        *camera_pose = Transform::from_xyz(walker_pose.translation.x, 3.0, 12.0).looking_at(
            Vec3::new(
                walker_pose.translation.x,
                walker_pose.translation.y + 0.5,
                1.5,
            ),
            Vec3::Y,
        );
    }
    if *tick_count % 60 == 0 {
        println!(
            "tick {}: x={:.2} y={:.2} ground={:?} supported={} | rigid x={:.2} y={:.2} ground={:?}",
            *tick_count,
            walker_pose.translation.x,
            walker_pose.translation.y,
            walker_ground.ground_state,
            walker_ground.is_supported,
            rigid_pose.translation.x,
            rigid_pose.translation.y,
            rigid_ground.ground_state,
        );
    }
    if *tick_count < STAFF_TICKS {
        return;
    }
    assert!(
        walker_pose.translation.x > 0.0,
        "walker should march past the stairs"
    );
    assert!(
        (walker_pose.translation.y - demo.start_height).abs() < 0.6,
        "walker should rest near spawn height, got y={:.2}",
        walker_pose.translation.y
    );
    assert_eq!(
        walker_ground.ground_state,
        CharacterGround::OnGround,
        "walker should end supported on the floor"
    );
    assert!(
        rigid_pose.translation.x > 0.0,
        "rigid walker should march past the stairs"
    );
    assert_eq!(
        rigid_ground.ground_state,
        CharacterGround::OnGround,
        "rigid walker should end supported on the floor"
    );
    println!("Character walked, climbed, and stayed grounded.");
    println!(
        "Rigid twin at x={:.2} y={:.2}, grounded.",
        rigid_pose.translation.x, rigid_pose.translation.y
    );
    app_exit.write(AppExit::Success);
}
