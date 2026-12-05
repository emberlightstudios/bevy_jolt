// Compound pieces built from primitive JoltShapes: the constructor flattens
// `(shape, offset)` and `(shape, offset, rotation)` into CompoundPart data.
// No App or physics world needed.
use bevy::prelude::*;
use bevy_jolt::{CompoundGeometry, CompoundPart, JoltShape, PhysicsShape};

fn compound_parts(shape: &JoltShape) -> &[CompoundPart] {
    match &*shape.0 {
        PhysicsShape::Compound { compound_parts } => compound_parts,
        other => panic!("expected a compound shape, got {other:?}"),
    }
}

#[test]
fn compound_of_flattens_primitives_and_offsets() {
    let shape = JoltShape::compound_of([
        (
            JoltShape::box_shape(Vec3::new(0.8, 0.05, 0.5)),
            Vec3::new(0.0, 0.75, 0.0),
        ),
        (JoltShape::sphere(0.2), -Vec3::Y),
        (JoltShape::capsule(0.4, 0.05), Vec3::ZERO),
    ]);
    let parts = compound_parts(&shape);
    assert_eq!(parts.len(), 3);
    assert!(matches!(
        parts[0].part_geometry,
        CompoundGeometry::Box { part_half_extents }
            if part_half_extents == Vec3::new(0.8, 0.05, 0.5)
    ));
    assert_eq!(parts[0].part_offset, Vec3::new(0.0, 0.75, 0.0));
    assert_eq!(parts[0].part_rotation, Quat::IDENTITY);
    assert!(matches!(
        parts[1].part_geometry,
        CompoundGeometry::Sphere { part_radius } if part_radius == 0.2
    ));
    assert_eq!(parts[1].part_offset, -Vec3::Y);
    assert!(matches!(
        parts[2].part_geometry,
        CompoundGeometry::Capsule {
            part_half_height,
            part_radius
        } if part_half_height == 0.4 && part_radius == 0.05
    ));
}

#[test]
fn compound_of_carries_piece_rotation() {
    let rotation = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    let shape = JoltShape::compound_of([(
        JoltShape::box_shape(Vec3::new(0.1, 0.2, 0.3)),
        Vec3::X,
        rotation,
    )]);
    let parts = compound_parts(&shape);
    assert_eq!(parts.len(), 1);
    assert_eq!(parts[0].part_offset, Vec3::X);
    assert_eq!(parts[0].part_rotation, rotation);
}

#[test]
#[should_panic(expected = "must be a box, sphere or capsule")]
fn compound_of_rejects_a_hull_piece() {
    let _ = JoltShape::compound_of([(
        JoltShape::hull(vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]),
        Vec3::ZERO,
    )]);
}
