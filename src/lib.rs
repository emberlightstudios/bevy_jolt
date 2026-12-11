//! Safe Bevy integration for Jolt Physics.
//!
//! Raw FFI lives in `jolt_sys`. This crate owns world lifetime, the safe
//! body API, and the Bevy schedule wiring. New subsystems (character,
//! vehicle, soft body, ...) get their own modules.

mod body_forces;
mod body_sync;
mod buoyancy;
mod character;
mod contact_events;
mod debug_draw;
mod joint_sync;
mod physics_world;
mod plugin;
mod ragdoll;
mod soft_body;
mod spatial_queries;
mod vehicle;
pub use crate::body_forces::{
    JoltAngularForce, JoltAngularVelocity, JoltCcd, JoltDamping, JoltDensity, JoltFriction,
    JoltGravity, JoltImpulse, JoltKinematicTarget, JoltLinearForce, JoltLinearVelocity,
    JoltRestitution, JoltSleeping, JoltTeleport,
};
pub use crate::body_sync::{
    apply_pending_disables, bake_jolt_disabled, remove_jolt_disabled, CompoundPiece, JoltBody,
    JoltBodyId, JoltDisabled, JoltMotion, JoltShape, PreviousBodyTransform,
};
pub use crate::buoyancy::{JoltBuoyant, JoltWater};
pub use crate::character::{
    CharacterGround, JoltCharacter, JoltCharacterGround, JoltCharacterId, JoltCharacterStep,
    JoltCharacterTeleport, JoltCharacterVelocity, JoltRigidCharacter, JoltRigidCharacterId,
    JoltRigidCharacterImpulse, JoltRigidCharacterPush, JoltRigidCharacterTeleport,
    JoltRigidCharacterVelocity,
};
pub use crate::contact_events::{
    JoltContactAdded, JoltContactRemoved, JoltSensor, MAX_CONTACT_EVENTS,
};
pub use crate::debug_draw::JoltDebugPlugin;
pub use crate::joint_sync::{
    path_knots_from_waypoints, PathKnot, PathRotation, SixDofAxis, SixDofFrame, SixDofLimits,
    MAX_PATH_KNOTS,
};
pub use crate::joint_sync::{JointKind, JointMotor, JoltJoint, JoltJointId, JoltMotorDrive};
pub use crate::physics_world::{
    BodyMotion, BodySnapshot, CharacterDofs, CollisionLayers, CompoundGeometry, CompoundPart,
    JointSpace, JoltWorld, JoltWorldBudgets, PhysicsShape, SoftBendType, SoftBodyConfig,
    VehicleWheelPose,
};
pub use crate::plugin::{
    step_physics_world, JoltCollisionLayers, JoltPhysicsWorld, JoltPlugin, JoltStartupBudgets,
    JoltStartupGravity, JoltStep, JoltStepConfig,
};
pub use crate::ragdoll::{
    JoltRagdoll, JoltRagdollHandle, JoltRagdollParts, RagdollDriveAxis, RagdollJoint, RagdollPart,
    RagdollPartBody, RagdollShape,
};
pub use crate::soft_body::{
    JoltSoftBodyConfig, JoltSoftBodyId, JoltSoftBodyMesh, JoltSoftSharedSettings,
};
pub use crate::spatial_queries::{OverlapHit, QueryProbe, RayHit, MAX_QUERY_HITS};
pub use crate::vehicle::{
    CurveKnot, JoltTrackedDrive, JoltVehicleDrive, JoltVehicleId, JoltVehicleShift,
    VehicleDifferential, VehicleEngine, VehicleKind, VehicleLean, VehicleRollBar, VehicleSpec,
    VehicleTrack, VehicleTransmission, VehicleWheel, STOCK_ENGINE_TORQUE, STOCK_TIRE_LATERAL,
    STOCK_TIRE_LONGITUDINAL,
};
pub use jolt_sys::MAX_OBJECT_LAYERS;

/// Everyday types: spawning, driving, and stepping. One import covers the
/// common case; reach past it for vehicles, ragdolls, soft bodies, and
/// spatial queries.
pub mod prelude {
    pub use crate::body_forces::{
        JoltAngularForce, JoltAngularVelocity, JoltCcd, JoltDamping, JoltDensity, JoltFriction,
        JoltGravity, JoltImpulse, JoltKinematicTarget, JoltLinearForce, JoltLinearVelocity,
        JoltRestitution, JoltSleeping, JoltTeleport,
    };
    pub use crate::body_sync::{JoltBody, JoltBodyId, JoltDisabled, JoltMotion, JoltShape};
    pub use crate::buoyancy::{JoltBuoyant, JoltWater};
    pub use crate::character::{
        CharacterGround, JoltCharacter, JoltCharacterGround, JoltCharacterTeleport,
        JoltCharacterVelocity, JoltRigidCharacter, JoltRigidCharacterTeleport,
        JoltRigidCharacterVelocity,
    };
    pub use crate::contact_events::{JoltContactAdded, JoltContactRemoved, JoltSensor};
    pub use crate::debug_draw::JoltDebugPlugin;
    pub use crate::joint_sync::{JointKind, JointMotor, JoltJoint, JoltMotorDrive};
    pub use crate::physics_world::{BodySnapshot, CollisionLayers, JoltWorldBudgets};
    pub use crate::plugin::{JoltPhysicsWorld, JoltPlugin, JoltStep};
    pub use crate::ragdoll::{JoltRagdoll, JoltRagdollParts, RagdollDriveAxis};
    pub use crate::soft_body::JoltSoftBodyConfig;
    pub use crate::spatial_queries::{QueryProbe, RayHit};
    pub use crate::vehicle::{JoltTrackedDrive, JoltVehicleDrive};
}
