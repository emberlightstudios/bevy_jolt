// extern "C" shim over Jolt Physics for bevy_jolt.
//
// The entry points are split by subsystem across the .cpp files in this
// directory; this header is their shared surface: Jolt includes, FFI caps,
// the collision filters, and BJoltWorld itself.
//
// Jolt has no C ABI, so each entry point wraps one Jolt operation and
// flattens its types: Vec3/Quat cross as floats, bodies and constraints as
// uint32_t ids, and every C++ object stays on this side. Safe wrappers live
// in bevy_jolt; the matching declarations are in jolt_sys/src/lib.rs and
// must stay in sync with the signatures here.
//
// Conventions:
// - Jolt ids are index+sequence numbers (GetIndexAndSequenceNumber); 0 means
//   failure. Registry-backed ids (constraints, characters, ragdolls, soft
//   settings) are 1-based, nulled on removal, and never reused.
// - enum-like arguments are uint8_t, with the values documented next to the
//   matching declaration in jolt_sys/src/lib.rs.
// - out arrays are caller-owned; writes cap at the given capacity.

#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>

#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Character/Character.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>

#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>

#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/GearConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PathConstraint.h>
#include <Jolt/Physics/Constraints/PathConstraintPathHermite.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/PulleyConstraint.h>
#include <Jolt/Physics/Constraints/RackAndPinionConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>

#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Skeleton/Skeleton.h>

#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>

#include <Jolt/Physics/Vehicle/MotorcycleController.h>
#include <Jolt/Physics/Vehicle/TrackedVehicleController.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>

#include <cstdint>
#include <thread>
#include <vector>

JPH_SUPPRESS_WARNINGS
using namespace JPH;

// --------------------------------------------------------------------------
// FFI constants and shared helpers
// --------------------------------------------------------------------------

// Largest object-layer count the table filters support. Jolt itself allows
// up to 65536 object layers, but each object layer gets its own broadphase
// bucket here, and buckets are separate trees: keep this small.
static constexpr uint MAX_OBJECT_LAYERS = 16;

// Caps for the FFI fixed-size arrays: 8 wheels, 4 differentials, 2 anti-roll
// bars, 8+8 gears, 8 knots per friction/torque curve, 16 Hermite path points.
// Must match the MAX_* mirrors in jolt_sys/src/lib.rs.
static constexpr int BJOLT_MAX_VEHICLE_WHEELS = 8;
static constexpr int BJOLT_MAX_VEHICLE_DIFFS = 4;
static constexpr int BJOLT_MAX_VEHICLE_ROLLBARS = 2;
static constexpr int BJOLT_MAX_VEHICLE_GEARS = 8;
static constexpr int BJOLT_MAX_CURVE_POINTS = 8;
static constexpr int BJOLT_MAX_PATH_POINTS = 16;

// Joint anchor frame: 0 = world, anything else = local to each body's
// center of mass. Matches JOINT_SPACE_* in src/lib.rs.
static inline EConstraintSpace bjolt_decode_joint_space(uint8_t joint_space)
{
	return joint_space == 0 ? EConstraintSpace::WorldSpace : EConstraintSpace::LocalToBodyCOM;
}

// --------------------------------------------------------------------------
// Collision layers
// --------------------------------------------------------------------------

// Collision yes/no answers, owned by Rust and copied in at world creation.
// collide_pairs[a][b] answers "can object layer a hit object layer b?".
// Rust always writes it symmetric, so only one triangle is ever read.
// Entries are bytes (0/1), never C++ bool: Rust bool layout is unspecified.
struct BevyJoltCollisionTable {
	uint layer_count = 0;
	uint8_t collide_pairs[MAX_OBJECT_LAYERS][MAX_OBJECT_LAYERS] = {};
};

class BevyJoltBroadPhaseLayerInterface final : public BroadPhaseLayerInterface {
public:
	void SetLayerCount(uint inCount) { layer_count = inCount; }

	uint GetNumBroadPhaseLayers() const override { return layer_count; }

	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override
	{
		JPH_ASSERT(inLayer < layer_count);
		return BroadPhaseLayer((BroadPhaseLayer::Type)inLayer);
	}

private:
	uint layer_count = 0;
};

class BevyJoltObjectVsBroadPhaseLayerFilter final : public ObjectVsBroadPhaseLayerFilter {
public:
	void SetTable(const BevyJoltCollisionTable *inTable) { table = inTable; }

	bool ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2) const override
	{
		uint layer2 = inLayer2.GetValue();
		if (inLayer1 >= table->layer_count || layer2 >= table->layer_count)
			return false;
		return table->collide_pairs[inLayer1][layer2];
	}

private:
	const BevyJoltCollisionTable *table = nullptr;
};

class BevyJoltObjectLayerPairFilter final : public ObjectLayerPairFilter {
public:
	void SetTable(const BevyJoltCollisionTable *inTable) { table = inTable; }

	bool ShouldCollide(ObjectLayer inObject1, ObjectLayer inObject2) const override
	{
		if (inObject1 >= table->layer_count || inObject2 >= table->layer_count)
			return false;
		return table->collide_pairs[inObject1][inObject2];
	}

private:
	const BevyJoltCollisionTable *table = nullptr;
};

// Contact and activation listeners are defined in world.cpp; the world only
// stores pointers to them.
class BevyJoltContactListener;
class BevyJoltActivationListener;

// --------------------------------------------------------------------------
// World state
// --------------------------------------------------------------------------

// One world owns the PhysicsSystem plus every registry Rust addresses by id.
struct BJoltWorld {
	// Declared first: filters below borrow it, members destroy in reverse
	// order so the table outlives every PhysicsSystem query.
	BevyJoltCollisionTable collision_table;
	BevyJoltBroadPhaseLayerInterface broad_phase_interface;
	BevyJoltObjectVsBroadPhaseLayerFilter object_vs_broad_phase_filter;
	BevyJoltObjectLayerPairFilter object_pair_filter;
	TempAllocatorImpl *temp_allocator = nullptr;
	// Budgets for the guard below: set once at creation, read at every
	// create site. Jolt never grows the pool, so this is the final word.
	uint32_t max_bodies = 0;
	uint32_t max_body_pairs = 0;
	uint32_t max_contact_constraints = 0;
	JobSystemThreadPool *job_system = nullptr;
	PhysicsSystem *physics_system = nullptr;
	// Constraint registry: ids handed to Rust are 1-based indices.
	// Entries are nulled on removal but never reused, so ids stay stable.
	// Ref keeps each live constraint alive if Jolt releases its own ref.
	std::vector<Ref<Constraint>> constraint_registry;
	// Character registry: same 1-based id scheme. CharacterVirtual is a
	// RefTarget, so Ref keeps each live character alive; destroyed slots
	// hold null and are never reused.
	std::vector<Ref<CharacterVirtual>> character_registry;
	// Object layer per character slot (Jolt characters carry no layer
	// themselves; the movement/teleport/stance filters need it).
	std::vector<ObjectLayer> character_layers;
	// Rigid character registry: same 1-based id scheme. Character owns a
	// real body in the physics system; destroyed slots null out and never
	// recycle.
	std::vector<Ref<Character>> rigid_character_registry;
	// Ragdoll registry: live `Ragdoll` per slot, 1-based Rust ids. `Ref`
	// keeps each ragdoll alive; destroyed slots hold null and are never
	// reused, so ids stay stable for the world's lifetime.
	std::vector<Ref<Ragdoll>> ragdoll_registry;
	// Contact + sensor event queues: the listener records raw body ids
	// during the step (no Bevy access under solver locks); Rust drains them
	// after the step and resolves entities itself.
	BevyJoltContactListener *contact_listener = nullptr;
	// Sleep/wake transitions, same record-then-drain rule.
	BevyJoltActivationListener *activation_listener = nullptr;
};

// Body-budget guard: Jolt hands back a null body with no message when the
// pool is dry, which used to surface as a bare assert pages away. Every
// create site calls this first so the log names the limit and the fix.
inline bool bjolt_bodies_available(BJoltWorld *world)
{
	uint32_t live_bodies = world->physics_system->GetNumBodies();
	if (live_bodies < world->max_bodies)
		return true;
	fprintf(stderr,
		"[bevy_jolt] out of Jolt bodies: %u live of %u max. "
		"Raise the world budget (max bodies) and retry.\n",
		live_bodies, world->max_bodies);
	return false;
}

// Files the constraint and returns its 1-based Rust id.
inline uint32_t bjolt_register_constraint(BJoltWorld *world, Constraint *constraint)
{
	world->physics_system->AddConstraint(constraint);
	world->constraint_registry.push_back(constraint);
	return (uint32_t)world->constraint_registry.size();
}
