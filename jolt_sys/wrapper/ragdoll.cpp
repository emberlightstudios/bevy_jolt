// Ragdolls: RagdollSettings build, creation, drives.

#include "internal.h"

extern "C" {

// --------------------------------------------------------------------------
// Ragdolls
// --------------------------------------------------------------------------

// Ragdoll creation through Jolt's RagdollSettings: skeleton + per-part
// bodies with mass/inertia stabilization, constraint priorities, and
// parent-child no-collide handled inside Jolt instead of by hand.
// Parts are added parents-first (index < child); the joint index, part
// index, and collision subgroup are all the same number.
struct BJoltRagdollBuild {
	Ref<RagdollSettings> settings;
	Ref<Skeleton> skeleton;
};

BJoltRagdollBuild *bjolt_ragdoll_build_create()
{
	BJoltRagdollBuild *build = new BJoltRagdollBuild();
	build->skeleton = new Skeleton();
	build->settings = new RagdollSettings();
	build->settings->mSkeleton = build->skeleton;
	return build;
}

// Adds one ragdoll part. `shape_kind`: 0 = capsule (dims = cylinder
// half height, radius), 1 = box (dims = half extents), 2 = sphere
// (dims.x = radius). Position + quaternion pose the body origin.
// Returns the part index, or -1 when the shape is invalid.
int bjolt_ragdoll_build_add_part(BJoltRagdollBuild *build, int parent_index,
	uint8_t shape_kind, float dim_x, float dim_y, float dim_z,
	float pos_x, float pos_y, float pos_z,
	float rot_x, float rot_y, float rot_z, float rot_w,
	uint16_t object_layer, float density_kg_per_m3, uint8_t motion_type)
{
	if (build == nullptr)
		return -1;
	Shape::ShapeResult shape_result;
	switch (shape_kind)
	{
	case 1:
	{
		BoxShapeSettings box_settings(Vec3(dim_x, dim_y, dim_z));
		box_settings.mDensity = density_kg_per_m3;
		box_settings.SetEmbedded();
		shape_result = box_settings.Create();
		break;
	}
	case 2:
	{
		SphereShapeSettings sphere_settings(dim_x);
		sphere_settings.mDensity = density_kg_per_m3;
		sphere_settings.SetEmbedded();
		shape_result = sphere_settings.Create();
		break;
	}
	default:
	{
		CapsuleShapeSettings capsule_settings(dim_x, dim_y);
		capsule_settings.mDensity = density_kg_per_m3;
		capsule_settings.SetEmbedded();
		shape_result = capsule_settings.Create();
		break;
	}
	}
	if (shape_result.HasError())
		return -1;
	char joint_name[32];
	snprintf(joint_name, sizeof(joint_name), "part_%d", build->skeleton->GetJointCount());
	build->skeleton->AddJoint(joint_name, parent_index);
	RagdollSettings::Part part;
	part.SetShape(shape_result.Get());
	part.mPosition = RVec3(pos_x, pos_y, pos_z);
	part.mRotation = Quat(rot_x, rot_y, rot_z, rot_w);
	// 0 = static, 1 = kinematic (hitboxes), anything else = dynamic.
	part.mMotionType = motion_type == 0 ? EMotionType::Static :
		(motion_type == 1 ? EMotionType::Kinematic : EMotionType::Dynamic);
	part.mObjectLayer = object_layer;
	build->settings->mParts.push_back(part);
	return build->skeleton->GetJointCount() - 1;
}

// Hinge limit between a part and its parent: rotation about the hinge axis
// within [limits_min, limits_max] about `anchor` (world space). Per-side
// frames (`1` from the parent's seated rotation, `2` from the child's) so
// the seated pose reads zero — identical axes would pre-bend every joint
// whose bodies differ. Same conventions as bjolt_create_hinge_constraint.
bool bjolt_ragdoll_build_set_hinge(BJoltRagdollBuild *build, int part_index,
	float anchor_x, float anchor_y, float anchor_z,
	float hinge_axis1_x, float hinge_axis1_y, float hinge_axis1_z,
	float normal_axis1_x, float normal_axis1_y, float normal_axis1_z,
	float hinge_axis2_x, float hinge_axis2_y, float hinge_axis2_z,
	float normal_axis2_x, float normal_axis2_y, float normal_axis2_z,
	float limits_min, float limits_max)
{
	if (build == nullptr || part_index < 0 || part_index >= (int)build->settings->mParts.size())
		return false;
	Ref<HingeConstraintSettings> hinge = new HingeConstraintSettings();
	hinge->mSpace = EConstraintSpace::WorldSpace;
	hinge->mPoint1 = RVec3(anchor_x, anchor_y, anchor_z);
	hinge->mPoint2 = RVec3(anchor_x, anchor_y, anchor_z);
	hinge->mHingeAxis1 = Vec3(hinge_axis1_x, hinge_axis1_y, hinge_axis1_z);
	hinge->mNormalAxis1 = Vec3(normal_axis1_x, normal_axis1_y, normal_axis1_z);
	hinge->mHingeAxis2 = Vec3(hinge_axis2_x, hinge_axis2_y, hinge_axis2_z);
	hinge->mNormalAxis2 = Vec3(normal_axis2_x, normal_axis2_y, normal_axis2_z);
	hinge->mLimitsMin = limits_min;
	hinge->mLimitsMax = limits_max;
	// Motors start off: the drive call arms one axis at a time on demand.
	hinge->mMotorSettings = MotorSettings(ESpringMode::FrequencyAndDamping, 8.0f, 1.0f);
	hinge->mMotorSettings.SetTorqueLimit(1.0e6f);
	build->settings->mParts[part_index].mToParent = hinge;
	return true;
}

// Swing-twist limit between a part and its parent: cone swing about the
// twist axis plus bounded twist, about `anchor` (world space). Per-side
// frames like the hinge above. Same conventions as
// bjolt_create_swing_twist_constraint.
bool bjolt_ragdoll_build_set_swing_twist(BJoltRagdollBuild *build, int part_index,
	float anchor_x, float anchor_y, float anchor_z,
	float twist_axis1_x, float twist_axis1_y, float twist_axis1_z,
	float plane_axis1_x, float plane_axis1_y, float plane_axis1_z,
	float twist_axis2_x, float twist_axis2_y, float twist_axis2_z,
	float plane_axis2_x, float plane_axis2_y, float plane_axis2_z,
	float normal_half_cone_angle, float plane_half_cone_angle,
	float twist_min_angle, float twist_max_angle)
{
	if (build == nullptr || part_index < 0 || part_index >= (int)build->settings->mParts.size())
		return false;
	Ref<SwingTwistConstraintSettings> swing_twist = new SwingTwistConstraintSettings();
	swing_twist->mSpace = EConstraintSpace::WorldSpace;
	swing_twist->mPosition1 = RVec3(anchor_x, anchor_y, anchor_z);
	swing_twist->mPosition2 = RVec3(anchor_x, anchor_y, anchor_z);
	swing_twist->mTwistAxis1 = Vec3(twist_axis1_x, twist_axis1_y, twist_axis1_z);
	swing_twist->mPlaneAxis1 = Vec3(plane_axis1_x, plane_axis1_y, plane_axis1_z);
	swing_twist->mTwistAxis2 = Vec3(twist_axis2_x, twist_axis2_y, twist_axis2_z);
	swing_twist->mPlaneAxis2 = Vec3(plane_axis2_x, plane_axis2_y, plane_axis2_z);
	swing_twist->mNormalHalfConeAngle = normal_half_cone_angle;
	swing_twist->mPlaneHalfConeAngle = plane_half_cone_angle;
	swing_twist->mTwistMinAngle = twist_min_angle;
	swing_twist->mTwistMaxAngle = twist_max_angle;
	// Motors start off: the drive call arms swing or twist on demand.
	swing_twist->mSwingMotorSettings = MotorSettings(ESpringMode::FrequencyAndDamping, 8.0f, 1.0f);
	swing_twist->mSwingMotorSettings.SetTorqueLimit(1.0e6f);
	swing_twist->mTwistMotorSettings = MotorSettings(ESpringMode::FrequencyAndDamping, 8.0f, 1.0f);
	swing_twist->mTwistMotorSettings.SetTorqueLimit(1.0e6f);
	build->settings->mParts[part_index].mToParent = swing_twist;
	return true;
}

// Mass-ratio clamp + parent-inertia boost, in place. Must run after all
// parts are added, before create. False only on inertia-decomposition
// failure.
bool bjolt_ragdoll_build_stabilize(BJoltRagdollBuild *build)
{
	if (build == nullptr)
		return false;
	return build->settings->Stabilize();
}

// Root-biased constraint priorities (leaves solve first) + one shared
// parent-child no-collide filter. Both require correctly ordered joints,
// which parents-first insertion guarantees.
void bjolt_ragdoll_build_finalize(BJoltRagdollBuild *build)
{
	if (build == nullptr)
		return;
	build->settings->CalculateConstraintPriorities();
	build->settings->DisableParentChildCollisions();
}

// Creates bodies + constraints from stabilized settings and adds them to
// the system in one shot. `group_id` must be unique per ragdoll in the
// system. Returns the 1-based registry id, or 0 on failure. The `Ref` in the
// registry owns the ragdoll; Rust never sees a pointer.
uint32_t bjolt_ragdoll_create(BJoltWorld *world, BJoltRagdollBuild *build,
	uint32_t group_id, uint64_t user_data)
{
	if (world == nullptr || build == nullptr)
		return 0;
	uint32_t part_count = (uint32_t)build->settings->mParts.size();
	uint32_t live_bodies = world->physics_system->GetNumBodies();
	if (live_bodies + part_count > world->max_bodies)
	{
		fprintf(stderr,
			"[bevy_jolt] out of Jolt bodies creating ragdoll (%u parts): %u live of %u max. "
			"Raise the world budget (max bodies) and retry.\n",
			part_count, live_bodies, world->max_bodies);
		return 0;
	}
	Ragdoll *ragdoll = build->settings->CreateRagdoll(group_id, user_data,
		world->physics_system);
	if (ragdoll == nullptr)
		return 0;
	ragdoll->AddToPhysicsSystem(EActivation::Activate);
	world->ragdoll_registry.push_back(ragdoll);
	return (uint32_t)world->ragdoll_registry.size();
}

static Ragdoll *bjolt_ragdoll_lookup(BJoltWorld *world, uint32_t ragdoll_id)
{
	if (world == nullptr || ragdoll_id == 0 || ragdoll_id > world->ragdoll_registry.size())
		return nullptr;
	Ref<Ragdoll> &slot = world->ragdoll_registry[ragdoll_id - 1];
	return slot.GetPtr();
}

uint32_t bjolt_ragdoll_body_count(BJoltWorld *world, uint32_t ragdoll_id)
{
	Ragdoll *ragdoll = bjolt_ragdoll_lookup(world, ragdoll_id);
	if (ragdoll == nullptr)
		return 0;
	return (uint32_t)ragdoll->GetBodyCount();
}

// Writes body ids (Jolt index+sequence scheme, same as every other create)
// in part order into `out_ids`. Returns ids written.
uint32_t bjolt_ragdoll_body_ids(BJoltWorld *world, uint32_t ragdoll_id, uint32_t *out_ids, uint32_t id_capacity)
{
	Ragdoll *ragdoll = bjolt_ragdoll_lookup(world, ragdoll_id);
	if (ragdoll == nullptr || out_ids == nullptr || id_capacity == 0)
		return 0;
	uint32_t body_count = (uint32_t)ragdoll->GetBodyCount();
	uint32_t kept = body_count < id_capacity ? body_count : id_capacity;
	for (uint32_t body_index = 0; body_index < kept; ++body_index)
		out_ids[body_index] = ragdoll->GetBodyID(body_index).GetIndexAndSequenceNumber();
	return kept;
}

// Flips every body in the ragdoll to one motion: 0 static, 1 kinematic,
// 2 dynamic. Same wake rules as bjolt_set_motion_type. Kinematic bodies
// follow bones (hitbox mode); dynamic bodies simulate (ragdoll mode).
void bjolt_ragdoll_set_motion(BJoltWorld *world, uint32_t ragdoll_id, uint8_t motion_type)
{
	Ragdoll *ragdoll = bjolt_ragdoll_lookup(world, ragdoll_id);
	if (ragdoll == nullptr)
		return;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	EMotionType jolt_motion = motion_type == 0 ? EMotionType::Static :
		(motion_type == 1 ? EMotionType::Kinematic : EMotionType::Dynamic);
	EActivation wake = jolt_motion == EMotionType::Static ?
		EActivation::DontActivate : EActivation::Activate;
	for (const BodyID &body_id : ragdoll->GetBodyIDs())
		body_interface.SetMotionType(body_id, jolt_motion, wake);
}

// Moves every part body to another object layer (re-inserts in the
// broadphase, no velocity change). Lets hitbox-follow parts ride a quiet
// team and simulated parts join one that meets the world.
void bjolt_ragdoll_set_layer(BJoltWorld *world, uint32_t ragdoll_id, uint16_t object_layer)
{
	Ragdoll *ragdoll = bjolt_ragdoll_lookup(world, ragdoll_id);
	if (ragdoll == nullptr)
		return;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	for (const BodyID &body_id : ragdoll->GetBodyIDs())
		body_interface.SetObjectLayer(body_id, object_layer);
}

// Removes bodies + constraints from the system and releases the registry
// slot (nulled, never reused). Never mix with per-body
// bjolt_body_remove_destroy on these ids.
void bjolt_ragdoll_destroy(BJoltWorld *world, uint32_t ragdoll_id)
{
	Ragdoll *ragdoll = bjolt_ragdoll_lookup(world, ragdoll_id);
	if (ragdoll == nullptr)
		return;
	ragdoll->RemoveFromPhysicsSystem();
	world->ragdoll_registry[ragdoll_id - 1] = nullptr;
}

// Velocity motor on the joint feeding `part_index` (0 = root, no joint).
// Motors were armed at build with a fixed spring + torque cap; this only
// picks the axis and retargets speed. `axis`: hinge = 0; swing-twist: 0 =
// twist, 1 = swing; anything else stops both motors. Speed 0 stops motion
// but holds the motor on (brake); use `bjolt_ragdoll_motor_off` to release.
// Returns false on a bad id, root part, out-of-range part, or wrong type.
bool bjolt_ragdoll_drive(BJoltWorld *world, uint32_t ragdoll_id, uint32_t part_index,
	uint8_t axis, float target_velocity)
{
	Ragdoll *ragdoll = bjolt_ragdoll_lookup(world, ragdoll_id);
	if (ragdoll == nullptr || part_index == 0 || (size_t)part_index >= ragdoll->GetBodyIDs().size())
		return false;
	if ((size_t)(part_index - 1) >= ragdoll->GetConstraintCount())
		return false;
	TwoBodyConstraint *constraint = ragdoll->GetConstraint((int)(part_index - 1));
	if (constraint == nullptr)
		return false;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	switch (constraint->GetSubType())
	{
	case EConstraintSubType::Hinge:
	{
		HingeConstraint *hinge = static_cast<HingeConstraint *>(constraint);
		hinge->SetMotorState(EMotorState::Velocity);
		hinge->SetTargetAngularVelocity(target_velocity);
		break;
	}
	case EConstraintSubType::SwingTwist:
	{
		SwingTwistConstraint *swing_twist = static_cast<SwingTwistConstraint *>(constraint);
		// Twist spins about constraint X; swing sweeps about constraint
		// Y/Z (see `bjolt_constraint_drive_swing_twist`).
		Vec3 swing_target = Vec3::sZero();
		Vec3 twist_target = Vec3::sZero();
		if (axis == 0)
		{
			swing_twist->SetSwingMotorState(EMotorState::Off);
			swing_twist->SetTwistMotorState(EMotorState::Velocity);
			twist_target.SetX(target_velocity);
		}
		else if (axis == 1)
		{
			swing_twist->SetSwingMotorState(EMotorState::Velocity);
			swing_twist->SetTwistMotorState(EMotorState::Off);
			swing_target.SetY(target_velocity);
		}
		else
		{
			swing_twist->SetSwingMotorState(EMotorState::Off);
			swing_twist->SetTwistMotorState(EMotorState::Off);
			break;
		}
		swing_twist->SetTargetAngularVelocityCS(swing_target + twist_target);
		break;
	}
	default:
		return false;
	}
	body_interface.ActivateBody(ragdoll->GetBodyID(part_index));
	return true;
}

// Releases both motors on the joint feeding `part_index`, so the limb hangs
// on limits alone. Returns false on a bad id, root part, or wrong type.
bool bjolt_ragdoll_motor_off(BJoltWorld *world, uint32_t ragdoll_id, uint32_t part_index)
{
	Ragdoll *ragdoll = bjolt_ragdoll_lookup(world, ragdoll_id);
	if (ragdoll == nullptr || part_index == 0 || (size_t)part_index >= ragdoll->GetBodyIDs().size())
		return false;
	if ((size_t)(part_index - 1) >= ragdoll->GetConstraintCount())
		return false;
	TwoBodyConstraint *constraint = ragdoll->GetConstraint((int)(part_index - 1));
	if (constraint == nullptr)
		return false;
	switch (constraint->GetSubType())
	{
	case EConstraintSubType::Hinge:
		static_cast<HingeConstraint *>(constraint)->SetMotorState(EMotorState::Off);
		break;
	case EConstraintSubType::SwingTwist:
	{
		SwingTwistConstraint *swing_twist = static_cast<SwingTwistConstraint *>(constraint);
		swing_twist->SetSwingMotorState(EMotorState::Off);
		swing_twist->SetTwistMotorState(EMotorState::Off);
		break;
	}
	default:
		return false;
	}
	return true;
}

void bjolt_ragdoll_build_destroy(BJoltRagdollBuild *build)
{
	delete build;
}

} // extern "C"
