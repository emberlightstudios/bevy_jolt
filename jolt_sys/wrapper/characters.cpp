// Characters: CharacterVirtual and rigid Character lifecycles.

#include "internal.h"

extern "C" {

// --------------------------------------------------------------------------
// Characters (virtual)
// --------------------------------------------------------------------------

// Character capsules: Rust passes the cylinder half-height (the end caps add
// radius each), which is exactly what Jolt's CapsuleShape takes.
static RefConst<Shape> bjolt_capsule_shape(float capsule_half_height, float capsule_radius)
{
	return new CapsuleShape(capsule_half_height, capsule_radius);
}

// Virtual characters: a kinematic capsule the game steers by velocity, Jolt
// resolves collisions (stairs, slopes, platforms). 1-based ids like the
// constraint registry; destroyed slots null out and never recycle.
static CharacterVirtual *bjolt_character_at(BJoltWorld *world, uint32_t character_id)
{
	if (character_id == 0 || character_id > world->character_registry.size())
		return nullptr;
	Ref<CharacterVirtual> &slot = world->character_registry[character_id - 1];
	return slot.GetPtr();
}

// Filter shorthands: the character collides with everything its object layer
// is allowed to meet (same table the rigid bodies use).
static DefaultBroadPhaseLayerFilter bjolt_character_broad_filter(BJoltWorld *world, uint32_t character_id)
{
	return DefaultBroadPhaseLayerFilter(world->physics_system->GetObjectVsBroadPhaseLayerFilter(),
		world->character_layers[character_id - 1]);
}

static DefaultObjectLayerFilter bjolt_character_object_filter(BJoltWorld *world, uint32_t character_id)
{
	return DefaultObjectLayerFilter(world->physics_system->GetObjectLayerPairFilter(),
		world->character_layers[character_id - 1]);
}

uint32_t bjolt_character_create(BJoltWorld *world,
	float pos_x, float pos_y, float pos_z,
	float capsule_half_height, float capsule_radius,
	uint16_t object_layer,
	float mass_kg, float max_strength, float max_slope_degrees,
	float character_padding, float penetration_recovery)
{
	RefConst<Shape> capsule = bjolt_capsule_shape(capsule_half_height, capsule_radius);
	CharacterVirtualSettings character_settings;
	character_settings.mShape = capsule;
	character_settings.mSupportingVolume = Plane(Vec3::sAxisY(), -1.0e10f);
	character_settings.mMaxSlopeAngle = DegreesToRadians(max_slope_degrees);
	character_settings.mMass = mass_kg;
	character_settings.mMaxStrength = max_strength;
	character_settings.mCharacterPadding = character_padding;
	character_settings.mPenetrationRecoverySpeed = penetration_recovery;
	Ref<CharacterVirtual> character = new CharacterVirtual(&character_settings,
		RVec3(pos_x, pos_y, pos_z), Quat::sIdentity(), world->physics_system);
	world->character_registry.push_back(character);
	// Remember the layer per character: filters below need it, and Jolt's
	// character itself carries no object layer.
	world->character_layers.push_back((ObjectLayer)object_layer);
	return (uint32_t)world->character_registry.size();
}

void bjolt_character_destroy(BJoltWorld *world, uint32_t character_id)
{
	if (character_id == 0 || character_id > world->character_registry.size())
		return;
	world->character_registry[character_id - 1] = nullptr;
}

void bjolt_character_move(BJoltWorld *world, uint32_t character_id,
	float delta_time,
	float velocity_x, float velocity_y, float velocity_z,
	float gravity_x, float gravity_y, float gravity_z,
	float step_up_height, float stick_to_floor_distance,
	float *out_position, float *out_velocity, float *out_ground_normal,
	uint32_t *out_ground_state, uint32_t *out_is_supported)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetLinearVelocity(Vec3(velocity_x, velocity_y, velocity_z));
	CharacterVirtual::ExtendedUpdateSettings move_settings;
	move_settings.mWalkStairsStepUp = Vec3(0.0f, step_up_height, 0.0f);
	move_settings.mStickToFloorStepDown = Vec3(0.0f, -stick_to_floor_distance, 0.0f);
	character->ExtendedUpdate(delta_time,
		Vec3(gravity_x, gravity_y, gravity_z), move_settings,
		bjolt_character_broad_filter(world, character_id),
		bjolt_character_object_filter(world, character_id),
		BodyFilter(), ShapeFilter(),
		*world->temp_allocator);
	RVec3 character_position = character->GetCenterOfMassPosition();
	Vec3 character_velocity = character->GetLinearVelocity();
	out_position[0] = (float)character_position.GetX();
	out_position[1] = (float)character_position.GetY();
	out_position[2] = (float)character_position.GetZ();
	out_velocity[0] = character_velocity.GetX();
	out_velocity[1] = character_velocity.GetY();
	Vec3 ground_normal = character->GetGroundNormal();
	out_ground_normal[0] = ground_normal.GetX();
	out_ground_normal[1] = ground_normal.GetY();
	out_ground_normal[2] = ground_normal.GetZ();
	*out_ground_state = (uint32_t)character->GetGroundState();
	*out_is_supported = character->IsSupported() ? 1u : 0u;
}

void bjolt_character_teleport(BJoltWorld *world, uint32_t character_id,
	float pos_x, float pos_y, float pos_z,
	float velocity_x, float velocity_y, float velocity_z)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetPosition(RVec3(pos_x, pos_y, pos_z));
	character->SetLinearVelocity(Vec3(velocity_x, velocity_y, velocity_z));
	character->RefreshContacts(
		bjolt_character_broad_filter(world, character_id),
		bjolt_character_object_filter(world, character_id),
		BodyFilter(), ShapeFilter(),
		*world->temp_allocator);
}

bool bjolt_character_stance(BJoltWorld *world, uint32_t character_id,
	float capsule_half_height, float capsule_radius)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return false;
	RefConst<Shape> capsule = bjolt_capsule_shape(capsule_half_height, capsule_radius);
	return character->SetShape(capsule, 0.02f,
		bjolt_character_broad_filter(world, character_id),
		bjolt_character_object_filter(world, character_id),
		BodyFilter(), ShapeFilter(),
		*world->temp_allocator);
}

// Virtual character extras: thin mirrors over the CharacterVirtual API.
// Rotation, mass, and tuning setters; plain Update without stairs;
// standalone stair/floor helpers; full ground readings; contact refresh.
void bjolt_character_set_rotation(BJoltWorld *world, uint32_t character_id,
	float rot_x, float rot_y, float rot_z, float rot_w)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetRotation(Quat(rot_x, rot_y, rot_z, rot_w));
}

void bjolt_character_rotation(BJoltWorld *world, uint32_t character_id, float *out_rotation)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr || out_rotation == nullptr)
		return;
	Quat character_rotation = character->GetRotation();
	out_rotation[0] = character_rotation.GetX();
	out_rotation[1] = character_rotation.GetY();
	out_rotation[2] = character_rotation.GetZ();
	out_rotation[3] = character_rotation.GetW();
}

void bjolt_character_set_mass(BJoltWorld *world, uint32_t character_id, float mass_kg, float max_strength)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetMass(mass_kg);
	character->SetMaxStrength(max_strength);
}

void bjolt_character_set_padding(BJoltWorld *world, uint32_t character_id,
	float character_padding, float penetration_recovery)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	// Padding is construction-only in Jolt (no setter); penetration
	// recovery is the live half. Padding stays in the create call.
	(void)character_padding;
	character->SetPenetrationRecoverySpeed(penetration_recovery);
}

void bjolt_character_set_up(BJoltWorld *world, uint32_t character_id,
	float up_x, float up_y, float up_z, float max_slope_degrees)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetUp(Vec3(up_x, up_y, up_z));
	character->SetMaxSlopeAngle(DegreesToRadians(max_slope_degrees));
}

void bjolt_character_set_shape_offset(BJoltWorld *world, uint32_t character_id,
	float offset_x, float offset_y, float offset_z)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetShapeOffset(Vec3(offset_x, offset_y, offset_z));
}

void bjolt_character_set_user_data(BJoltWorld *world, uint32_t character_id, uint64_t user_data)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetUserData(user_data);
}

// Plain Update: collide + settle without stairs or floor stick. Same out
// block as the full move so Rust reuses one reader.
void bjolt_character_update(BJoltWorld *world, uint32_t character_id,
	float delta_time,
	float velocity_x, float velocity_y, float velocity_z,
	float gravity_x, float gravity_y, float gravity_z,
	float *out_position, float *out_velocity, float *out_ground_normal,
	uint32_t *out_ground_state, uint32_t *out_is_supported)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetLinearVelocity(Vec3(velocity_x, velocity_y, velocity_z));
	character->Update(delta_time,
		Vec3(gravity_x, gravity_y, gravity_z),
		bjolt_character_broad_filter(world, character_id),
		bjolt_character_object_filter(world, character_id),
		BodyFilter(), ShapeFilter(),
		*world->temp_allocator);
	RVec3 updated_position = character->GetCenterOfMassPosition();
	Vec3 updated_velocity = character->GetLinearVelocity();
	Vec3 updated_normal = character->GetGroundNormal();
	if (out_position != nullptr)
	{
		out_position[0] = (float)updated_position.GetX();
		out_position[1] = (float)updated_position.GetY();
		out_position[2] = (float)updated_position.GetZ();
	}
	if (out_velocity != nullptr)
	{
		out_velocity[0] = updated_velocity.GetX();
		out_velocity[1] = updated_velocity.GetY();
		out_velocity[2] = updated_velocity.GetZ();
	}
	if (out_ground_normal != nullptr)
	{
		out_ground_normal[0] = updated_normal.GetX();
		out_ground_normal[1] = updated_normal.GetY();
		out_ground_normal[2] = updated_normal.GetZ();
	}
	if (out_ground_state != nullptr)
		*out_ground_state = (uint32_t)character->GetGroundState();
	if (out_is_supported != nullptr)
		*out_is_supported = character->IsSupported() ? 1u : 0u;
}

bool bjolt_character_can_walk_stairs(BJoltWorld *world, uint32_t character_id,
	float velocity_x, float velocity_y, float velocity_z)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return false;
	return character->CanWalkStairs(Vec3(velocity_x, velocity_y, velocity_z));
}

bool bjolt_character_walk_stairs(BJoltWorld *world, uint32_t character_id,
	float delta_time,
	float step_up_height, float step_forward, float step_forward_test, float step_down_extra)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return false;
	Vec3 step_forward_vec = character->GetLinearVelocity();
	float forward_len = step_forward_vec.Length();
	if (forward_len > 1.0e-6f)
		step_forward_vec = step_forward_vec * (step_forward / forward_len);
	else
		step_forward_vec = Vec3(step_forward, 0.0f, 0.0f);
	return character->WalkStairs(delta_time,
		Vec3(0.0f, step_up_height, 0.0f), step_forward_vec,
		Vec3(0.0f, 0.0f, 0.0f) + Vec3(step_forward_test, 0.0f, 0.0f),
		Vec3(0.0f, -step_down_extra, 0.0f),
		bjolt_character_broad_filter(world, character_id),
		bjolt_character_object_filter(world, character_id),
		BodyFilter(), ShapeFilter(),
		*world->temp_allocator);
}

bool bjolt_character_stick_to_floor(BJoltWorld *world, uint32_t character_id,
	float stick_down_distance)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return false;
	return character->StickToFloor(Vec3(0.0f, -stick_down_distance, 0.0f),
		bjolt_character_broad_filter(world, character_id),
		bjolt_character_object_filter(world, character_id),
		BodyFilter(), ShapeFilter(),
		*world->temp_allocator);
}

void bjolt_character_refresh_contacts(BJoltWorld *world, uint32_t character_id)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->RefreshContacts(
		bjolt_character_broad_filter(world, character_id),
		bjolt_character_object_filter(world, character_id),
		BodyFilter(), ShapeFilter(),
		*world->temp_allocator);
}

// Full ground reading: position, normal, surface velocity, supporting body
// id (0 when airborne), and user data off that body.
void bjolt_character_ground(BJoltWorld *world, uint32_t character_id,
	float *out_ground_position, float *out_ground_normal, float *out_ground_velocity,
	uint32_t *out_ground_body, uint64_t *out_ground_user_data)
{
	CharacterVirtual *character = bjolt_character_at(world, character_id);
	if (character == nullptr)
		return;
	RVec3 ground_position = character->GetGroundPosition();
	Vec3 ground_normal = character->GetGroundNormal();
	Vec3 ground_velocity = character->GetGroundVelocity();
	if (out_ground_position != nullptr)
	{
		out_ground_position[0] = (float)ground_position.GetX();
		out_ground_position[1] = (float)ground_position.GetY();
		out_ground_position[2] = (float)ground_position.GetZ();
	}
	if (out_ground_normal != nullptr)
	{
		out_ground_normal[0] = ground_normal.GetX();
		out_ground_normal[1] = ground_normal.GetY();
		out_ground_normal[2] = ground_normal.GetZ();
	}
	if (out_ground_velocity != nullptr)
	{
		out_ground_velocity[0] = ground_velocity.GetX();
		out_ground_velocity[1] = ground_velocity.GetY();
		out_ground_velocity[2] = ground_velocity.GetZ();
	}
	if (out_ground_body != nullptr)
		*out_ground_body = character->GetGroundBodyID().GetIndexAndSequenceNumber();
	if (out_ground_user_data != nullptr)
		*out_ground_user_data = character->GetGroundUserData();
}

// --------------------------------------------------------------------------
// Characters (rigid)
// --------------------------------------------------------------------------

// Rigid characters: a real capsule body Jolt simulates. The game drives it
// by velocity; PostSimulation refreshes ground after each physics step.
static Character *bjolt_rigid_character_at(BJoltWorld *world, uint32_t character_id)
{
	if (character_id == 0 || character_id > world->rigid_character_registry.size())
		return nullptr;
	Ref<Character> &slot = world->rigid_character_registry[character_id - 1];
	return slot.GetPtr();
}

uint32_t bjolt_rigid_character_create(BJoltWorld *world,
	float pos_x, float pos_y, float pos_z,
	float rot_x, float rot_y, float rot_z, float rot_w,
	float capsule_half_height, float capsule_radius,
	uint16_t object_layer, float mass_kg, float friction, float gravity_factor,
	uint8_t allowed_dofs, uint64_t user_data)
{
	if (!bjolt_bodies_available(world))
		return 0;
	RefConst<Shape> capsule = bjolt_capsule_shape(capsule_half_height, capsule_radius);
	CharacterSettings character_settings;
	character_settings.mLayer = (ObjectLayer)object_layer;
	character_settings.mMass = mass_kg;
	character_settings.mFriction = friction;
	character_settings.mGravityFactor = gravity_factor;
	character_settings.mAllowedDOFs = (EAllowedDOFs)allowed_dofs;
	character_settings.mShape = capsule;
	Ref<Character> character = new Character(&character_settings,
		RVec3(pos_x, pos_y, pos_z), Quat(rot_x, rot_y, rot_z, rot_w),
		user_data, world->physics_system);
	character->AddToPhysicsSystem(EActivation::Activate);
	world->rigid_character_registry.push_back(character);
	return (uint32_t)world->rigid_character_registry.size();
}

void bjolt_rigid_character_destroy(BJoltWorld *world, uint32_t character_id)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->RemoveFromPhysicsSystem();
	world->rigid_character_registry[character_id - 1] = nullptr;
}

void bjolt_rigid_character_post(BJoltWorld *world, uint32_t character_id, float max_separation)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->PostSimulation(max_separation);
}

void bjolt_rigid_character_set_velocity(BJoltWorld *world, uint32_t character_id,
	float lin_x, float lin_y, float lin_z,
	float ang_x, float ang_y, float ang_z)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetLinearAndAngularVelocity(Vec3(lin_x, lin_y, lin_z), Vec3(ang_x, ang_y, ang_z));
}

void bjolt_rigid_character_add_velocity(BJoltWorld *world, uint32_t character_id,
	float lin_x, float lin_y, float lin_z)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->AddLinearVelocity(Vec3(lin_x, lin_y, lin_z));
}

void bjolt_rigid_character_add_impulse(BJoltWorld *world, uint32_t character_id,
	float imp_x, float imp_y, float imp_z)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->AddImpulse(Vec3(imp_x, imp_y, imp_z));
}

void bjolt_rigid_character_pose(BJoltWorld *world, uint32_t character_id,
	float *out_position, float *out_rotation, float *out_velocity,
	float *out_ground_normal, uint32_t *out_ground_state, uint32_t *out_is_supported)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	RVec3 character_position = character->GetPosition();
	Quat character_rotation = character->GetRotation();
	Vec3 character_velocity = character->GetLinearVelocity();
	if (out_position != nullptr)
	{
		out_position[0] = (float)character_position.GetX();
		out_position[1] = (float)character_position.GetY();
		out_position[2] = (float)character_position.GetZ();
	}
	if (out_rotation != nullptr)
	{
		out_rotation[0] = character_rotation.GetX();
		out_rotation[1] = character_rotation.GetY();
		out_rotation[2] = character_rotation.GetZ();
		out_rotation[3] = character_rotation.GetW();
	}
	if (out_velocity != nullptr)
	{
		out_velocity[0] = character_velocity.GetX();
		out_velocity[1] = character_velocity.GetY();
		out_velocity[2] = character_velocity.GetZ();
	}
	Vec3 ground_normal = character->GetGroundNormal();
	if (out_ground_normal != nullptr)
	{
		out_ground_normal[0] = ground_normal.GetX();
		out_ground_normal[1] = ground_normal.GetY();
		out_ground_normal[2] = ground_normal.GetZ();
	}
	if (out_ground_state != nullptr)
		*out_ground_state = (uint32_t)character->GetGroundState();
	if (out_is_supported != nullptr)
		*out_is_supported = character->IsSupported() ? 1u : 0u;
}

void bjolt_rigid_character_set_pose(BJoltWorld *world, uint32_t character_id,
	float pos_x, float pos_y, float pos_z,
	float rot_x, float rot_y, float rot_z, float rot_w)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetPositionAndRotation(RVec3(pos_x, pos_y, pos_z), Quat(rot_x, rot_y, rot_z, rot_w));
}

uint32_t bjolt_rigid_character_body(BJoltWorld *world, uint32_t character_id)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return 0;
	return character->GetBodyID().GetIndexAndSequenceNumber();
}

void bjolt_rigid_character_set_layer(BJoltWorld *world, uint32_t character_id, uint16_t object_layer)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	character->SetLayer((ObjectLayer)object_layer);
}

bool bjolt_rigid_character_stance(BJoltWorld *world, uint32_t character_id,
	float capsule_half_height, float capsule_radius, float max_penetration)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return false;
	RefConst<Shape> capsule = bjolt_capsule_shape(capsule_half_height, capsule_radius);
	return character->SetShape(capsule, max_penetration);
}

void bjolt_rigid_character_ground(BJoltWorld *world, uint32_t character_id,
	float *out_ground_position, float *out_ground_normal, float *out_ground_velocity,
	uint32_t *out_ground_body, uint64_t *out_ground_user_data)
{
	Character *character = bjolt_rigid_character_at(world, character_id);
	if (character == nullptr)
		return;
	RVec3 ground_position = character->GetGroundPosition();
	Vec3 ground_normal = character->GetGroundNormal();
	Vec3 ground_velocity = character->GetGroundVelocity();
	if (out_ground_position != nullptr)
	{
		out_ground_position[0] = (float)ground_position.GetX();
		out_ground_position[1] = (float)ground_position.GetY();
		out_ground_position[2] = (float)ground_position.GetZ();
	}
	if (out_ground_normal != nullptr)
	{
		out_ground_normal[0] = ground_normal.GetX();
		out_ground_normal[1] = ground_normal.GetY();
		out_ground_normal[2] = ground_normal.GetZ();
	}
	if (out_ground_velocity != nullptr)
	{
		out_ground_velocity[0] = ground_velocity.GetX();
		out_ground_velocity[1] = ground_velocity.GetY();
		out_ground_velocity[2] = ground_velocity.GetZ();
	}
	if (out_ground_body != nullptr)
		*out_ground_body = character->GetGroundBodyID().GetIndexAndSequenceNumber();
	if (out_ground_user_data != nullptr)
		*out_ground_user_data = character->GetGroundUserData();
}

} // extern "C"
