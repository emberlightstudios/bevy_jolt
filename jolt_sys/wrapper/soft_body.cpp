// Soft bodies: shared settings, creation, vertex probes.

#include "internal.h"

extern "C" {

// --------------------------------------------------------------------------
// Soft bodies
// --------------------------------------------------------------------------

// Shared soft-body settings registry: Rust builds plain shape data once,
// C++ assembles and optimizes it. Handles are heap ids, never raw
// pointers, so Rust can hold them in a u64 without lifetime risk.
static std::vector<Ref<SoftBodySharedSettings>> s_soft_shared_registry;

static uint64_t soft_shared_handle(Ref<SoftBodySharedSettings> shared_settings)
{
	s_soft_shared_registry.push_back(shared_settings);
	return (uint64_t)s_soft_shared_registry.size();
}

static SoftBodySharedSettings *soft_shared_lookup(uint64_t shared_handle)
{
	if (shared_handle == 0 || shared_handle > s_soft_shared_registry.size())
		return nullptr;
	Ref<SoftBodySharedSettings> shared_settings = s_soft_shared_registry[(size_t)shared_handle - 1];
	return shared_settings.GetPtr();
}

static SoftBodySharedSettings::EBendType soft_bend_type(uint8_t bend_type)
{
	switch (bend_type)
	{
	case 1: return SoftBodySharedSettings::EBendType::Distance;
	case 2: return SoftBodySharedSettings::EBendType::Dihedral;
	default: return SoftBodySharedSettings::EBendType::None;
	}
}

// Assembles shared settings from Rust-side arrays: flat xyz positions,
// velocities, inverse masses, triangle triples, edge pairs + compliances,
// volume quads + compliances. Null arrays (with zero counts) skip that
// constraint group; CreateConstraints auto-builds edges from faces when
// no hand-placed edges arrive.
uint64_t bjolt_create_shared_settings(
	const float *vertex_positions, const float *vertex_velocities, const float *vertex_inv_masses,
	uint32_t vertex_count,
	const uint32_t *face_indices, uint32_t face_count,
	const uint32_t *edge_pairs, const float *edge_compliances, uint32_t edge_count,
	const uint32_t *volume_quads, const float *volume_compliances, uint32_t volume_count,
	float edge_compliance, float shear_compliance, float bend_compliance, uint8_t bend_type)
{
	if (vertex_count == 0 || vertex_positions == nullptr || vertex_inv_masses == nullptr)
		return 0;
	Ref<SoftBodySharedSettings> shared_settings = new SoftBodySharedSettings;
	for (uint32_t vertex_index = 0; vertex_index < vertex_count; ++vertex_index)
	{
		SoftBodySharedSettings::Vertex soft_vertex;
		soft_vertex.mPosition = Float3(
			vertex_positions[vertex_index * 3],
			vertex_positions[vertex_index * 3 + 1],
			vertex_positions[vertex_index * 3 + 2]);
		if (vertex_velocities != nullptr)
			soft_vertex.mVelocity = Float3(
				vertex_velocities[vertex_index * 3],
				vertex_velocities[vertex_index * 3 + 1],
				vertex_velocities[vertex_index * 3 + 2]);
		soft_vertex.mInvMass = vertex_inv_masses[vertex_index];
		shared_settings->mVertices.push_back(soft_vertex);
	}
	if (face_indices != nullptr)
		for (uint32_t face_index = 0; face_index < face_count; ++face_index)
		{
			SoftBodySharedSettings::Face soft_face(
				face_indices[face_index * 3],
				face_indices[face_index * 3 + 1],
				face_indices[face_index * 3 + 2]);
			if (!soft_face.IsDegenerate()
				&& soft_face.mVertex[0] < vertex_count
				&& soft_face.mVertex[1] < vertex_count
				&& soft_face.mVertex[2] < vertex_count)
				shared_settings->AddFace(soft_face);
		}
	if (edge_pairs != nullptr)
		for (uint32_t edge_index = 0; edge_index < edge_count; ++edge_index)
		{
			uint32_t edge_start = edge_pairs[edge_index * 2];
			uint32_t edge_end = edge_pairs[edge_index * 2 + 1];
			if (edge_start >= vertex_count || edge_end >= vertex_count || edge_start == edge_end)
				continue;
			float edge_stiffness = (edge_compliances != nullptr) ? edge_compliances[edge_index] : edge_compliance;
			shared_settings->mEdgeConstraints.emplace_back(edge_start, edge_end, edge_stiffness);
		}
	if (volume_quads != nullptr)
		for (uint32_t volume_index = 0; volume_index < volume_count; ++volume_index)
		{
			bool volume_valid = true;
			for (uint32_t corner = 0; corner < 4; ++corner)
				if (volume_quads[volume_index * 4 + corner] >= vertex_count)
					volume_valid = false;
			if (!volume_valid)
				continue;
			float volume_stiffness = (volume_compliances != nullptr) ? volume_compliances[volume_index] : 0.0f;
			shared_settings->mVolumeConstraints.emplace_back(
				volume_quads[volume_index * 4],
				volume_quads[volume_index * 4 + 1],
				volume_quads[volume_index * 4 + 2],
				volume_quads[volume_index * 4 + 3],
				volume_stiffness);
		}
	if (edge_pairs == nullptr && !shared_settings->mFaces.empty())
	{
		SoftBodySharedSettings::VertexAttributes auto_constraints(edge_compliance, shear_compliance, bend_compliance);
		shared_settings->CreateConstraints(&auto_constraints, 1, soft_bend_type(bend_type));
	}
	else
	{
		shared_settings->CalculateEdgeLengths();
		shared_settings->CalculateVolumeConstraintVolumes();
	}
	shared_settings->Optimize();
	return soft_shared_handle(shared_settings);
}

// Releases one shared-settings handle; the slot is nulled, never reused.
void bjolt_destroy_shared_settings(uint64_t shared_handle)
{
	if (shared_handle == 0 || shared_handle > s_soft_shared_registry.size())
		return;
	s_soft_shared_registry[(size_t)shared_handle - 1] = nullptr;
}

// Cube lattice: `grid_size` vertices per side, `grid_spacing` meters apart.
uint64_t bjolt_create_cube_settings(uint32_t grid_size, float grid_spacing)
{
	if (grid_size < 2 || grid_spacing <= 0.0f)
		return 0;
	return soft_shared_handle(SoftBodySharedSettings::sCreateCube(grid_size, grid_spacing));
}

// Cloth sheet: `grid_nx` x `grid_nz` vertices, with the first `pinned_rows`
// rows held fixed. Triangles are generated here; constraints come from Jolt.
uint64_t bjolt_create_cloth_settings(
	uint32_t grid_nx, uint32_t grid_nz, float grid_spacing, uint32_t pinned_rows, uint8_t bend_type)
{
	if (grid_nx < 2 || grid_nz < 2 || grid_spacing <= 0.0f)
		return 0;
	Ref<SoftBodySharedSettings> shared_settings = new SoftBodySharedSettings;
	float offset_x = -0.5f * grid_spacing * (grid_nx - 1);
	for (uint32_t row = 0; row < grid_nz; ++row)
		for (uint32_t x = 0; x < grid_nx; ++x)
		{
			SoftBodySharedSettings::Vertex soft_vertex;
			soft_vertex.mPosition = Float3(offset_x + x * grid_spacing, -(float)row * grid_spacing, 0.0f);
			soft_vertex.mInvMass = (row < pinned_rows) ? 0.0f : 1.0f;
			shared_settings->mVertices.push_back(soft_vertex);
		}
	auto cloth_index = [grid_nx](uint32_t x, uint32_t row) { return x + row * grid_nx; };
	for (uint32_t row = 0; row < grid_nz - 1; ++row)
		for (uint32_t x = 0; x < grid_nx - 1; ++x)
		{
			SoftBodySharedSettings::Face cloth_face;
			cloth_face.mVertex[0] = cloth_index(x, row);
			cloth_face.mVertex[1] = cloth_index(x, row + 1);
			cloth_face.mVertex[2] = cloth_index(x + 1, row + 1);
			shared_settings->AddFace(cloth_face);
			cloth_face.mVertex[1] = cloth_index(x + 1, row + 1);
			cloth_face.mVertex[2] = cloth_index(x + 1, row);
			shared_settings->AddFace(cloth_face);
		}
	SoftBodySharedSettings::VertexAttributes cloth_attributes(1.0e-5f, 1.0e-5f, 1.0e-5f);
	shared_settings->CreateConstraints(&cloth_attributes, 1, soft_bend_type(bend_type));
	shared_settings->Optimize();
	return soft_shared_handle(shared_settings);
}

// Closed sphere shell: `theta_segments` rings from pole to pole,
// `phi_segments` around. One vertex at each pole, rings in between.
uint64_t bjolt_create_sphere_settings(
	float sphere_radius, uint32_t theta_segments, uint32_t phi_segments, uint8_t bend_type)
{
	if (sphere_radius <= 0.0f || theta_segments < 3 || phi_segments < 3)
		return 0;
	Ref<SoftBodySharedSettings> shared_settings = new SoftBodySharedSettings;
	SoftBodySharedSettings::Vertex pole_vertex;
	(sphere_radius * Vec3::sUnitSpherical(0, 0)).StoreFloat3(&pole_vertex.mPosition);
	shared_settings->mVertices.push_back(pole_vertex);
	(sphere_radius * Vec3::sUnitSpherical(JPH_PI, 0)).StoreFloat3(&pole_vertex.mPosition);
	shared_settings->mVertices.push_back(pole_vertex);
	for (uint32_t theta = 1; theta < theta_segments - 1; ++theta)
		for (uint32_t phi = 0; phi < phi_segments; ++phi)
		{
			SoftBodySharedSettings::Vertex ring_vertex;
			(sphere_radius * Vec3::sUnitSpherical(
				JPH_PI * theta / (theta_segments - 1),
				2.0f * JPH_PI * phi / phi_segments)).StoreFloat3(&ring_vertex.mPosition);
			shared_settings->mVertices.push_back(ring_vertex);
		}
	auto sphere_index = [theta_segments, phi_segments](uint32_t theta, uint32_t phi) -> uint32_t
	{
		if (theta == 0)
			return 0;
		else if (theta == theta_segments - 1)
			return 1;
		else
			return 2 + (theta - 1) * phi_segments + phi % phi_segments;
	};
	for (uint32_t phi = 0; phi < phi_segments; ++phi)
		for (uint32_t theta = 0; theta < theta_segments - 2; ++theta)
		{
			SoftBodySharedSettings::Face sphere_face;
			sphere_face.mVertex[0] = sphere_index(theta, phi);
			sphere_face.mVertex[1] = sphere_index(theta + 1, phi);
			sphere_face.mVertex[2] = sphere_index(theta + 1, phi + 1);
			shared_settings->AddFace(sphere_face);
			if (theta > 0)
			{
				sphere_face.mVertex[1] = sphere_index(theta + 1, phi + 1);
				sphere_face.mVertex[2] = sphere_index(theta, phi + 1);
				shared_settings->AddFace(sphere_face);
			}
		}
	SoftBodySharedSettings::VertexAttributes sphere_attributes(1.0e-4f, 1.0e-4f, 1.0e-3f);
	shared_settings->CreateConstraints(&sphere_attributes, 1, soft_bend_type(bend_type));
	shared_settings->Optimize();
	return soft_shared_handle(shared_settings);
}

uint32_t bjolt_shared_vertex_count(uint64_t shared_handle)
{
	SoftBodySharedSettings *shared_settings = soft_shared_lookup(shared_handle);
	return (shared_settings != nullptr) ? (uint32_t)shared_settings->mVertices.size() : 0;
}

uint32_t bjolt_shared_face_count(uint64_t shared_handle)
{
	SoftBodySharedSettings *shared_settings = soft_shared_lookup(shared_handle);
	return (shared_settings != nullptr) ? (uint32_t)shared_settings->mFaces.size() : 0;
}

uint32_t bjolt_shared_faces(uint64_t shared_handle, uint32_t *out_triangles, uint32_t capacity)
{
	SoftBodySharedSettings *shared_settings = soft_shared_lookup(shared_handle);
	if (shared_settings == nullptr || out_triangles == nullptr)
		return 0;
	uint32_t written = 0;
	for (const SoftBodySharedSettings::Face &shared_face : shared_settings->mFaces)
	{
		if (written >= capacity)
			break;
		out_triangles[written * 3] = shared_face.mVertex[0];
		out_triangles[written * 3 + 1] = shared_face.mVertex[1];
		out_triangles[written * 3 + 2] = shared_face.mVertex[2];
		++written;
	}
	return written;
}

// Full creation-settings mirror: every Jolt per-body knob passes through,
// nothing hides in C++ defaults.
uint32_t bjolt_create_soft_body(
	BJoltWorld *world, uint64_t shared_handle,
	float pos_x, float pos_y, float pos_z,
	float rot_x, float rot_y, float rot_z, float rot_w,
	uint16_t object_layer,
	uint32_t num_iterations, float linear_damping, float max_linear_velocity,
	float restitution, float friction, float pressure, float gravity_factor,
	float vertex_radius, bool update_position, bool make_rotation_identity,
	bool allow_sleeping, bool faces_double_sided, uint64_t user_data)
{
	if (world == nullptr || !bjolt_bodies_available(world))
		return 0;
	SoftBodySharedSettings *shared_settings = soft_shared_lookup(shared_handle);
	if (shared_settings == nullptr)
		return 0;
	SoftBodyCreationSettings body_settings(shared_settings, RVec3(pos_x, pos_y, pos_z),
		Quat(rot_x, rot_y, rot_z, rot_w), (ObjectLayer)object_layer);
	body_settings.mNumIterations = num_iterations;
	body_settings.mLinearDamping = linear_damping;
	body_settings.mMaxLinearVelocity = max_linear_velocity;
	body_settings.mRestitution = restitution;
	body_settings.mFriction = friction;
	body_settings.mPressure = pressure;
	body_settings.mGravityFactor = gravity_factor;
	body_settings.mVertexRadius = vertex_radius;
	body_settings.mUpdatePosition = update_position;
	body_settings.mMakeRotationIdentity = make_rotation_identity;
	body_settings.mAllowSleeping = allow_sleeping;
	body_settings.mFacesDoubleSided = faces_double_sided;
	body_settings.mUserData = user_data;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID soft_id = body_interface.CreateAndAddSoftBody(body_settings, EActivation::Activate);
	return soft_id.GetIndexAndSequenceNumber();
}

// Motion properties of a locked body, or null when it is not a soft body.
static const SoftBodyMotionProperties *soft_motion_read(BodyLockRead &soft_lock)
{
	if (!soft_lock.Succeeded() || !soft_lock.GetBody().IsSoftBody())
		return nullptr;
	return static_cast<const SoftBodyMotionProperties *>(soft_lock.GetBody().GetMotionProperties());
}

// Vertex count for mesh sizing. 0 on bad ids or non-soft bodies.
uint32_t bjolt_soft_vertex_count(BJoltWorld *world, uint32_t body_raw)
{
	BodyLockRead vertex_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	if (!vertex_lock.Succeeded() || !vertex_lock.GetBody().IsSoftBody())
		return 0;
	const SoftBodyMotionProperties *soft_props = static_cast<const SoftBodyMotionProperties *>(
		vertex_lock.GetBody().GetMotionProperties());
	return (uint32_t)soft_props->GetVertices().size();
}

// World-space vertex positions for mesh rebuild. Returns vertices written.
uint32_t bjolt_soft_vertices(BJoltWorld *world, uint32_t body_raw, float *out_positions, uint32_t capacity)
{
	BodyLockRead vertex_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	if (!vertex_lock.Succeeded() || !vertex_lock.GetBody().IsSoftBody())
		return 0;
	const Body &soft_body = vertex_lock.GetBody();
	const SoftBodyMotionProperties *soft_props = static_cast<const SoftBodyMotionProperties *>(
		soft_body.GetMotionProperties());
	RVec3 body_position = soft_body.GetCenterOfMassPosition();
	uint32_t written = 0;
	for (const SoftBodyMotionProperties::Vertex &soft_vertex : soft_props->GetVertices())
	{
		if (written >= capacity)
			break;
		RVec3 world_vertex = body_position + soft_vertex.mPosition;
		out_positions[written * 3] = world_vertex.GetX();
		out_positions[written * 3 + 1] = world_vertex.GetY();
		out_positions[written * 3 + 2] = world_vertex.GetZ();
		++written;
	}
	return written;
}

uint32_t bjolt_soft_velocities(BJoltWorld *world, uint32_t body_raw, float *out_velocities, uint32_t capacity)
{
	BodyLockRead soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	const SoftBodyMotionProperties *soft_props = soft_motion_read(soft_lock);
	if (soft_props == nullptr || out_velocities == nullptr)
		return 0;
	uint32_t written = 0;
	for (const SoftBodyMotionProperties::Vertex &soft_vertex : soft_props->GetVertices())
	{
		if (written >= capacity)
			break;
		out_velocities[written * 3] = soft_vertex.mVelocity.GetX();
		out_velocities[written * 3 + 1] = soft_vertex.mVelocity.GetY();
		out_velocities[written * 3 + 2] = soft_vertex.mVelocity.GetZ();
		++written;
	}
	return written;
}

uint32_t bjolt_soft_inv_masses(BJoltWorld *world, uint32_t body_raw, float *out_inv_masses, uint32_t capacity)
{
	BodyLockRead soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	const SoftBodyMotionProperties *soft_props = soft_motion_read(soft_lock);
	if (soft_props == nullptr || out_inv_masses == nullptr)
		return 0;
	uint32_t written = 0;
	for (const SoftBodyMotionProperties::Vertex &soft_vertex : soft_props->GetVertices())
	{
		if (written >= capacity)
			break;
		out_inv_masses[written] = soft_vertex.mInvMass;
		++written;
	}
	return written;
}

// Pin/unpin live: zero mass nails a vertex, positive mass frees it.
// Jolt says only mass and velocity are safe to touch at runtime.
void bjolt_soft_set_inv_masses(BJoltWorld *world, uint32_t body_raw, const float *inv_masses, uint32_t count)
{
	BodyLockWrite soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	if (!soft_lock.Succeeded() || !soft_lock.GetBody().IsSoftBody() || inv_masses == nullptr)
		return;
	SoftBodyMotionProperties *soft_props = static_cast<SoftBodyMotionProperties *>(
		soft_lock.GetBody().GetMotionProperties());
	uint32_t vertex_total = (uint32_t)soft_props->GetVertices().size();
	for (uint32_t vertex_index = 0; vertex_index < count && vertex_index < vertex_total; ++vertex_index)
		soft_props->GetVertex(vertex_index).mInvMass = inv_masses[vertex_index];
}

uint32_t bjolt_soft_contacts(BJoltWorld *world, uint32_t body_raw, uint8_t *out_contacted, uint32_t capacity)
{
	BodyLockRead soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	const SoftBodyMotionProperties *soft_props = soft_motion_read(soft_lock);
	if (soft_props == nullptr || out_contacted == nullptr)
		return 0;
	uint32_t written = 0;
	for (const SoftBodyMotionProperties::Vertex &soft_vertex : soft_props->GetVertices())
	{
		if (written >= capacity)
			break;
		out_contacted[written] = soft_vertex.mHasContact ? 1 : 0;
		++written;
	}
	return written;
}

float bjolt_soft_pressure(BJoltWorld *world, uint32_t body_raw)
{
	BodyLockRead soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	const SoftBodyMotionProperties *soft_props = soft_motion_read(soft_lock);
	return (soft_props != nullptr) ? soft_props->GetPressure() : 0.0f;
}

void bjolt_soft_set_pressure(BJoltWorld *world, uint32_t body_raw, float pressure)
{
	BodyLockWrite soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	if (!soft_lock.Succeeded() || !soft_lock.GetBody().IsSoftBody())
		return;
	static_cast<SoftBodyMotionProperties *>(
		soft_lock.GetBody().GetMotionProperties())->SetPressure(pressure);
}

uint32_t bjolt_soft_iterations(BJoltWorld *world, uint32_t body_raw)
{
	BodyLockRead soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	const SoftBodyMotionProperties *soft_props = soft_motion_read(soft_lock);
	return (soft_props != nullptr) ? soft_props->GetNumIterations() : 0;
}

void bjolt_soft_set_iterations(BJoltWorld *world, uint32_t body_raw, uint32_t num_iterations)
{
	BodyLockWrite soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	if (!soft_lock.Succeeded() || !soft_lock.GetBody().IsSoftBody())
		return;
	static_cast<SoftBodyMotionProperties *>(
		soft_lock.GetBody().GetMotionProperties())->SetNumIterations(num_iterations);
}

float bjolt_soft_vertex_radius(BJoltWorld *world, uint32_t body_raw)
{
	BodyLockRead soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	const SoftBodyMotionProperties *soft_props = soft_motion_read(soft_lock);
	return (soft_props != nullptr) ? soft_props->GetVertexRadius() : 0.0f;
}

void bjolt_soft_set_vertex_radius(BJoltWorld *world, uint32_t body_raw, float vertex_radius)
{
	if (vertex_radius < 0.0f)
		return;
	BodyLockWrite soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	if (!soft_lock.Succeeded() || !soft_lock.GetBody().IsSoftBody())
		return;
	static_cast<SoftBodyMotionProperties *>(
		soft_lock.GetBody().GetMotionProperties())->SetVertexRadius(vertex_radius);
}

float bjolt_soft_volume(BJoltWorld *world, uint32_t body_raw)
{
	BodyLockRead soft_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	const SoftBodyMotionProperties *soft_props = soft_motion_read(soft_lock);
	return (soft_props != nullptr) ? soft_props->GetVolume() : 0.0f;
}

// Destroys a soft body. Never touches rigid bodies: order-independent.
//
// `RemoveBody` first, exactly like `bjolt_body_remove_destroy`: Jolt's
// `RemoveBodyInternal` requires the body to be out of the broadphase and
// inactive, and its `JPH_ASSERT`s are compiled out in the Distribution build.
// A body deleted while still listed in `mActiveBodies[EBodyType::SoftBody]`
// leaves a dangling id there, and the next `PhysicsSystem::Update` walks it —
// which is what a soft body that had actually been simulated used to do.
void bjolt_soft_destroy(BJoltWorld *world, uint32_t body_raw)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	BodyLockRead destroy_lock(world->physics_system->GetBodyLockInterface(), body_id);
	bool is_soft = destroy_lock.Succeeded() && destroy_lock.GetBody().IsSoftBody();
	destroy_lock.ReleaseLock();
	if (is_soft)
	{
		body_interface.RemoveBody(body_id);
		body_interface.DestroyBody(body_id);
	}
}

// Wind for one tick: uniform breeze over the whole sheet, pins hold the
// top so folds ripple through the constraints. Call every Fixed tick
// before the step. No-op on bad ids or rigid bodies.
void bjolt_soft_push(BJoltWorld *world, uint32_t body_raw,
	float force_x, float force_y, float force_z)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	BodyLockRead push_lock(world->physics_system->GetBodyLockInterface(), body_id);
	bool is_soft = push_lock.Succeeded() && push_lock.GetBody().IsSoftBody();
	push_lock.ReleaseLock();
	if (is_soft)
	{
		// Pushing means awake: a sleeping sheet would eat the breeze and
		// hang frozen. Activation is cheap; the push is the intent.
		body_interface.ActivateBody(body_id);
		body_interface.AddForce(body_id, Vec3(force_x, force_y, force_z));
	}
}

} // extern "C"
