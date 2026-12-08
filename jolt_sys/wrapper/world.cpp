// World lifetime, body construction/state, forces, and step event drains.

#include "internal.h"

// --------------------------------------------------------------------------
// Step listeners
// --------------------------------------------------------------------------

// Records contact begin/end + sensor overlap pairs during the step. Fixed
// caps (no allocation under solver locks); overflow drops the newest. Rust
// drains after each step.
static constexpr uint BJOLT_MAX_CONTACT_EVENTS = 256;

class BevyJoltContactListener final : public ContactListener {
public:
	uint32_t added_count = 0;
	uint32_t removed_count = 0;
	uint32_t sensor_begin_count = 0;
	uint32_t sensor_end_count = 0;
	uint32_t added_a[BJOLT_MAX_CONTACT_EVENTS] = {};
	uint32_t added_b[BJOLT_MAX_CONTACT_EVENTS] = {};
	uint32_t removed_a[BJOLT_MAX_CONTACT_EVENTS] = {};
	uint32_t removed_b[BJOLT_MAX_CONTACT_EVENTS] = {};
	uint32_t sensor_begin_a[BJOLT_MAX_CONTACT_EVENTS] = {};
	uint32_t sensor_begin_b[BJOLT_MAX_CONTACT_EVENTS] = {};
	uint32_t sensor_end_a[BJOLT_MAX_CONTACT_EVENTS] = {};
	uint32_t sensor_end_b[BJOLT_MAX_CONTACT_EVENTS] = {};

	void OnContactAdded(const Body &inBody1, const Body &inBody2, const ContactManifold &, ContactSettings &) override
	{
		if (added_count < BJOLT_MAX_CONTACT_EVENTS)
		{
			added_a[added_count] = inBody1.GetID().GetIndexAndSequenceNumber();
			added_b[added_count] = inBody2.GetID().GetIndexAndSequenceNumber();
			++added_count;
		}
	}

	void OnContactRemoved(const SubShapeIDPair &inPair) override
	{
		if (removed_count < BJOLT_MAX_CONTACT_EVENTS)
		{
			removed_a[removed_count] = inPair.GetBody1ID().GetIndexAndSequenceNumber();
			removed_b[removed_count] = inPair.GetBody2ID().GetIndexAndSequenceNumber();
			++removed_count;
		}
	}

	void OnContactPersisted(const Body &, const Body &, const ContactManifold &, ContactSettings &) override
	{
	}
};

// Sleep/wake transitions during the step. Same fixed-cap, drain-after-step
// rule as contacts: activations are rare, so 64 never fills in practice.
static constexpr uint BJOLT_MAX_ACTIVATION_EVENTS = 64;

class BevyJoltActivationListener final : public BodyActivationListener {
public:
	uint32_t slept_count = 0;
	uint32_t woke_count = 0;
	uint32_t slept_ids[BJOLT_MAX_ACTIVATION_EVENTS] = {};
	uint32_t woke_ids[BJOLT_MAX_ACTIVATION_EVENTS] = {};

	void OnBodyActivated(const BodyID &inBodyID, uint64) override
	{
		if (woke_count < BJOLT_MAX_ACTIVATION_EVENTS)
			woke_ids[woke_count++] = inBodyID.GetIndexAndSequenceNumber();
	}

	void OnBodyDeactivated(const BodyID &inBodyID, uint64) override
	{
		if (slept_count < BJOLT_MAX_ACTIVATION_EVENTS)
			slept_ids[slept_count++] = inBodyID.GetIndexAndSequenceNumber();
	}
};

// Jolt's type registry is process-wide, so bjolt_init runs once per process
// and every world shares it.
static bool g_jolt_initialized = false;

extern "C" {

// --------------------------------------------------------------------------
// World lifecycle
// --------------------------------------------------------------------------

// Idempotent, process-wide Jolt registration; call once before any world.
bool bjolt_init()
{
	if (g_jolt_initialized)
		return true;
	RegisterDefaultAllocator();
	Factory::sInstance = new Factory();
	RegisterTypes();
	g_jolt_initialized = true;
	return true;
}

BJoltWorld *bjolt_world_create_with_layers(uint layer_count, const uint8_t *collide_matrix,
	uint32_t max_bodies, uint32_t max_body_pairs, uint32_t max_contact_constraints,
	uint64_t temp_allocator_bytes)
{
	BJoltWorld *world = new BJoltWorld();
	if (layer_count == 0 || layer_count > MAX_OBJECT_LAYERS || collide_matrix == nullptr)
	{
		delete world;
		return nullptr;
	}
	// Budgets are fixed for the world's life: Jolt preallocates, never
	// grows. Zero means "pick the default" so older callers stay valid.
	if (max_bodies == 0)
		max_bodies = 10240;
	if (max_body_pairs == 0)
		max_body_pairs = 65536;
	if (max_contact_constraints == 0)
		max_contact_constraints = 20480;
	if (temp_allocator_bytes == 0)
		temp_allocator_bytes = 32ULL * 1024ULL * 1024ULL;
	world->collision_table.layer_count = layer_count;
	for (uint row = 0; row < layer_count; ++row)
		for (uint col = 0; col < layer_count; ++col)
			world->collision_table.collide_pairs[row][col] = collide_matrix[row * MAX_OBJECT_LAYERS + col] ? 1 : 0;
	world->broad_phase_interface.SetLayerCount(layer_count);
	world->object_vs_broad_phase_filter.SetTable(&world->collision_table);
	world->object_pair_filter.SetTable(&world->collision_table);
	world->temp_allocator = new TempAllocatorImpl((unsigned int)temp_allocator_bytes);
	const int thread_count = (int)std::thread::hardware_concurrency() - 1;
	world->job_system = new JobSystemThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers,
		thread_count > 0 ? thread_count : 1);
	world->physics_system = new PhysicsSystem();
	world->max_bodies = max_bodies;
	world->max_body_pairs = max_body_pairs;
	world->max_contact_constraints = max_contact_constraints;
	world->physics_system->Init(world->max_bodies, 0, world->max_body_pairs,
		world->max_contact_constraints,
		world->broad_phase_interface,
		world->object_vs_broad_phase_filter,
		world->object_pair_filter);
	world->contact_listener = new BevyJoltContactListener();
	world->physics_system->SetContactListener(world->contact_listener);
	world->activation_listener = new BevyJoltActivationListener();
	world->physics_system->SetBodyActivationListener(world->activation_listener);
	return world;
}

// Live body count for budget telemetry (pairs/contacts have no Jolt-side
// counter: size those by rule, watch bodies live).
uint32_t bjolt_world_body_count(BJoltWorld *world, uint32_t *out_max_bodies)
{
	if (world == nullptr)
		return 0;
	if (out_max_bodies != nullptr)
		*out_max_bodies = world->max_bodies;
	return world->physics_system->GetNumBodies();
}

// Advances the simulation one frame. `collision_steps` is the collision
// sub-step count: 1 for most scenes, more for fast bodies.
void bjolt_world_update(BJoltWorld *world, float delta_time, int collision_steps)
{
	world->physics_system->Update(delta_time, collision_steps, world->temp_allocator, world->job_system);
}

void bjolt_world_destroy(BJoltWorld *world)
{
	if (world == nullptr)
		return;
	// Characters own bodies in the physics system: release them first so
	// their destructors run against a live system, not a deleted one.
	world->rigid_character_registry.clear();
	world->character_registry.clear();
	// Same for ragdolls: each live Ragdoll destroys its bodies through the
	// physics system when its last Ref drops. Remove and clear the registry
	// now, while the system is alive; after the system is deleted that
	// destructor touches freed memory and the process dies on exit.
	for (Ref<Ragdoll> &ragdoll_slot : world->ragdoll_registry)
	{
		if (ragdoll_slot != nullptr)
			ragdoll_slot->RemoveFromPhysicsSystem();
	}
	world->ragdoll_registry.clear();
	delete world->contact_listener;
	delete world->activation_listener;
	delete world->physics_system;
	delete world->job_system;
	delete world->temp_allocator;
	delete world;
}

// Global gravity all bodies feel, scaled per body by its gravity factor.
// Jolt defaults to (0, -9.81, 0); this reads or replaces it at runtime.
void bjolt_set_gravity(BJoltWorld *world, float gravity_x, float gravity_y, float gravity_z)
{
	world->physics_system->SetGravity(Vec3(gravity_x, gravity_y, gravity_z));
}

void bjolt_world_gravity(BJoltWorld *world, float *out_gravity)
{
	Vec3 gravity = world->physics_system->GetGravity();
	out_gravity[0] = gravity.GetX();
	out_gravity[1] = gravity.GetY();
	out_gravity[2] = gravity.GetZ();
}

// --------------------------------------------------------------------------
// Body creation
// --------------------------------------------------------------------------

// Primitive shapes. Each creator returns 0 when the body budget is dry or
// Jolt rejects the shape. bjolt_create_floor is the legacy static floor slab
// centered at x = z = 0; the rest spawn at the given position.

uint32_t bjolt_create_floor(BJoltWorld *world, float half_x, float half_y, float half_z, float pos_y)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BoxShapeSettings shape_settings(Vec3(half_x, half_y, half_z));
	shape_settings.SetEmbedded();
	Shape::ShapeResult shape_result = shape_settings.Create();
	Ref<Shape> shape = shape_result.Get();
	BodyCreationSettings settings(shape, RVec3(0, pos_y, 0), Quat::sIdentity(), EMotionType::Static, (ObjectLayer)0);
	Body *body = body_interface.CreateBody(settings);
	BodyID body_id = body->GetID();
	body_interface.AddBody(body_id, EActivation::DontActivate);
	return body_id.GetIndexAndSequenceNumber();
}

uint32_t bjolt_create_sphere(BJoltWorld *world, float radius,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer, float density_kg_per_m3, float gravity_factor)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	SphereShapeSettings shape_settings(radius);
	shape_settings.mDensity = density_kg_per_m3;
	shape_settings.SetEmbedded();
	Shape::ShapeResult shape_result = shape_settings.Create();
	BodyCreationSettings settings(shape_result.Get(),
		RVec3(pos_x, pos_y, pos_z), Quat::sIdentity(), EMotionType::Dynamic, object_layer);
	Body *body = body_interface.CreateBody(settings);
	BodyID body_id = body->GetID();
	body_interface.AddBody(body_id, EActivation::Activate);
	return body_id.GetIndexAndSequenceNumber();
}

uint32_t bjolt_create_box(BJoltWorld *world, float half_x, float half_y, float half_z,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer, uint8_t motion,
	float density_kg_per_m3, float gravity_factor)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BoxShapeSettings shape_settings(Vec3(half_x, half_y, half_z));
	shape_settings.mDensity = density_kg_per_m3;
	shape_settings.SetEmbedded();
	Shape::ShapeResult shape_result = shape_settings.Create();
	Ref<Shape> shape = shape_result.Get();
	// 0 = static, 1 = kinematic, anything else = dynamic. Matches JoltMotion order.
	EMotionType motion_type = motion == 0 ? EMotionType::Static :
		(motion == 1 ? EMotionType::Kinematic : EMotionType::Dynamic);
	BodyCreationSettings settings(shape, RVec3(pos_x, pos_y, pos_z), Quat::sIdentity(), motion_type, object_layer);
	settings.mGravityFactor = gravity_factor;
	// Kinematic platforms driven every tick must never sleep, or MoveKinematic
	// stops producing velocity and riders fall off.
	settings.mAllowSleeping = (motion_type != EMotionType::Kinematic);
	BodyID body_id = body_interface.CreateAndAddBody(settings,
		motion_type == EMotionType::Static ? EActivation::DontActivate : EActivation::Activate);
	return body_id.GetIndexAndSequenceNumber();
}

uint32_t bjolt_create_capsule(BJoltWorld *world, float half_height, float radius,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer, float density_kg_per_m3, float gravity_factor)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	CapsuleShapeSettings shape_settings(half_height, radius);
	shape_settings.mDensity = density_kg_per_m3;
	shape_settings.SetEmbedded();
	Shape::ShapeResult shape_result = shape_settings.Create();
	BodyCreationSettings settings(shape_result.Get(),
		RVec3(pos_x, pos_y, pos_z), Quat::sIdentity(), EMotionType::Dynamic, object_layer);
	settings.mGravityFactor = gravity_factor;
	BodyID body_id = body_interface.CreateAndAddBody(settings, EActivation::Activate);
	return body_id.GetIndexAndSequenceNumber();
}

// Solid cylinder along Y: half_height to each flat face, radius around the
// axis. Matches Bevy's Cylinder primitive (radius, half height). Convex
// radius rounds the rim slightly; keep Jolt's default so rolling stays
// stable instead of catching on a sharp edge.
uint32_t bjolt_create_cylinder(BJoltWorld *world, float half_height, float radius,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer, float density_kg_per_m3, float gravity_factor)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	CylinderShapeSettings shape_settings(half_height, radius);
	shape_settings.mDensity = density_kg_per_m3;
	shape_settings.SetEmbedded();
	Shape::ShapeResult shape_result = shape_settings.Create();
	if (shape_result.HasError())
		return 0;
	BodyCreationSettings settings(shape_result.Get(),
		RVec3(pos_x, pos_y, pos_z), Quat::sIdentity(), EMotionType::Dynamic, object_layer);
	settings.mGravityFactor = gravity_factor;
	BodyID body_id = body_interface.CreateAndAddBody(settings, EActivation::Activate);
	return body_id.GetIndexAndSequenceNumber();
}

// Tapered cylinder (cone/frustum) along Y: half_height to each face,
// separate top/bottom radii. Equal radii behave like a plain cylinder.
uint32_t bjolt_create_tapered_cylinder(BJoltWorld *world, float half_height,
	float top_radius, float bottom_radius,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer, float density_kg_per_m3, float gravity_factor)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	TaperedCylinderShapeSettings shape_settings(half_height, top_radius, bottom_radius);
	shape_settings.mDensity = density_kg_per_m3;
	shape_settings.SetEmbedded();
	Shape::ShapeResult shape_result = shape_settings.Create();
	if (shape_result.HasError())
		return 0;
	BodyCreationSettings settings(shape_result.Get(),
		RVec3(pos_x, pos_y, pos_z), Quat::sIdentity(), EMotionType::Dynamic, object_layer);
	settings.mGravityFactor = gravity_factor;
	BodyID body_id = body_interface.CreateAndAddBody(settings, EActivation::Activate);
	return body_id.GetIndexAndSequenceNumber();
}

// Tapered capsule along Y: like a capsule but the two end spheres may have
// different radii. Equal radii behave like a plain capsule.
uint32_t bjolt_create_tapered_capsule(BJoltWorld *world, float half_height,
	float top_radius, float bottom_radius,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer, float density_kg_per_m3, float gravity_factor)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	TaperedCapsuleShapeSettings shape_settings(half_height, top_radius, bottom_radius);
	shape_settings.mDensity = density_kg_per_m3;
	shape_settings.SetEmbedded();
	Shape::ShapeResult shape_result = shape_settings.Create();
	if (shape_result.HasError())
		return 0;
	BodyCreationSettings settings(shape_result.Get(),
		RVec3(pos_x, pos_y, pos_z), Quat::sIdentity(), EMotionType::Dynamic, object_layer);
	settings.mGravityFactor = gravity_factor;
	BodyID body_id = body_interface.CreateAndAddBody(settings, EActivation::Activate);
	return body_id.GetIndexAndSequenceNumber();
}

uint32_t bjolt_create_plane(BJoltWorld *world,
	float normal_x, float normal_y, float normal_z, float constant,
	float half_extent, uint16_t object_layer)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	Plane plane(Vec3(normal_x, normal_y, normal_z), constant);
	BodyCreationSettings settings(new PlaneShape(plane, nullptr, half_extent),
		RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Static, object_layer);
	BodyID body_id = body_interface.CreateAndAddBody(settings, EActivation::DontActivate);
	return body_id.GetIndexAndSequenceNumber();
}

// One rigid body from box/sphere/capsule parts: offsets + quaternions pose
// each part relative to the body origin. Layout matches CompoundPartFfi.
struct BJoltCompoundPart {
	uint32_t part_kind;
	float part_half_x, part_half_y, part_half_z;
	float offset_x, offset_y, offset_z;
	float rot_x, rot_y, rot_z, rot_w;
};

uint32_t bjolt_create_compound(BJoltWorld *world,
	const BJoltCompoundPart *parts, uint32_t part_count,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer, uint8_t motion,
	float density_kg_per_m3, float gravity_factor)
{
	if (!bjolt_bodies_available(world))
		return 0;
	if (parts == nullptr || part_count == 0 || part_count > 16)
		return 0;
	StaticCompoundShapeSettings compound_settings;
	for (uint32_t part_index = 0; part_index < part_count; ++part_index)
	{
		const BJoltCompoundPart &part = parts[part_index];
		Ref<ConvexShapeSettings> part_settings;
		if (part.part_kind == 1)
			part_settings = new SphereShapeSettings(part.part_half_x);
		else if (part.part_kind == 2)
			part_settings = new CapsuleShapeSettings(part.part_half_x, part.part_half_y);
		else
			part_settings = new BoxShapeSettings(Vec3(part.part_half_x, part.part_half_y, part.part_half_z));
		part_settings->mDensity = density_kg_per_m3;
		part_settings->SetEmbedded();
		compound_settings.AddShape(
			Vec3(part.offset_x, part.offset_y, part.offset_z),
			Quat(part.rot_x, part.rot_y, part.rot_z, part.rot_w),
			part_settings);
	}
	Shape::ShapeResult shape_result = compound_settings.Create();
	if (shape_result.HasError())
		return 0;
	Ref<Shape> compound_shape = shape_result.Get();
	EMotionType motion_type = motion == 0 ? EMotionType::Static :
		(motion == 1 ? EMotionType::Kinematic : EMotionType::Dynamic);
	BodyCreationSettings settings(compound_shape, RVec3(pos_x, pos_y, pos_z),
		Quat::sIdentity(), motion_type, object_layer);
	settings.mGravityFactor = gravity_factor;
	settings.mAllowSleeping = (motion_type != EMotionType::Kinematic);
	BodyID body_id = world->physics_system->GetBodyInterface().CreateAndAddBody(settings,
		motion_type == EMotionType::Static ? EActivation::DontActivate : EActivation::Activate);
	return body_id.GetIndexAndSequenceNumber();
}

// Shrink-wrapped lump from a point soup: interior points fine, dents filled.
// Convex only, so dynamics can tumble it. 0 on empty input or cook failure.
uint32_t bjolt_create_hull(BJoltWorld *world,
	const float *points_xyz, uint32_t point_count,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer, uint8_t motion,
	float density_kg_per_m3, float gravity_factor)
{
	if (!bjolt_bodies_available(world))
		return 0;
	if (points_xyz == nullptr || point_count == 0)
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	Array<Vec3> hull_points;
	hull_points.reserve(point_count);
	for (uint32_t point_index = 0; point_index < point_count; ++point_index)
		hull_points.push_back(Vec3(
			points_xyz[point_index * 3], points_xyz[point_index * 3 + 1], points_xyz[point_index * 3 + 2]));
	ConvexHullShapeSettings hull_settings(hull_points);
	hull_settings.mDensity = density_kg_per_m3;
	hull_settings.SetEmbedded();
	Shape::ShapeResult shape_result = hull_settings.Create();
	if (shape_result.HasError())
		return 0;
	Ref<Shape> hull_shape = shape_result.Get();
	EMotionType motion_type = motion == 0 ? EMotionType::Static :
		(motion == 1 ? EMotionType::Kinematic : EMotionType::Dynamic);
	BodyCreationSettings settings(hull_shape, RVec3(pos_x, pos_y, pos_z), Quat::sIdentity(), motion_type, object_layer);
	settings.mGravityFactor = gravity_factor;
	settings.mAllowSleeping = (motion_type != EMotionType::Kinematic);
	BodyID body_id = body_interface.CreateAndAddBody(settings,
		motion_type == EMotionType::Static ? EActivation::DontActivate : EActivation::Activate);
	return body_id.GetIndexAndSequenceNumber();
}

// Exact-triangle static scenery: keeps every dent and hole, so dynamics
// only. Statics never integrate, so motion/density/gravity are ignored.
// 0 on empty input or cook failure.
uint32_t bjolt_create_mesh(BJoltWorld *world,
	const float *vertices_xyz, uint32_t vertex_count,
	const uint32_t *triangle_indices, uint32_t triangle_count,
	float pos_x, float pos_y, float pos_z, uint16_t object_layer)
{
	if (!bjolt_bodies_available(world))
		return 0;
	if (vertices_xyz == nullptr || vertex_count == 0
		|| triangle_indices == nullptr || triangle_count == 0)
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	VertexList mesh_vertices;
	mesh_vertices.reserve(vertex_count);
	for (uint32_t vertex_index = 0; vertex_index < vertex_count; ++vertex_index)
		mesh_vertices.push_back(Float3(
			vertices_xyz[vertex_index * 3], vertices_xyz[vertex_index * 3 + 1], vertices_xyz[vertex_index * 3 + 2]));
	IndexedTriangleList mesh_triangles;
	mesh_triangles.reserve(triangle_count);
	for (uint32_t triangle_index = 0; triangle_index < triangle_count; ++triangle_index)
		mesh_triangles.push_back(IndexedTriangle(
			triangle_indices[triangle_index * 3],
			triangle_indices[triangle_index * 3 + 1],
			triangle_indices[triangle_index * 3 + 2], 0));
	MeshShapeSettings mesh_settings(mesh_vertices, mesh_triangles);
	mesh_settings.SetEmbedded();
	Shape::ShapeResult shape_result = mesh_settings.Create();
	if (shape_result.HasError())
		return 0;
	Ref<Shape> mesh_shape = shape_result.Get();
	BodyCreationSettings settings(mesh_shape, RVec3(pos_x, pos_y, pos_z),
		Quat::sIdentity(), EMotionType::Static, object_layer);
	BodyID body_id = body_interface.CreateAndAddBody(settings, EActivation::DontActivate);
	return body_id.GetIndexAndSequenceNumber();
}

// Terrain grid: height per cell, one ground level per (x, z). Grid lookup
// instead of a tree walk, so big open ground stays cheap. Static only.
// Offset centers the grid under the spawn; scale maps cells to meters.
// 0 on empty input, non-square counts, or cook failure.
uint32_t bjolt_create_heightfield(BJoltWorld *world,
	const float *sample_heights, uint32_t sample_count, uint32_t grid_width,
	float cell_size, float pos_x, float pos_y, float pos_z, uint16_t object_layer)
{
	if (!bjolt_bodies_available(world))
		return 0;
	if (sample_heights == nullptr || sample_count == 0 || grid_width < 2
		|| sample_count != grid_width * grid_width || cell_size <= 0.0f)
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	float grid_extent = (float)(grid_width - 1) * cell_size;
	Vec3 field_offset(pos_x - grid_extent * 0.5f, pos_y, pos_z - grid_extent * 0.5f);
	Vec3 field_scale(cell_size, 1.0f, cell_size);
	HeightFieldShapeSettings field_settings(sample_heights, field_offset, field_scale, grid_width);
	field_settings.SetEmbedded();
	Shape::ShapeResult shape_result = field_settings.Create();
	if (shape_result.HasError())
		return 0;
	Ref<Shape> field_shape = shape_result.Get();
	BodyCreationSettings settings(field_shape, RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Static, object_layer);
	BodyID body_id = body_interface.CreateAndAddBody(settings, EActivation::DontActivate);
	return body_id.GetIndexAndSequenceNumber();
}

// --------------------------------------------------------------------------
// Body reads
// --------------------------------------------------------------------------

// True while the body is awake. Sleeping bodies stay solid and still collide;
// contact or an explicit wake brings them back.
bool bjolt_body_is_active(BJoltWorld *world, uint32_t body_id_raw)
{
	BodyID body_id(body_id_raw);
	return world->physics_system->GetBodyInterface().IsActive(body_id);
}

// Position is the center of mass, not the body origin (they differ when the
// shape is offset). Velocity and spin come from the same body lock.
void bjolt_body_state(BJoltWorld *world, uint32_t body_id_raw, float *out_position,
	float *out_velocity, float *out_angular_velocity)
{
	BodyID body_id(body_id_raw);
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	RVec3 position = body_interface.GetCenterOfMassPosition(body_id);
	Vec3 velocity = body_interface.GetLinearVelocity(body_id);
	Vec3 spin = body_interface.GetAngularVelocity(body_id);
	out_position[0] = position.GetX();
	out_position[1] = position.GetY();
	out_position[2] = position.GetZ();
	out_velocity[0] = velocity.GetX();
	out_velocity[1] = velocity.GetY();
	out_velocity[2] = velocity.GetZ();
	out_angular_velocity[0] = spin.GetX();
	out_angular_velocity[1] = spin.GetY();
	out_angular_velocity[2] = spin.GetZ();
}

// Full pose read for driving a Bevy Transform: position (center of mass),
// rotation, velocity, spin.
void bjolt_body_transform(BJoltWorld *world, uint32_t body_id_raw, float *out_position,
	float *out_rotation, float *out_velocity, float *out_angular_velocity)
{
	BodyID body_id(body_id_raw);
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	RVec3 position;
	Quat rotation;
	body_interface.GetPositionAndRotation(body_id, position, rotation);
	Vec3 velocity = body_interface.GetLinearVelocity(body_id);
	Vec3 spin = body_interface.GetAngularVelocity(body_id);
	out_position[0] = position.GetX();
	out_position[1] = position.GetY();
	out_position[2] = position.GetZ();
	out_rotation[0] = rotation.GetX();
	out_rotation[1] = rotation.GetY();
	out_rotation[2] = rotation.GetZ();
	out_rotation[3] = rotation.GetW();
	out_velocity[0] = velocity.GetX();
	out_velocity[1] = velocity.GetY();
	out_velocity[2] = velocity.GetZ();
	out_angular_velocity[0] = spin.GetX();
	out_angular_velocity[1] = spin.GetY();
	out_angular_velocity[2] = spin.GetZ();
}

// --------------------------------------------------------------------------
// Body mutation
// --------------------------------------------------------------------------

// Drives a kinematic body toward a target pose: Jolt derives the velocity
// from the delta so it pushes dynamics on contact. No-op on other motions.
void bjolt_move_kinematic(BJoltWorld *world, uint32_t body_raw,
	float pos_x, float pos_y, float pos_z,
	float rot_x, float rot_y, float rot_z, float rot_w,
	float delta_time)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	body_interface.MoveKinematic(body_id, RVec3(pos_x, pos_y, pos_z),
		Quat(rot_x, rot_y, rot_z, rot_w), delta_time);
	// MoveKinematic only auto-activates on nonzero derived velocity; at sine
	// extremes the delta vanishes, so keep it awake explicitly.
	body_interface.ActivateBody(body_id);
}

// Manual sleep: freezes the body where it stands. Still solid, still in the
// broadphase, wakes on contact. No-op on bad ids.
void bjolt_sleep_body(BJoltWorld *world, uint32_t body_raw)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	body_interface.DeactivateBody(BodyID(body_raw));
}

// Manual wake: rejoins the sim next step with velocities intact. No-op on
// bad ids.
void bjolt_wake_body(BJoltWorld *world, uint32_t body_raw)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	body_interface.ActivateBody(BodyID(body_raw));
}

// Live motion-type flip: 0 static (solid, unwakeable), 1 kinematic,
// 2 dynamic (rejoins with velocities intact). Static deactivates inside
// Jolt; non-static activates. No-op on bad ids.
void bjolt_set_motion_type(BJoltWorld *world, uint32_t body_raw, uint8_t motion_type)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	EMotionType jolt_motion = motion_type == 0 ? EMotionType::Static :
		(motion_type == 1 ? EMotionType::Kinematic : EMotionType::Dynamic);
	EActivation wake = jolt_motion == EMotionType::Static ?
		EActivation::DontActivate : EActivation::Activate;
	body_interface.SetMotionType(body_id, jolt_motion, wake);
}

// Returns false when the id names no live body: a stale id (its slot was
// recycled) or a double destroy. The check is not optional: Jolt's
// DestroyBodies indexes mBodies[id.GetIndex()] with no bounds check and no
// sequence check, and its only guards are JPH_ASSERTs, which the Distribution
// build compiles out — so an unchecked id frees whatever body now owns that
// slot. The Rust side turns false into a panic.
bool bjolt_body_remove_destroy(BJoltWorld *world, uint32_t body_id_raw)
{
	BodyID body_id(body_id_raw);
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyLockRead destroy_lock(world->physics_system->GetBodyLockInterface(), body_id);
	bool is_live = destroy_lock.Succeeded();
	destroy_lock.ReleaseLock();
	if (!is_live)
		return false;
	body_interface.RemoveBody(body_id);
	body_interface.DestroyBody(body_id);
	return true;
}

void bjolt_set_position(BJoltWorld *world, uint32_t body_raw,
	float pos_x, float pos_y, float pos_z)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	body_interface.SetPosition(body_id, RVec3(pos_x, pos_y, pos_z), EActivation::Activate);
}

// Full pose teleport: position + rotation in one call so the body never
// observes a half-moved frame. Activates the body. No-op on invalid ids.
void bjolt_set_position_rotation(BJoltWorld *world, uint32_t body_raw,
	float pos_x, float pos_y, float pos_z,
	float rot_x, float rot_y, float rot_z, float rot_w)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	body_interface.SetPositionAndRotation(body_id, RVec3(pos_x, pos_y, pos_z),
		Quat(rot_x, rot_y, rot_z, rot_w), EActivation::Activate);
}

// Applies the spawn rotation the wrapper drops at creation: creation bakes
// identity, so this rotates the live body into place before the first step.
// Activates the body so the new pose takes effect. No-op on invalid ids.
void bjolt_set_rotation(BJoltWorld *world, uint32_t body_raw,
	float rot_x, float rot_y, float rot_z, float rot_w)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	body_interface.SetRotation(body_id, Quat(rot_x, rot_y, rot_z, rot_w), EActivation::Activate);
}

// Direct velocity set: overwrites rather than accumulates, so a zero half
// means "stop on this axis", not "leave it alone". No-op on bad ids.
void bjolt_set_velocity(BJoltWorld *world, uint32_t body_raw,
	float lin_x, float lin_y, float lin_z,
	float ang_x, float ang_y, float ang_z)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	body_interface.SetLinearVelocity(body_id, Vec3(lin_x, lin_y, lin_z));
	body_interface.SetAngularVelocity(body_id, Vec3(ang_x, ang_y, ang_z));
}

// Per-axis velocity overwrite: linear-only and angular-only variants so one
// component can drive movement without wiping out spin, and vice versa.
// No-op on bad ids.
void bjolt_set_linear_velocity(BJoltWorld *world, uint32_t body_raw,
	float lin_x, float lin_y, float lin_z)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	body_interface.SetLinearVelocity(body_id, Vec3(lin_x, lin_y, lin_z));
}

void bjolt_set_angular_velocity(BJoltWorld *world, uint32_t body_raw,
	float ang_x, float ang_y, float ang_z)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	body_interface.SetAngularVelocity(body_id, Vec3(ang_x, ang_y, ang_z));
}

// Surface grip + bounciness on a live body. Applied right after bake (same
// as the spawn-rotation fix-up) and changeable at runtime. No-op on bad ids.
void bjolt_set_friction(BJoltWorld *world, uint32_t body_raw, float friction)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	body_interface.SetFriction(BodyID(body_raw), friction);
}

void bjolt_set_restitution(BJoltWorld *world, uint32_t body_raw, float restitution)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	body_interface.SetRestitution(BodyID(body_raw), restitution);
}

// Continuous collision detection: LinearCast sweeps the shape from start
// to destination so fast bodies stop at the first hit instead of
// tunneling. Applied at bake for flagged bodies, toggleable at runtime.
// No-op on bad ids.
void bjolt_set_ccd(BJoltWorld *world, uint32_t body_raw, bool use_ccd)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	body_interface.SetMotionQuality(BodyID(body_raw),
		use_ccd ? EMotionQuality::LinearCast : EMotionQuality::Discrete);
}

// Per-body gravity multiplier: scales world gravity for one body (0 = float,
// 1 = normal, 2 = double). Stored on the body's motion properties; the
// creation path bakes it in, this changes it on a live body. No-op on
// invalid ids.
void bjolt_set_gravity_factor(BJoltWorld *world, uint32_t body_raw, float gravity_factor)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	body_interface.SetGravityFactor(BodyID(body_raw), gravity_factor);
}

float bjolt_gravity_factor(BJoltWorld *world, uint32_t body_raw)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	return body_interface.GetGravityFactor(BodyID(body_raw));
}

// Linear + angular damping on a live body (0 = Jolt default glide, higher
// bleeds velocity faster). Ragdolls settle visibly instead of crawling.
void bjolt_body_set_damping(BJoltWorld *world, uint32_t body_raw, float linear_damping, float angular_damping)
{
	BodyLockWrite body_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	if (body_lock.Succeeded())
	{
		Body &body = body_lock.GetBody();
		if (!body.IsStatic())
		{
			body.GetMotionProperties()->SetLinearDamping(linear_damping);
			body.GetMotionProperties()->SetAngularDamping(angular_damping);
		}
	}
}

// Live density: rescale the body's mass properties to density × shape
// volume (inertia scales with the mass). No-op on bad or static ids.
void bjolt_body_set_density(BJoltWorld *world, uint32_t body_raw, float density_kg_per_m3)
{
	BodyLockWrite body_lock(world->physics_system->GetBodyLockInterface(), BodyID(body_raw));
	if (body_lock.Succeeded())
	{
		Body &body = body_lock.GetBody();
		if (!body.IsStatic())
		{
			MassProperties mass_properties = body.GetShape()->GetMassProperties();
			mass_properties.ScaleToMass(density_kg_per_m3 * body.GetShape()->GetVolume());
			body.GetMotionProperties()->SetMassProperties(
				body.GetMotionProperties()->GetAllowedDOFs(), mass_properties);
		}
	}
}

// Marks a body as a sensor: overlaps report through the contact listener
// but apply no collision response (trigger volumes, pickups, checkpoints).
void bjolt_body_set_sensor(BJoltWorld *world, uint32_t body_raw, bool is_sensor)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	body_interface.SetIsSensor(BodyID(body_raw), is_sensor);
}

// Stops two bodies colliding: one shared GroupFilterTable with both bodies
// in subgroups 0/1 and that pair disabled. Simple per-pair tables, not a
// global ragdoll group: enough for a limb chain.
void bjolt_bodies_no_collide(BJoltWorld *world, uint32_t body_a_raw, uint32_t body_b_raw)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_a(body_a_raw);
	BodyID body_b(body_b_raw);
	Ref<GroupFilterTable> pair_filter = new GroupFilterTable(2);
	pair_filter->DisableCollision(0, 1);
	static uint32_t next_group_id = 1;
	CollisionGroup::GroupID pair_group = next_group_id++;
	body_interface.SetCollisionGroup(body_a, CollisionGroup(pair_filter, pair_group, 0));
	body_interface.SetCollisionGroup(body_b, CollisionGroup(pair_filter, pair_group, 1));
}

// --------------------------------------------------------------------------
// Forces and impulses
// --------------------------------------------------------------------------

// One-shot linear + angular impulse at center of mass. Zero halves are
// skipped so callers pass one Vec3 pair for combined kicks. No-op on bad ids.
void bjolt_apply_impulse(BJoltWorld *world, uint32_t body_raw,
	float lin_x, float lin_y, float lin_z,
	float ang_x, float ang_y, float ang_z)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	Vec3 linear_impulse(lin_x, lin_y, lin_z);
	Vec3 angular_impulse(ang_x, ang_y, ang_z);
	if (!linear_impulse.IsNearZero())
		body_interface.AddImpulse(body_id, linear_impulse);
	if (!angular_impulse.IsNearZero())
		body_interface.AddAngularImpulse(body_id, angular_impulse);
}

// Persistent force + torque, applied every tick while the component is
// present. Jolt clears accumulated forces each step, so this re-adds them.
// Zero halves skipped. No-op on bad ids.
void bjolt_apply_force(BJoltWorld *world, uint32_t body_raw,
	float force_x, float force_y, float force_z,
	float torque_x, float torque_y, float torque_z)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	Vec3 push_force(force_x, force_y, force_z);
	Vec3 push_torque(torque_x, torque_y, torque_z);
	if (!push_force.IsNearZero())
		body_interface.AddForce(body_id, push_force);
	if (!push_torque.IsNearZero())
		body_interface.AddTorque(body_id, push_torque);
}

// Buoyancy push for one tick: Jolt computes the submerged volume under a
// flat surface and shoves the body up, with water drag on the wet part.
// Call every Fixed tick before the step for each floating body. No-op on
// bad ids.
void bjolt_apply_buoyancy(BJoltWorld *world, uint32_t body_raw,
	float surface_y, float buoyancy, float linear_drag, float angular_drag,
	float fluid_vel_x, float fluid_vel_y, float fluid_vel_z,
	float gravity_x, float gravity_y, float gravity_z, float delta_time)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	BodyID body_id(body_raw);
	RVec3 surface_position = body_interface.GetCenterOfMassPosition(body_id);
	surface_position.SetY(surface_y);
	body_interface.ApplyBuoyancyImpulse(body_id, surface_position, Vec3(0, 1, 0),
		buoyancy, linear_drag, angular_drag,
		Vec3(fluid_vel_x, fluid_vel_y, fluid_vel_z),
		Vec3(gravity_x, gravity_y, gravity_z), delta_time);
}

// --------------------------------------------------------------------------
// Step events
// --------------------------------------------------------------------------

// Drains one contact queue into flat body-id pairs and resets the count.
static uint32_t bjolt_drain_pairs(uint32_t *stored_a, uint32_t *stored_b, uint32_t &stored_count,
	uint32_t *out_a, uint32_t *out_b, uint32_t pair_capacity)
{
	uint32_t kept = stored_count < pair_capacity ? stored_count : pair_capacity;
	for (uint32_t pair_index = 0; pair_index < kept; ++pair_index)
	{
		out_a[pair_index] = stored_a[pair_index];
		out_b[pair_index] = stored_b[pair_index];
	}
	stored_count = 0;
	return kept;
}

uint32_t bjolt_drain_contact_added(BJoltWorld *world, uint32_t *out_a, uint32_t *out_b, uint32_t pair_capacity)
{
	if (world->contact_listener == nullptr || out_a == nullptr || out_b == nullptr || pair_capacity == 0)
		return 0;
	return bjolt_drain_pairs(world->contact_listener->added_a, world->contact_listener->added_b,
		world->contact_listener->added_count, out_a, out_b, pair_capacity);
}

uint32_t bjolt_drain_contact_removed(BJoltWorld *world, uint32_t *out_a, uint32_t *out_b, uint32_t pair_capacity)
{
	if (world->contact_listener == nullptr || out_a == nullptr || out_b == nullptr || pair_capacity == 0)
		return 0;
	return bjolt_drain_pairs(world->contact_listener->removed_a, world->contact_listener->removed_b,
		world->contact_listener->removed_count, out_a, out_b, pair_capacity);
}

// Drains slept/woke body ids and resets the counts. Single ids, not pairs.
uint32_t bjolt_drain_slept(BJoltWorld *world, uint32_t *out_ids, uint32_t id_capacity)
{
	if (world->activation_listener == nullptr || out_ids == nullptr || id_capacity == 0)
		return 0;
	uint32_t kept = world->activation_listener->slept_count < id_capacity ?
		world->activation_listener->slept_count : id_capacity;
	for (uint32_t id_index = 0; id_index < kept; ++id_index)
		out_ids[id_index] = world->activation_listener->slept_ids[id_index];
	world->activation_listener->slept_count = 0;
	return kept;
}

uint32_t bjolt_drain_woke(BJoltWorld *world, uint32_t *out_ids, uint32_t id_capacity)
{
	if (world->activation_listener == nullptr || out_ids == nullptr || id_capacity == 0)
		return 0;
	uint32_t kept = world->activation_listener->woke_count < id_capacity ?
		world->activation_listener->woke_count : id_capacity;
	for (uint32_t id_index = 0; id_index < kept; ++id_index)
		out_ids[id_index] = world->activation_listener->woke_ids[id_index];
	world->activation_listener->woke_count = 0;
	return kept;
}

} // extern "C"
