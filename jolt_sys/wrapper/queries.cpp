// Spatial queries: rays, points, overlaps, sweeps.

#include "internal.h"

extern "C" {

// --------------------------------------------------------------------------
// Spatial queries
// --------------------------------------------------------------------------

// Single-hit ray cast: fills the out params and returns true on a hit, false
// on a miss. Stops at the nearest blocking surface.
bool bjolt_cast_ray(BJoltWorld *world,
	float origin_x, float origin_y, float origin_z,
	float dir_x, float dir_y, float dir_z,
	uint32_t *out_hit_body, float *out_hit_fraction)
{
	const NarrowPhaseQuery &query = world->physics_system->GetNarrowPhaseQuery();
	RRayCast ray(RVec3(origin_x, origin_y, origin_z), Vec3(dir_x, dir_y, dir_z));
	RayCastResult hit;
	if (!query.CastRay(ray, hit))
		return false;
	*out_hit_body = hit.mBodyID.GetIndexAndSequenceNumber();
	*out_hit_fraction = hit.mFraction;
	return true;
}

// Batch query plumbing: `AllHitCollisionCollector` gathers every hit (cap
// the report, not the search: the count tells Rust the buffer overflowed).
// Contact-point arrays are flat xyz triplets; point queries leave the
// fraction array zeroed.
static uint32_t bjolt_write_ray_hits(const AllHitCollisionCollector<CastRayCollector> &collector,
	uint32_t *out_hit_bodies, float *out_hit_fractions, uint32_t hit_capacity)
{
	uint32_t hit_total = (uint32_t)collector.mHits.size();
	uint32_t hit_kept = hit_total < hit_capacity ? hit_total : hit_capacity;
	for (uint32_t hit_index = 0; hit_index < hit_kept; ++hit_index)
	{
		out_hit_bodies[hit_index] = collector.mHits[hit_index].mBodyID.GetIndexAndSequenceNumber();
		out_hit_fractions[hit_index] = collector.mHits[hit_index].mFraction;
	}
	return hit_total;
}

// Every body the ray passes through, sorted nearest-first. Returns the total
// found, which may exceed hit_capacity: the report is capped, the search is
// not.
uint32_t bjolt_cast_ray_all(BJoltWorld *world,
	float origin_x, float origin_y, float origin_z,
	float dir_x, float dir_y, float dir_z,
	uint32_t *out_hit_bodies, float *out_hit_fractions, uint32_t hit_capacity)
{
	if (out_hit_bodies == nullptr || out_hit_fractions == nullptr || hit_capacity == 0)
		return 0;
	const NarrowPhaseQuery &query = world->physics_system->GetNarrowPhaseQuery();
	RRayCast ray(RVec3(origin_x, origin_y, origin_z), Vec3(dir_x, dir_y, dir_z));
	AllHitCollisionCollector<CastRayCollector> collector;
	RayCastSettings ray_settings;
	query.CastRay(ray, ray_settings, collector);
	collector.Sort();
	return bjolt_write_ray_hits(collector, out_hit_bodies, out_hit_fractions, hit_capacity);
}

// Every body containing the point (solid shapes count as filled). Unsorted;
// point hits carry no fraction, so the fraction array is zeroed.
uint32_t bjolt_collide_point_all(BJoltWorld *world,
	float point_x, float point_y, float point_z,
	uint32_t *out_hit_bodies, float *out_hit_fractions, uint32_t hit_capacity)
{
	if (out_hit_bodies == nullptr || out_hit_fractions == nullptr || hit_capacity == 0)
		return 0;
	const NarrowPhaseQuery &query = world->physics_system->GetNarrowPhaseQuery();
	AllHitCollisionCollector<CollidePointCollector> collector;
	query.CollidePoint(RVec3(point_x, point_y, point_z), collector);
	// Point hits carry no fraction: report ids only, zero the fractions.
	uint32_t hit_total = (uint32_t)collector.mHits.size();
	uint32_t hit_kept = hit_total < hit_capacity ? hit_total : hit_capacity;
	for (uint32_t hit_index = 0; hit_index < hit_kept; ++hit_index)
	{
		out_hit_bodies[hit_index] = collector.mHits[hit_index].mBodyID.GetIndexAndSequenceNumber();
		out_hit_fractions[hit_index] = 0.0f;
	}
	return hit_total;
}

// Probe shape for overlap/sweep: box or sphere centered on its center of
// mass, identity rotation. Heap-own the shape for the call; the query never
// outlives it.
static Ref<Shape> bjolt_probe_shape(uint32_t probe_kind, float half_x, float half_y, float half_z)
{
	if (probe_kind == 1)
		return new SphereShape(half_x);
	return new BoxShape(Vec3(half_x, half_y, half_z));
}

// Every body overlapping the probe volume: box or sphere centered on the
// probe point with identity rotation. Reports depth and contact point.
uint32_t bjolt_overlap_shape_all(BJoltWorld *world,
	uint32_t probe_kind,
	float center_x, float center_y, float center_z,
	float probe_half_x, float probe_half_y, float probe_half_z,
	uint32_t *out_hit_bodies, float *out_hit_depths, float *out_contact_points, uint32_t hit_capacity)
{
	if (out_hit_bodies == nullptr || out_hit_depths == nullptr || out_contact_points == nullptr || hit_capacity == 0)
		return 0;
	const NarrowPhaseQuery &query = world->physics_system->GetNarrowPhaseQuery();
	Ref<Shape> probe_shape = bjolt_probe_shape(probe_kind, probe_half_x, probe_half_y, probe_half_z);
	RMat44 probe_pose = RMat44::sTranslation(RVec3(center_x, center_y, center_z));
	CollideShapeSettings collide_settings;
	AllHitCollisionCollector<CollideShapeCollector> collector;
	query.CollideShape(probe_shape, Vec3::sOne(), probe_pose, collide_settings, RVec3::sZero(), collector);
	uint32_t hit_total = (uint32_t)collector.mHits.size();
	uint32_t hit_kept = hit_total < hit_capacity ? hit_total : hit_capacity;
	for (uint32_t hit_index = 0; hit_index < hit_kept; ++hit_index)
	{
		const CollideShapeResult &hit = collector.mHits[hit_index];
		out_hit_bodies[hit_index] = hit.mBodyID2.GetIndexAndSequenceNumber();
		out_hit_depths[hit_index] = hit.mPenetrationDepth;
		out_contact_points[3 * hit_index] = hit.mContactPointOn2.GetX();
		out_contact_points[3 * hit_index + 1] = hit.mContactPointOn2.GetY();
		out_contact_points[3 * hit_index + 2] = hit.mContactPointOn2.GetZ();
	}
	return hit_total;
}

// Sweeps the probe volume along the direction and reports every body touched,
// nearest first, with the fraction and contact point of each hit.
uint32_t bjolt_cast_shape_all(BJoltWorld *world,
	uint32_t probe_kind,
	float center_x, float center_y, float center_z,
	float probe_half_x, float probe_half_y, float probe_half_z,
	float cast_dir_x, float cast_dir_y, float cast_dir_z,
	uint32_t *out_hit_bodies, float *out_hit_fractions, float *out_contact_points, uint32_t hit_capacity)
{
	if (out_hit_bodies == nullptr || out_hit_fractions == nullptr || out_contact_points == nullptr || hit_capacity == 0)
		return 0;
	const NarrowPhaseQuery &query = world->physics_system->GetNarrowPhaseQuery();
	Ref<Shape> probe_shape = bjolt_probe_shape(probe_kind, probe_half_x, probe_half_y, probe_half_z);
	RMat44 probe_start = RMat44::sTranslation(RVec3(center_x, center_y, center_z));
	RShapeCast shape_cast(probe_shape, Vec3::sOne(), probe_start, Vec3(cast_dir_x, cast_dir_y, cast_dir_z));
	ShapeCastSettings cast_settings;
	AllHitCollisionCollector<CastShapeCollector> collector;
	query.CastShape(shape_cast, cast_settings, RVec3::sZero(), collector);
	collector.Sort();
	uint32_t hit_total = (uint32_t)collector.mHits.size();
	uint32_t hit_kept = hit_total < hit_capacity ? hit_total : hit_capacity;
	for (uint32_t hit_index = 0; hit_index < hit_kept; ++hit_index)
	{
		const ShapeCastResult &hit = collector.mHits[hit_index];
		out_hit_bodies[hit_index] = hit.mBodyID2.GetIndexAndSequenceNumber();
		out_hit_fractions[hit_index] = hit.mFraction;
		out_contact_points[3 * hit_index] = hit.mContactPointOn2.GetX();
		out_contact_points[3 * hit_index + 1] = hit.mContactPointOn2.GetY();
		out_contact_points[3 * hit_index + 2] = hit.mContactPointOn2.GetZ();
	}
	return hit_total;
}

} // extern "C"
