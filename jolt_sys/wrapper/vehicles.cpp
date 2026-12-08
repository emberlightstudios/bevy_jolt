// Vehicles: wheeled, tracked, motorcycle, drives, wheel poses.

#include "internal.h"

extern "C" {

// --------------------------------------------------------------------------
// Vehicles
// --------------------------------------------------------------------------

// Full vehicle authoring: plain-data config structs cross the FFI (arrays
// would need lengths per call), one creator per controller kind.

// One (x, y) knot for a Jolt LinearCurve: Reserve + AddPoint per entry.
struct BJoltCurvePoint {
	float knot_x, knot_y;
};

// One wheel: base mount + suspension + tire. kind: 0 = wheeled (WV),
// 1 = tracked (TV). Friction curves cross as knot arrays; empty
// (count 0) keeps Jolt's tire-profile defaults.
struct BJoltWheelConfig {
	float pos_x, pos_y, pos_z;
	float susp_force_x, susp_force_y, susp_force_z;
	float susp_min_length, susp_max_length, susp_preload_length;
	float susp_frequency, susp_damping;
	float wheel_radius, wheel_width;
	float max_steer_angle_rad;
	float wheel_inertia, wheel_damping;
	float max_brake_torque, max_hand_brake_torque;
	// Tracked wheels only: plain friction pair instead of slip curves.
	float track_longitudinal_friction, track_lateral_friction;
	uint8_t kind;
	uint8_t long_curve_count, lat_curve_count;
	BJoltCurvePoint long_curve[BJOLT_MAX_CURVE_POINTS];
	BJoltCurvePoint lat_curve[BJOLT_MAX_CURVE_POINTS];
};

struct BJoltEngineConfig {
	float max_torque, min_rpm, max_rpm;
	float engine_inertia, engine_damping;
	// Normalized torque curve (RPM fraction -> torque ratio). Empty
	// keeps Jolt's 0.8 / 1.0 / 0.8 default.
	uint8_t torque_curve_count;
	BJoltCurvePoint torque_curve[BJOLT_MAX_CURVE_POINTS];
};

struct BJoltTransmissionConfig {
	uint8_t auto_mode; // 0 = manual, 1 = auto
	uint8_t gear_count; // forward gears used from gear_ratios
	uint8_t reverse_gear_count;
	float gear_ratios[BJOLT_MAX_VEHICLE_GEARS];
	float reverse_gear_ratios[BJOLT_MAX_VEHICLE_GEARS];
	float switch_time, clutch_release_time, switch_latency;
	float shift_up_rpm, shift_down_rpm, clutch_strength;
};

struct BJoltDifferentialConfig {
	int32_t left_wheel, right_wheel;
	float differential_ratio, left_right_split, limited_slip_ratio, engine_torque_ratio;
};

struct BJoltRollBarConfig {
	int32_t left_wheel, right_wheel;
	float stiffness;
};

// One track side (tank): which wheels belong, which one drives.
struct BJoltTrackConfig {
	uint8_t wheel_count;
	uint8_t wheel_indices[BJOLT_MAX_VEHICLE_WHEELS];
	uint8_t driven_wheel; // index into wheel_indices
	float track_inertia, track_damping, max_brake_torque, differential_ratio;
};

// Lean spring (motorcycle only): balance PID + smoothing.
struct BJoltLeanConfig {
	float max_lean_angle_rad;
	float lean_spring_constant, lean_spring_damping;
	float lean_integration_coefficient, lean_integration_decay, lean_smoothing;
};

// Shared chassis spawn: box body with a center-of-mass offset, owned by the
// physics system like every other body. Returns null when shape or body
// creation fails.
static Body *bjolt_spawn_vehicle_chassis(BodyInterface &body_interface,
	uint16_t object_layer, float pos_x, float pos_y, float pos_z,
	float half_x, float half_y, float half_z,
	float com_off_x, float com_off_y, float com_off_z, float mass_kg)
{
	RefConst<Shape> chassis_shape = OffsetCenterOfMassShapeSettings(
		Vec3(com_off_x, com_off_y, com_off_z),
		new BoxShape(Vec3(half_x, half_y, half_z))).Create().Get();
	if (chassis_shape == nullptr)
		return nullptr;
	BodyCreationSettings chassis_settings(chassis_shape, RVec3(pos_x, pos_y, pos_z),
		Quat::sIdentity(), EMotionType::Dynamic, object_layer);
	chassis_settings.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
	chassis_settings.mMassPropertiesOverride.mMass = mass_kg;
	Body *chassis = body_interface.CreateBody(chassis_settings);
	if (chassis == nullptr)
		return nullptr;
	body_interface.AddBody(chassis->GetID(), EActivation::Activate);
	return chassis;
}

// Fill a LinearCurve from FFI knots, replacing whatever was there.
static void bjolt_fill_curve(LinearCurve &curve, const BJoltCurvePoint *knots, int knot_count)
{
	curve.Clear();
	curve.Reserve(knot_count);
	for (int i = 0; i < knot_count; ++i)
		curve.AddPoint(knots[i].knot_x, knots[i].knot_y);
}

// One wheel from FFI config: wheeled (slip-curve tires) or tracked (plain
// friction pair). Caller pushes the returned ref into vehicle.mWheels.
static Ref<WheelSettings> bjolt_make_wheel(const BJoltWheelConfig &cfg)
{
	if (cfg.kind == 1)
	{
		Ref<WheelSettingsTV> wheel = new WheelSettingsTV;
		wheel->mPosition = Vec3(cfg.pos_x, cfg.pos_y, cfg.pos_z);
		wheel->mSuspensionMinLength = cfg.susp_min_length;
		wheel->mSuspensionMaxLength = cfg.susp_max_length;
		wheel->mSuspensionPreloadLength = cfg.susp_preload_length;
		wheel->mSuspensionSpring = SpringSettings(ESpringMode::FrequencyAndDamping, cfg.susp_frequency, cfg.susp_damping);
		wheel->mRadius = cfg.wheel_radius;
		wheel->mWidth = cfg.wheel_width;
		wheel->mLongitudinalFriction = cfg.track_longitudinal_friction;
		wheel->mLateralFriction = cfg.track_lateral_friction;
		return wheel;
	}
	Ref<WheelSettingsWV> wheel = new WheelSettingsWV;
	wheel->mPosition = Vec3(cfg.pos_x, cfg.pos_y, cfg.pos_z);
	wheel->mSuspensionForcePoint = Vec3(cfg.susp_force_x, cfg.susp_force_y, cfg.susp_force_z);
	wheel->mSuspensionMinLength = cfg.susp_min_length;
	wheel->mSuspensionMaxLength = cfg.susp_max_length;
	wheel->mSuspensionPreloadLength = cfg.susp_preload_length;
	wheel->mSuspensionSpring = SpringSettings(ESpringMode::FrequencyAndDamping, cfg.susp_frequency, cfg.susp_damping);
	wheel->mRadius = cfg.wheel_radius;
	wheel->mWidth = cfg.wheel_width;
	wheel->mMaxSteerAngle = cfg.max_steer_angle_rad;
	wheel->mInertia = cfg.wheel_inertia;
	wheel->mAngularDamping = cfg.wheel_damping;
	wheel->mMaxBrakeTorque = cfg.max_brake_torque;
	wheel->mMaxHandBrakeTorque = cfg.max_hand_brake_torque;
	// Non-empty curves replace Jolt's tire-profile defaults; empty keeps them.
	if (cfg.long_curve_count > 0)
		bjolt_fill_curve(wheel->mLongitudinalFriction, cfg.long_curve, cfg.long_curve_count);
	if (cfg.lat_curve_count > 0)
		bjolt_fill_curve(wheel->mLateralFriction, cfg.lat_curve, cfg.lat_curve_count);
	return wheel;
}

static void bjolt_fill_engine(VehicleEngineSettings &engine, const BJoltEngineConfig &cfg)
{
	engine.mMaxTorque = cfg.max_torque;
	engine.mMinRPM = cfg.min_rpm;
	engine.mMaxRPM = cfg.max_rpm;
	engine.mInertia = cfg.engine_inertia;
	engine.mAngularDamping = cfg.engine_damping;
	if (cfg.torque_curve_count > 0)
		bjolt_fill_curve(engine.mNormalizedTorque, cfg.torque_curve, cfg.torque_curve_count);
}

static void bjolt_fill_transmission(VehicleTransmissionSettings &gearbox, const BJoltTransmissionConfig &cfg)
{
	gearbox.mMode = cfg.auto_mode ? ETransmissionMode::Auto : ETransmissionMode::Manual;
	gearbox.mGearRatios.clear();
	for (int i = 0; i < cfg.gear_count && i < BJOLT_MAX_VEHICLE_GEARS; ++i)
		gearbox.mGearRatios.push_back(cfg.gear_ratios[i]);
	gearbox.mReverseGearRatios.clear();
	for (int i = 0; i < cfg.reverse_gear_count && i < BJOLT_MAX_VEHICLE_GEARS; ++i)
		gearbox.mReverseGearRatios.push_back(cfg.reverse_gear_ratios[i]);
	gearbox.mSwitchTime = cfg.switch_time;
	gearbox.mClutchReleaseTime = cfg.clutch_release_time;
	gearbox.mSwitchLatency = cfg.switch_latency;
	gearbox.mShiftUpRPM = cfg.shift_up_rpm;
	gearbox.mShiftDownRPM = cfg.shift_down_rpm;
	gearbox.mClutchStrength = cfg.clutch_strength;
}

static void bjolt_fill_differentials(VehicleDifferentialSettings *diffs, int diff_count,
	const BJoltDifferentialConfig *configs)
{
	for (int i = 0; i < diff_count; ++i)
	{
		diffs[i].mLeftWheel = configs[i].left_wheel;
		diffs[i].mRightWheel = configs[i].right_wheel;
		diffs[i].mDifferentialRatio = configs[i].differential_ratio;
		diffs[i].mLeftRightSplit = configs[i].left_right_split;
		diffs[i].mLimitedSlipRatio = configs[i].limited_slip_ratio;
		diffs[i].mEngineTorqueRatio = configs[i].engine_torque_ratio;
	}
}

// Shared tail: collision tester, step listener, registry. Tester radius
// follows the first wheel's width; all wheels share one width in practice.
static uint32_t bjolt_finish_vehicle(BJoltWorld *world, Body *chassis,
	VehicleConstraintSettings &vehicle, uint16_t object_layer, float tester_radius,
	uint32_t *out_body_raw, uint32_t *out_constraint_id)
{
	VehicleConstraint *vehicle_constraint = new VehicleConstraint(*chassis, vehicle);
	vehicle_constraint->SetVehicleCollisionTester(
		new VehicleCollisionTesterCastSphere(object_layer, tester_radius));
	// Registering adds the constraint; Jolt's constraint manager does not
	// dedupe, so a second AddConstraint would leave a dangling entry.
	uint32_t constraint_id = bjolt_register_constraint(world, vehicle_constraint);
	world->physics_system->AddStepListener(vehicle_constraint);
	*out_body_raw = chassis->GetID().GetIndexAndSequenceNumber();
	*out_constraint_id = constraint_id;
	return constraint_id;
}

// Fully specified wheeled vehicle: chassis box + N wheels + engine +
// transmission + differentials + anti-roll bars. Body frame X right, Y up,
// Z forward (matches Jolt's vehicle sample). Returns 0 on failure; the two
// out params stay untouched on failure.
uint32_t bjolt_create_wheeled_vehicle(BJoltWorld *world, uint16_t object_layer,
	float pos_x, float pos_y, float pos_z,
	float half_x, float half_y, float half_z,
	float com_off_x, float com_off_y, float com_off_z, float mass_kg,
	float max_pitch_roll_angle_rad, float tester_radius,
	const BJoltWheelConfig *wheels, uint8_t wheel_count,
	const BJoltEngineConfig *engine, const BJoltTransmissionConfig *gearbox,
	const BJoltDifferentialConfig *diffs, uint8_t diff_count,
	const BJoltRollBarConfig *roll_bars, uint8_t roll_bar_count,
	float limited_slip_ratio,
	uint32_t *out_body_raw, uint32_t *out_constraint_id)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	Body *chassis = bjolt_spawn_vehicle_chassis(body_interface, object_layer,
		pos_x, pos_y, pos_z, half_x, half_y, half_z,
		com_off_x, com_off_y, com_off_z, mass_kg);
	if (chassis == nullptr)
		return 0;
	VehicleConstraintSettings vehicle;
	vehicle.mUp = Vec3::sAxisY();
	vehicle.mForward = Vec3::sAxisZ();
	vehicle.mMaxPitchRollAngle = max_pitch_roll_angle_rad;
	int wheels_to_add = wheel_count < BJOLT_MAX_VEHICLE_WHEELS ? wheel_count : BJOLT_MAX_VEHICLE_WHEELS;
	for (int i = 0; i < wheels_to_add; ++i)
		vehicle.mWheels.push_back(bjolt_make_wheel(wheels[i]));
	WheeledVehicleControllerSettings *controller = new WheeledVehicleControllerSettings;
	bjolt_fill_engine(controller->mEngine, *engine);
	bjolt_fill_transmission(controller->mTransmission, *gearbox);
	int diffs_to_add = diff_count < BJOLT_MAX_VEHICLE_DIFFS ? diff_count : BJOLT_MAX_VEHICLE_DIFFS;
	controller->mDifferentials.resize(diffs_to_add);
	bjolt_fill_differentials(controller->mDifferentials.data(), diffs_to_add, diffs);
	controller->mDifferentialLimitedSlipRatio = limited_slip_ratio;
	vehicle.mController = controller;
	int bars_to_add = roll_bar_count < BJOLT_MAX_VEHICLE_ROLLBARS ? roll_bar_count : BJOLT_MAX_VEHICLE_ROLLBARS;
	for (int i = 0; i < bars_to_add; ++i)
	{
		VehicleAntiRollBar bar;
		bar.mLeftWheel = roll_bars[i].left_wheel;
		bar.mRightWheel = roll_bars[i].right_wheel;
		bar.mStiffness = roll_bars[i].stiffness;
		vehicle.mAntiRollBars.push_back(bar);
	}
	return bjolt_finish_vehicle(world, chassis, vehicle, object_layer,
		tester_radius, out_body_raw, out_constraint_id);
}

// Tank: tracked wheels grouped into left/right sides, each with its driven
// wheel. Same chassis deal as wheeled. Returns 0 on failure.
uint32_t bjolt_create_tracked_vehicle(BJoltWorld *world, uint16_t object_layer,
	float pos_x, float pos_y, float pos_z,
	float half_x, float half_y, float half_z,
	float com_off_x, float com_off_y, float com_off_z, float mass_kg,
	float max_pitch_roll_angle_rad, float tester_radius,
	const BJoltWheelConfig *wheels, uint8_t wheel_count,
	const BJoltEngineConfig *engine, const BJoltTransmissionConfig *gearbox,
	const BJoltTrackConfig *tracks,
	uint32_t *out_body_raw, uint32_t *out_constraint_id)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	Body *chassis = bjolt_spawn_vehicle_chassis(body_interface, object_layer,
		pos_x, pos_y, pos_z, half_x, half_y, half_z,
		com_off_x, com_off_y, com_off_z, mass_kg);
	if (chassis == nullptr)
		return 0;
	VehicleConstraintSettings vehicle;
	vehicle.mUp = Vec3::sAxisY();
	vehicle.mForward = Vec3::sAxisZ();
	vehicle.mMaxPitchRollAngle = max_pitch_roll_angle_rad;
	int wheels_to_add = wheel_count < BJOLT_MAX_VEHICLE_WHEELS ? wheel_count : BJOLT_MAX_VEHICLE_WHEELS;
	for (int i = 0; i < wheels_to_add; ++i)
		vehicle.mWheels.push_back(bjolt_make_wheel(wheels[i]));
	TrackedVehicleControllerSettings *controller = new TrackedVehicleControllerSettings;
	bjolt_fill_engine(controller->mEngine, *engine);
	bjolt_fill_transmission(controller->mTransmission, *gearbox);
	for (int side = 0; side < 2; ++side)
	{
		// Jolt wants the driven wheel as a global wheel index: resolve the
		// per-track offset through this side's member list.
		uint8_t driven_offset = tracks[side].driven_wheel < tracks[side].wheel_count
			? tracks[side].driven_wheel : 0;
		controller->mTracks[side].mDrivenWheel = tracks[side].wheel_indices[driven_offset];
		controller->mTracks[side].mWheels.clear();
		for (int i = 0; i < tracks[side].wheel_count && i < BJOLT_MAX_VEHICLE_WHEELS; ++i)
			controller->mTracks[side].mWheels.push_back(tracks[side].wheel_indices[i]);
		controller->mTracks[side].mInertia = tracks[side].track_inertia;
		controller->mTracks[side].mAngularDamping = tracks[side].track_damping;
		controller->mTracks[side].mMaxBrakeTorque = tracks[side].max_brake_torque;
		controller->mTracks[side].mDifferentialRatio = tracks[side].differential_ratio;
	}
	vehicle.mController = controller;
	return bjolt_finish_vehicle(world, chassis, vehicle, object_layer,
		tester_radius, out_body_raw, out_constraint_id);
}

// Motorcycle: wheeled pair plus the lean-spring balance controller. Same
// chassis deal. Returns 0 on failure.
uint32_t bjolt_create_motorcycle(BJoltWorld *world, uint16_t object_layer,
	float pos_x, float pos_y, float pos_z,
	float half_x, float half_y, float half_z,
	float com_off_x, float com_off_y, float com_off_z, float mass_kg,
	float max_pitch_roll_angle_rad, float tester_radius,
	const BJoltWheelConfig *wheels, uint8_t wheel_count,
	const BJoltEngineConfig *engine, const BJoltTransmissionConfig *gearbox,
	const BJoltDifferentialConfig *diffs, uint8_t diff_count,
	const BJoltLeanConfig *lean,
	uint32_t *out_body_raw, uint32_t *out_constraint_id)
{
	if (!bjolt_bodies_available(world))
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	Body *chassis = bjolt_spawn_vehicle_chassis(body_interface, object_layer,
		pos_x, pos_y, pos_z, half_x, half_y, half_z,
		com_off_x, com_off_y, com_off_z, mass_kg);
	if (chassis == nullptr)
		return 0;
	VehicleConstraintSettings vehicle;
	vehicle.mUp = Vec3::sAxisY();
	vehicle.mForward = Vec3::sAxisZ();
	vehicle.mMaxPitchRollAngle = max_pitch_roll_angle_rad;
	int wheels_to_add = wheel_count < BJOLT_MAX_VEHICLE_WHEELS ? wheel_count : BJOLT_MAX_VEHICLE_WHEELS;
	for (int i = 0; i < wheels_to_add; ++i)
		vehicle.mWheels.push_back(bjolt_make_wheel(wheels[i]));
	MotorcycleControllerSettings *controller = new MotorcycleControllerSettings;
	bjolt_fill_engine(controller->mEngine, *engine);
	bjolt_fill_transmission(controller->mTransmission, *gearbox);
	int diffs_to_add = diff_count < BJOLT_MAX_VEHICLE_DIFFS ? diff_count : BJOLT_MAX_VEHICLE_DIFFS;
	controller->mDifferentials.resize(diffs_to_add);
	bjolt_fill_differentials(controller->mDifferentials.data(), diffs_to_add, diffs);
	controller->mMaxLeanAngle = lean->max_lean_angle_rad;
	controller->mLeanSpringConstant = lean->lean_spring_constant;
	controller->mLeanSpringDamping = lean->lean_spring_damping;
	controller->mLeanSpringIntegrationCoefficient = lean->lean_integration_coefficient;
	controller->mLeanSpringIntegrationCoefficientDecay = lean->lean_integration_decay;
	controller->mLeanSmoothingFactor = lean->lean_smoothing;
	vehicle.mController = controller;
	return bjolt_finish_vehicle(world, chassis, vehicle, object_layer,
		tester_radius, out_body_raw, out_constraint_id);
}

static VehicleConstraint *bjolt_vehicle_at(BJoltWorld *world, uint32_t constraint_id)
{
	if (constraint_id == 0 || constraint_id > world->constraint_registry.size())
		return nullptr;
	Constraint *base = world->constraint_registry[constraint_id - 1];
	if (base == nullptr || base->GetSubType() != EConstraintSubType::Vehicle)
		return nullptr;
	return static_cast<VehicleConstraint *>(base);
}

// Live wheel poses for one vehicle constraint: world position + rotation per
// wheel, with steer, suspension travel, and roll baked in (the same
// transform Jolt's own samples draw cylinders with: model Y is the axle).
// Writes up to max_wheels entries of (3 position, 4 rotation) floats and
// returns how many were written; 0 on a bad constraint id.
uint32_t bjolt_vehicle_wheel_transforms(BJoltWorld *world, uint32_t constraint_id,
	float *out_positions, float *out_rotations, uint32_t max_wheels)
{
	VehicleConstraint *vehicle_constraint = bjolt_vehicle_at(world, constraint_id);
	if (vehicle_constraint == nullptr)
		return 0;
	const Wheels &wheels = vehicle_constraint->GetWheels();
	uint32_t count = (uint32_t)wheels.size() < max_wheels ? (uint32_t)wheels.size() : max_wheels;
	for (uint32_t wheel_index = 0; wheel_index < count; ++wheel_index)
	{
		RMat44 wheel_transform = vehicle_constraint->GetWheelWorldTransform(wheel_index,
			Vec3::sAxisY(), Vec3::sAxisX());
		RVec3 wheel_position = wheel_transform.GetTranslation();
		Quat wheel_rotation = wheel_transform.GetQuaternion();
		out_positions[wheel_index * 3 + 0] = wheel_position.GetX();
		out_positions[wheel_index * 3 + 1] = wheel_position.GetY();
		out_positions[wheel_index * 3 + 2] = wheel_position.GetZ();
		out_rotations[wheel_index * 4 + 0] = wheel_rotation.GetX();
		out_rotations[wheel_index * 4 + 1] = wheel_rotation.GetY();
		out_rotations[wheel_index * 4 + 2] = wheel_rotation.GetZ();
		out_rotations[wheel_index * 4 + 3] = wheel_rotation.GetW();
	}
	return count;
}

// Controller kind via the first wheel's settings type: Jolt RTTI lives on
// the settings (SerializableObject), not on VehicleController. Tracked
// wheels (TV) mean a TrackedVehicleController; wheeled wheels (WV) mean a
// WheeledVehicleController, which also covers MotorcycleController.
static bool bjolt_vehicle_is_tracked(VehicleConstraint *vehicle_constraint)
{
	if (vehicle_constraint->GetWheels().empty())
		return false;
	return IsKindOf(vehicle_constraint->GetWheels()[0]->GetSettings(), JPH_RTTI(WheelSettingsTV));
}

// Wheeled + motorcycle (same controller interface): gas, steer, foot brake,
// hand brake. No-op on bad ids or wrong controller kind.
void bjolt_vehicle_drive(BJoltWorld *world, uint32_t constraint_id,
	float forward, float right, float brake, float hand_brake)
{
	VehicleConstraint *vehicle_constraint = bjolt_vehicle_at(world, constraint_id);
	if (vehicle_constraint == nullptr || bjolt_vehicle_is_tracked(vehicle_constraint))
		return;
	WheeledVehicleController *wheeled =
		static_cast<WheeledVehicleController *>(vehicle_constraint->GetController());
	wheeled->SetDriverInput(forward, right, brake, hand_brake);
	// `SetDriverInput` only stores floats: a parked chassis asleep on the
	// ground never wakes, so late input (key press after settling) is
	// silently ignored. Wake on any live input; zero input may sleep.
	if (forward != 0.0f || right != 0.0f || brake != 0.0f || hand_brake != 0.0f)
		world->physics_system->GetBodyInterface().ActivateBody(vehicle_constraint->GetVehicleBody()->GetID());
}

// Tank: gas plus per-track multipliers (1 = full, -1 = reversed). Brake is
// the foot brake on both tracks. No-op on bad ids or wrong kind.
void bjolt_tracked_drive(BJoltWorld *world, uint32_t constraint_id,
	float forward, float left_ratio, float right_ratio, float brake)
{
	VehicleConstraint *vehicle_constraint = bjolt_vehicle_at(world, constraint_id);
	if (vehicle_constraint == nullptr || !bjolt_vehicle_is_tracked(vehicle_constraint))
		return;
	TrackedVehicleController *tracked =
		static_cast<TrackedVehicleController *>(vehicle_constraint->GetController());
	tracked->SetDriverInput(forward, left_ratio, right_ratio, brake);
	// Same wake-on-input as wheeled: a sleeping hull ignores stored input.
	if (forward != 0.0f || left_ratio != 1.0f || right_ratio != 1.0f || brake != 0.0f)
		world->physics_system->GetBodyInterface().ActivateBody(vehicle_constraint->GetVehicleBody()->GetID());
}

// Manual gearbox: gear (-1 reverse, 0 neutral, 1+ forward) plus clutch
// friction 0..1. Auto boxes ignore this. Wheeled covers motorcycle (same
// controller base). No-op on bad ids.
void bjolt_vehicle_shift(BJoltWorld *world, uint32_t constraint_id,
	int32_t gear, float clutch_friction)
{
	VehicleConstraint *vehicle_constraint = bjolt_vehicle_at(world, constraint_id);
	if (vehicle_constraint == nullptr)
		return;
	VehicleController *controller = vehicle_constraint->GetController();
	if (bjolt_vehicle_is_tracked(vehicle_constraint))
		static_cast<TrackedVehicleController *>(controller)->GetTransmission().Set(gear, clutch_friction);
	else
		static_cast<WheeledVehicleController *>(controller)->GetTransmission().Set(gear, clutch_friction);
}

} // extern "C"
