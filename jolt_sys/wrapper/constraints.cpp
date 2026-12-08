// Joints: two-body constraints, motors, path cart, removal.

#include "internal.h"

extern "C" {

// --------------------------------------------------------------------------
// Constraints
// --------------------------------------------------------------------------

// Every creator returns a 1-based id into the world's constraint registry, or
// 0 on failure (invalid body ids or rejected settings). Removing a constraint
// nulls its slot; ids are never reused.

// One Hermite spline knot: position plus tangent (arrival direction scaled
// by segment weight) and normal (track up). Jolt interpolates position,
// tangent, and normal between knots.
struct BJoltPathPoint {
	float pos_x, pos_y, pos_z;
	float tan_x, tan_y, tan_z;
	float nrm_x, nrm_y, nrm_z;
};

uint32_t bjolt_create_fixed_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw, uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	FixedConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mAutoDetectPoint = true;
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

uint32_t bjolt_create_distance_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float point1_x, float point1_y, float point1_z,
	float point2_x, float point2_y, float point2_z,
	float min_distance, float max_distance, uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	DistanceConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mPoint1 = RVec3(point1_x, point1_y, point1_z);
	settings.mPoint2 = RVec3(point2_x, point2_y, point2_z);
	settings.mMinDistance = min_distance;
	settings.mMaxDistance = max_distance;
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

uint32_t bjolt_create_hinge_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float point_x, float point_y, float point_z,
	float hinge_axis1_x, float hinge_axis1_y, float hinge_axis1_z,
	float normal_axis1_x, float normal_axis1_y, float normal_axis1_z,
	float hinge_axis2_x, float hinge_axis2_y, float hinge_axis2_z,
	float normal_axis2_x, float normal_axis2_y, float normal_axis2_z,
	float limits_min, float limits_max,
	float motor_frequency, float motor_damping, float motor_force_limit,
	uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	HingeConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mPoint1 = RVec3(point_x, point_y, point_z);
	settings.mPoint2 = RVec3(point_x, point_y, point_z);
	settings.mHingeAxis1 = Vec3(hinge_axis1_x, hinge_axis1_y, hinge_axis1_z);
	settings.mNormalAxis1 = Vec3(normal_axis1_x, normal_axis1_y, normal_axis1_z);
	settings.mHingeAxis2 = Vec3(hinge_axis2_x, hinge_axis2_y, hinge_axis2_z);
	settings.mNormalAxis2 = Vec3(normal_axis2_x, normal_axis2_y, normal_axis2_z);
	settings.mLimitsMin = limits_min;
	settings.mLimitsMax = limits_max;
	settings.mMotorSettings = MotorSettings(ESpringMode::FrequencyAndDamping, motor_frequency, motor_damping);
	settings.mMotorSettings.SetTorqueLimit(motor_force_limit);
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

uint32_t bjolt_create_point_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float point_x, float point_y, float point_z, uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	PointConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mPoint1 = RVec3(point_x, point_y, point_z);
	settings.mPoint2 = RVec3(point_x, point_y, point_z);
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

uint32_t bjolt_create_slider_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float slider_axis1_x, float slider_axis1_y, float slider_axis1_z,
	float normal_axis1_x, float normal_axis1_y, float normal_axis1_z,
	float slider_axis2_x, float slider_axis2_y, float slider_axis2_z,
	float normal_axis2_x, float normal_axis2_y, float normal_axis2_z,
	float limits_min, float limits_max,
	float motor_frequency, float motor_damping, float motor_force_limit,
	uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	SliderConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mAutoDetectPoint = true;
	settings.mSliderAxis1 = Vec3(slider_axis1_x, slider_axis1_y, slider_axis1_z);
	settings.mNormalAxis1 = Vec3(normal_axis1_x, normal_axis1_y, normal_axis1_z);
	settings.mSliderAxis2 = Vec3(slider_axis2_x, slider_axis2_y, slider_axis2_z);
	settings.mNormalAxis2 = Vec3(normal_axis2_x, normal_axis2_y, normal_axis2_z);
	settings.mLimitsMin = limits_min;
	settings.mLimitsMax = limits_max;
	settings.mMotorSettings = MotorSettings(ESpringMode::FrequencyAndDamping, motor_frequency, motor_damping);
	settings.mMotorSettings.SetForceLimit(motor_force_limit);
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

uint32_t bjolt_create_cone_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float point_x, float point_y, float point_z,
	float twist_axis1_x, float twist_axis1_y, float twist_axis1_z,
	float twist_axis2_x, float twist_axis2_y, float twist_axis2_z,
	float half_cone_angle, uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	ConeConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mPoint1 = RVec3(point_x, point_y, point_z);
	settings.mPoint2 = RVec3(point_x, point_y, point_z);
	settings.mTwistAxis1 = Vec3(twist_axis1_x, twist_axis1_y, twist_axis1_z);
	settings.mTwistAxis2 = Vec3(twist_axis2_x, twist_axis2_y, twist_axis2_z);
	settings.mHalfConeAngle = half_cone_angle;
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

uint32_t bjolt_create_swing_twist_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float position_x, float position_y, float position_z,
	float twist_axis1_x, float twist_axis1_y, float twist_axis1_z,
	float plane_axis1_x, float plane_axis1_y, float plane_axis1_z,
	float twist_axis2_x, float twist_axis2_y, float twist_axis2_z,
	float plane_axis2_x, float plane_axis2_y, float plane_axis2_z,
	float normal_half_cone_angle, float plane_half_cone_angle,
	float twist_min_angle, float twist_max_angle, uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	SwingTwistConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mPosition1 = RVec3(position_x, position_y, position_z);
	settings.mPosition2 = RVec3(position_x, position_y, position_z);
	settings.mTwistAxis1 = Vec3(twist_axis1_x, twist_axis1_y, twist_axis1_z);
	settings.mPlaneAxis1 = Vec3(plane_axis1_x, plane_axis1_y, plane_axis1_z);
	settings.mTwistAxis2 = Vec3(twist_axis2_x, twist_axis2_y, twist_axis2_z);
	settings.mPlaneAxis2 = Vec3(plane_axis2_x, plane_axis2_y, plane_axis2_z);
	settings.mNormalHalfConeAngle = normal_half_cone_angle;
	settings.mPlaneHalfConeAngle = plane_half_cone_angle;
	settings.mTwistMinAngle = twist_min_angle;
	settings.mTwistMaxAngle = twist_max_angle;
	// Motors start off: the drive call arms swing or twist on demand.
	// Same arming as the ragdoll build path; without torque limits the
	// drive branch spins against zero torque.
	settings.mSwingMotorSettings = MotorSettings(ESpringMode::FrequencyAndDamping, 8.0f, 1.0f);
	settings.mSwingMotorSettings.SetTorqueLimit(1.0e6f);
	settings.mTwistMotorSettings = MotorSettings(ESpringMode::FrequencyAndDamping, 8.0f, 1.0f);
	settings.mTwistMotorSettings.SetTorqueLimit(1.0e6f);
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

// Fully general six-DOF joint: per-axis limits (min > max fixes an axis,
// +-FLT_MAX frees it) plus an optional velocity motor per axis, selected by
// the `motor_axes` bitmask (bit 0 = translation X .. bit 5 = rotation Z).
// Returns 0 on failure.
uint32_t bjolt_create_six_dof(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float position1_x, float position1_y, float position1_z,
	float axis_x1_x, float axis_x1_y, float axis_x1_z,
	float axis_y1_x, float axis_y1_y, float axis_y1_z,
	float position2_x, float position2_y, float position2_z,
	float axis_x2_x, float axis_x2_y, float axis_x2_z,
	float axis_y2_x, float axis_y2_y, float axis_y2_z,
	float limit_min_tx, float limit_max_tx,
	float limit_min_ty, float limit_max_ty,
	float limit_min_tz, float limit_max_tz,
	float limit_min_rx, float limit_max_rx,
	float limit_min_ry, float limit_max_ry,
	float limit_min_rz, float limit_max_rz,
	uint8_t motor_axes,
	float motor_frequency, float motor_damping, float motor_force_limit,
	uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	SixDOFConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mPosition1 = RVec3(position1_x, position1_y, position1_z);
	settings.mAxisX1 = Vec3(axis_x1_x, axis_x1_y, axis_x1_z);
	settings.mAxisY1 = Vec3(axis_y1_x, axis_y1_y, axis_y1_z);
	settings.mPosition2 = RVec3(position2_x, position2_y, position2_z);
	settings.mAxisX2 = Vec3(axis_x2_x, axis_x2_y, axis_x2_z);
	settings.mAxisY2 = Vec3(axis_y2_x, axis_y2_y, axis_y2_z);
	float limit_mins[6] = { limit_min_tx, limit_min_ty, limit_min_tz, limit_min_rx, limit_min_ry, limit_min_rz };
	float limit_maxs[6] = { limit_max_tx, limit_max_ty, limit_max_tz, limit_max_rx, limit_max_ry, limit_max_rz };
	for (int axis = 0; axis < 6; ++axis)
	{
		settings.SetLimitedAxis((SixDOFConstraintSettings::EAxis)axis, limit_mins[axis], limit_maxs[axis]);
		if (motor_axes & (1 << axis))
		{
			settings.mMotorSettings[axis] = MotorSettings(ESpringMode::FrequencyAndDamping, motor_frequency, motor_damping);
			settings.mMotorSettings[axis].SetForceLimit(motor_force_limit);
		}
	}
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	// Settings carry no motor state (starts Off): arm each driven axis on
	// the live constraint so the drive retarget engages from tick one.
	SixDOFConstraint *six_dof = static_cast<SixDOFConstraint *>(constraint);
	for (int axis = 0; axis < 6; ++axis)
	{
		if (motor_axes & (1 << axis))
			six_dof->SetMotorState((SixDOFConstraintSettings::EAxis)axis, EMotorState::Velocity);
	}
	return bjolt_register_constraint(world, constraint);
}

uint32_t bjolt_create_pulley_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float body_point1_x, float body_point1_y, float body_point1_z,
	float fixed_point1_x, float fixed_point1_y, float fixed_point1_z,
	float body_point2_x, float body_point2_y, float body_point2_z,
	float fixed_point2_x, float fixed_point2_y, float fixed_point2_z,
	float ratio, float min_length, float max_length, uint8_t joint_space)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	PulleyConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mBodyPoint1 = RVec3(body_point1_x, body_point1_y, body_point1_z);
	settings.mFixedPoint1 = RVec3(fixed_point1_x, fixed_point1_y, fixed_point1_z);
	settings.mBodyPoint2 = RVec3(body_point2_x, body_point2_y, body_point2_z);
	settings.mFixedPoint2 = RVec3(fixed_point2_x, fixed_point2_y, fixed_point2_z);
	settings.mRatio = ratio;
	settings.mMinLength = min_length;
	settings.mMaxLength = max_length;
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

// Couples two hinged bodies through a gear ratio. Both bodies must already be
// pinned by hinge constraints (id1/id2); the gear then links their rotations.
// Returns 0 on failure or when the hinge ids are invalid.
uint32_t bjolt_create_gear_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float hinge_axis_x, float hinge_axis_y, float hinge_axis_z,
	float ratio, uint32_t hinge_id1, uint32_t hinge_id2, uint8_t joint_space)
{
	if (hinge_id1 == 0 || hinge_id1 > world->constraint_registry.size()
		|| hinge_id2 == 0 || hinge_id2 > world->constraint_registry.size())
		return 0;
	Constraint *hinge1 = world->constraint_registry[hinge_id1 - 1];
	Constraint *hinge2 = world->constraint_registry[hinge_id2 - 1];
	if (hinge1 == nullptr || hinge2 == nullptr)
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	GearConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mHingeAxis1 = Vec3(hinge_axis_x, hinge_axis_y, hinge_axis_z);
	settings.mHingeAxis2 = Vec3(hinge_axis_x, hinge_axis_y, hinge_axis_z);
	settings.mRatio = ratio;
	GearConstraint *constraint = static_cast<GearConstraint *>(
		body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw)));
	if (constraint == nullptr)
		return 0;
	constraint->SetConstraints(hinge1, hinge2);
	return bjolt_register_constraint(world, constraint);
}

// Links a spinning pinion to a sliding rack: pinion rotation drives rack
// travel. Pinion/rack hinge/slider constraints pass in as ids. Returns 0 on
// failure or invalid joint ids.
uint32_t bjolt_create_rack_pinion_constraint(BJoltWorld *world, uint32_t body1_raw, uint32_t body2_raw,
	float hinge_axis_x, float hinge_axis_y, float hinge_axis_z,
	float slider_axis_x, float slider_axis_y, float slider_axis_z,
	float ratio, uint32_t pinion_hinge_id, uint32_t rack_slider_id, uint8_t joint_space)
{
	if (pinion_hinge_id == 0 || pinion_hinge_id > world->constraint_registry.size()
		|| rack_slider_id == 0 || rack_slider_id > world->constraint_registry.size())
		return 0;
	Constraint *pinion = world->constraint_registry[pinion_hinge_id - 1];
	Constraint *rack = world->constraint_registry[rack_slider_id - 1];
	if (pinion == nullptr || rack == nullptr)
		return 0;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	RackAndPinionConstraintSettings settings;
	settings.mSpace = bjolt_decode_joint_space(joint_space);
	settings.mHingeAxis = Vec3(hinge_axis_x, hinge_axis_y, hinge_axis_z);
	settings.mSliderAxis = Vec3(slider_axis_x, slider_axis_y, slider_axis_z);
	settings.mRatio = ratio;
	RackAndPinionConstraint *constraint = static_cast<RackAndPinionConstraint *>(
		body_interface.CreateConstraint(&settings, BodyID(body1_raw), BodyID(body2_raw)));
	if (constraint == nullptr)
		return 0;
	constraint->SetConstraints(pinion, rack);
	return bjolt_register_constraint(world, constraint);
}

// Cart on a general Hermite spline: N knots through `points`, path-local
// (relative to the static body's frame, which starts at the world origin).
// `looping` closes the spline. `rotation_mode` maps to Jolt's
// `EPathRotationConstraintType` (0 free .. 5 fully constrained).
// Returns 0 on failure.
uint32_t bjolt_create_path_cart(BJoltWorld *world, uint32_t static_body_raw, uint32_t cart_body_raw,
	const BJoltPathPoint *points, uint8_t point_count, uint8_t looping,
	float motor_frequency, float motor_damping, float motor_force_limit, uint8_t rotation_mode)
{
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	Vec3 anchor = body_interface.GetPosition(BodyID(static_body_raw));
	int knots = point_count < BJOLT_MAX_PATH_POINTS ? point_count : BJOLT_MAX_PATH_POINTS;
	if (knots < 2)
		return 0;
	Ref<PathConstraintPathHermite> path = new PathConstraintPathHermite();
	for (int i = 0; i < knots; ++i)
		path->AddPoint(
			Vec3(points[i].pos_x, points[i].pos_y, points[i].pos_z) - anchor,
			Vec3(points[i].tan_x, points[i].tan_y, points[i].tan_z),
			Vec3(points[i].nrm_x, points[i].nrm_y, points[i].nrm_z));
	if (looping)
		path->SetIsLooping(true);
	PathConstraintSettings settings;
	settings.mPath = path;
	settings.mPositionMotorSettings = MotorSettings(ESpringMode::FrequencyAndDamping, motor_frequency, motor_damping);
	settings.mPositionMotorSettings.SetForceLimit(motor_force_limit);
	settings.mMaxFrictionForce = motor_force_limit;
	settings.mRotationConstraintType = (EPathRotationConstraintType)(rotation_mode > 5 ? 0 : rotation_mode);
	settings.mPathPosition = anchor - body_interface.GetCenterOfMassTransform(BodyID(static_body_raw)).GetTranslation();
	// Start the cart at the fraction nearest its spawn pose. The default
	// fraction 0 yanks a cart spawned mid-track toward the start; the motor
	// then drags it off the spline instead of locking on. Path points are
	// anchor-relative, so the path-local cart position is the cart offset
	// from the anchor, unrotated by the anchor.
	{
		Vec3 cart_world = body_interface.GetCenterOfMassPosition(BodyID(cart_body_raw));
		Quat anchor_rotation = body_interface.GetRotation(BodyID(static_body_raw));
		Vec3 cart_local = anchor_rotation.Inversed() * (cart_world - anchor);
		settings.mPathFraction = path->GetClosestPoint(cart_local, 0.0f);
	}
	TwoBodyConstraint *constraint = body_interface.CreateConstraint(
		&settings, BodyID(static_body_raw), BodyID(cart_body_raw));
	if (constraint == nullptr)
		return 0;
	return bjolt_register_constraint(world, constraint);
}

// Velocity motor on a slider/hinge constraint. Spring + limits were stored
// at creation from the Rust-side JointMotor; this only retargets speed.
// Returns false on invalid ids or wrong joint types.
bool bjolt_constraint_drive_at(BJoltWorld *world, uint32_t constraint_id, float target_velocity)
{
	if (constraint_id == 0 || constraint_id > world->constraint_registry.size())
		return false;
	Constraint *base = world->constraint_registry[constraint_id - 1];
	if (base == nullptr)
		return false;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	switch (base->GetSubType())
	{
	case EConstraintSubType::Slider:
	{
		SliderConstraint *slider = static_cast<SliderConstraint *>(base);
		slider->SetMotorState(EMotorState::Velocity);
		slider->SetTargetVelocity(target_velocity);
		break;
	}
	case EConstraintSubType::Hinge:
	{
		HingeConstraint *hinge = static_cast<HingeConstraint *>(base);
		hinge->SetMotorState(EMotorState::Velocity);
		hinge->SetTargetAngularVelocity(target_velocity);
		break;
	}
	case EConstraintSubType::Path:
	{
		PathConstraint *path = static_cast<PathConstraint *>(base);
		path->SetPositionMotorState(EMotorState::Velocity);
		path->SetTargetVelocity(target_velocity);
		if (path->GetMaxFrictionForce() <= 0.0f)
			path->SetMaxFrictionForce(1.0e9f);
		break;
	}
	case EConstraintSubType::SixDOF:
	{
		SixDOFConstraint *six_dof = static_cast<SixDOFConstraint *>(base);
		// Which axes carry a live motor was decided at creation: every axis
		// in Velocity state gets the new speed, others stay untouched.
		// Targets are absolute, not accumulated.
		Vec3 linear_velocity = six_dof->GetTargetVelocityCS();
		Vec3 angular_velocity = six_dof->GetTargetAngularVelocityCS();
		for (int axis = 0; axis < 6; ++axis)
		{
			if (six_dof->GetMotorState((SixDOFConstraintSettings::EAxis)axis) != EMotorState::Velocity)
				continue;
			if (axis == 0)
				linear_velocity.SetX(target_velocity);
			else if (axis == 1)
				linear_velocity.SetY(target_velocity);
			else if (axis == 2)
				linear_velocity.SetZ(target_velocity);
			else if (axis == 3)
				angular_velocity.SetX(target_velocity);
			else if (axis == 4)
				angular_velocity.SetY(target_velocity);
			else
				angular_velocity.SetZ(target_velocity);
		}
		six_dof->SetTargetVelocityCS(linear_velocity);
		six_dof->SetTargetAngularVelocityCS(angular_velocity);
		break;
	}
	default:
		return false;
	}
	// Retargeting alone doesn't wake a body the solver put to sleep at its
	// limit; kick both ends awake so the new direction actually starts.
	TwoBodyConstraint *paired = static_cast<TwoBodyConstraint *>(base);
	body_interface.ActivateBody(paired->GetBody1()->GetID());
	body_interface.ActivateBody(paired->GetBody2()->GetID());
	return true;
}

// Velocity motor on a swing-twist constraint. `axis` 0 = twist (spin about
// the constraint X axis), 1 = swing (sweep about constraint Y/Z); anything
// else stops both motors. Same convention as `bjolt_ragdoll_drive`.
// Returns false on invalid ids or non-swing-twist joints.
// NOTE: Jolt's twist is about constraint X (see `Quat::GetSwingTwist` and
// the powered test's `sTargetVelocityCS = (90deg, 0, 0)`): an earlier
// version drove twist on Y, which spun the motor against the wrong axis
// and froze every swing-twist cut at zero velocity.
bool bjolt_constraint_drive_swing_twist(BJoltWorld *world, uint32_t constraint_id, uint8_t axis, float target_velocity)
{
	if (constraint_id == 0 || constraint_id > world->constraint_registry.size())
		return false;
	Constraint *base = world->constraint_registry[constraint_id - 1];
	if (base == nullptr || base->GetSubType() != EConstraintSubType::SwingTwist)
		return false;
	BodyInterface &body_interface = world->physics_system->GetBodyInterface();
	SwingTwistConstraint *swing_twist = static_cast<SwingTwistConstraint *>(base);
	// Twist spins about constraint X; swing sweeps about constraint Y/Z.
	// Constraint-space directions (body 2's constraint frame).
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
		return true;
	}
	swing_twist->SetTargetAngularVelocityCS(swing_target + twist_target);
	TwoBodyConstraint *paired = static_cast<TwoBodyConstraint *>(base);
	body_interface.ActivateBody(paired->GetBody1()->GetID());
	body_interface.ActivateBody(paired->GetBody2()->GetID());
	return true;
}

// Debug: current path fraction of a path constraint. NaN on invalid ids
// or non-path joints.
float bjolt_constraint_path_fraction(BJoltWorld *world, uint32_t constraint_id)
{
	if (constraint_id == 0 || constraint_id > world->constraint_registry.size())
		return nanf("");
	Constraint *base = world->constraint_registry[constraint_id - 1];
	if (base == nullptr || base->GetSubType() != EConstraintSubType::Path)
		return nanf("");
	return static_cast<PathConstraint *>(base)->GetPathFraction();
}

// Debug: whether a path constraint's spline is looping. -1 on bad ids.
int bjolt_constraint_path_looping(BJoltWorld *world, uint32_t constraint_id)
{
	if (constraint_id == 0 || constraint_id > world->constraint_registry.size())
		return -1;
	Constraint *base = world->constraint_registry[constraint_id - 1];
	if (base == nullptr || base->GetSubType() != EConstraintSubType::Path)
		return -1;
	return static_cast<PathConstraint *>(base)->GetPath()->IsLooping() ? 1 : 0;
}

// Removes and releases a constraint. Vehicle constraints also drop their
// step listener; leaving it registered would outlive the constraint.
void bjolt_remove_constraint(BJoltWorld *world, uint32_t constraint_id)
{
	if (constraint_id == 0 || constraint_id > world->constraint_registry.size())
		return;
	Ref<Constraint> &entry = world->constraint_registry[constraint_id - 1];
	if (entry == nullptr)
		return;
	if (entry->GetSubType() == EConstraintSubType::Vehicle)
		world->physics_system->RemoveStepListener(static_cast<VehicleConstraint *>(entry.GetPtr()));
	world->physics_system->RemoveConstraint(entry);
	entry = nullptr;
}

} // extern "C"
