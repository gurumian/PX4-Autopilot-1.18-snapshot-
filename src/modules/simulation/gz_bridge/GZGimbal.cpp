// #define DEBUG_BUILD
#include "GZGimbal.hpp"

#include <px4_platform_common/defines.h>
#include <lib/mathlib/mathlib.h>

bool GZGimbal::init(const std::string &world_name, const std::string &model_name)
{
	// Gazebo communication
	const std::string gimbal_roll_topic = "/model/" + model_name + "/command/gimbal_roll";
	_gimbal_roll_cmd_publisher = _node.Advertise<gz::msgs::Double>(gimbal_roll_topic);

	if (!_gimbal_roll_cmd_publisher.Valid()) {
		PX4_ERR("failed to advertise %s", gimbal_roll_topic.c_str());
		return false;
	}

	const std::string gimbal_pitch_topic = "/model/" + model_name + "/command/gimbal_pitch";
	_gimbal_pitch_cmd_publisher = _node.Advertise<gz::msgs::Double>(gimbal_pitch_topic);

	if (!_gimbal_pitch_cmd_publisher.Valid()) {
		PX4_ERR("failed to advertise %s", gimbal_pitch_topic.c_str());
		return false;
	}

	const std::string gimbal_yaw_topic = "/model/" + model_name + "/command/gimbal_yaw";
	_gimbal_yaw_cmd_publisher = _node.Advertise<gz::msgs::Double>(gimbal_yaw_topic);

	if (!_gimbal_yaw_cmd_publisher.Valid()) {
		PX4_ERR("failed to advertise %s", gimbal_yaw_topic.c_str());
		return false;
	}

	const std::string gimbal_imu_topic = "/world/" + world_name + "/model/" + model_name +
					     "/link/camera_link/sensor/camera_imu/imu";

	if (!_node.Subscribe(gimbal_imu_topic, &GZGimbal::gimbalIMUCallback, this)) {
		PX4_ERR("failed to subscribe to %s", gimbal_imu_topic.c_str());
		return false;
	}

	// Mount parameters
	_mnt_range_roll_handle = param_find("MNT_RANGE_ROLL");
	_mnt_max_pitch_handle = param_find("MNT_MAX_PITCH");
	_mnt_min_pitch_handle = param_find("MNT_MIN_PITCH");
	_mnt_range_yaw_handle = param_find("MNT_RANGE_YAW");
	_mnt_mode_out_handle = param_find("MNT_MODE_OUT");
	_gmb_mroll_handle = param_find("SIM_GZ_MNT_R");
	_gmb_mpitch_handle = param_find("SIM_GZ_MNT_P");
	_gmb_myaw_handle = param_find("SIM_GZ_MNT_Y");

	if (_mnt_range_roll_handle == PARAM_INVALID ||
	    _mnt_max_pitch_handle == PARAM_INVALID ||
	    _mnt_min_pitch_handle == PARAM_INVALID ||
	    _mnt_range_yaw_handle == PARAM_INVALID ||
	    _mnt_mode_out_handle == PARAM_INVALID ||
	    _gmb_mroll_handle == PARAM_INVALID ||
	    _gmb_mpitch_handle == PARAM_INVALID ||
	    _gmb_myaw_handle == PARAM_INVALID) {
		return false;
	}

	pthread_mutex_init(&_node_mutex, nullptr);

	updateParameters();

	// Locked axes must track vehicle attitude, so this is faster than the 5 Hz gimbal loop.
	ScheduleOnInterval(20_ms); // @50Hz

	// Schedule on vehicle command messages
	if (!_vehicle_command_sub.registerCallback()) {
		return false;
	}

	return true;
}

void GZGimbal::Run()
{
	pthread_mutex_lock(&_node_mutex);

	const hrt_abstime now = hrt_absolute_time();
	const float dt = (now - _last_time_update) / 1e6f;
	_last_time_update = now;

	updateParameters();

	const bool new_sp = pollSetpoint();
	const bool lock_updated = applyLockToJoints();

	if (new_sp || lock_updated) {
		// gimbal_v4l2 / gimbal SDF joint axes are not all +X/+Y/+Z:
		//   roll  joint axis = (-1, 0, 0)  → negate MAVLink/roll cmd
		//   pitch joint axis = ( 0, 1, 0)  → as-is
		//   yaw   joint axis = ( 0, 0,-1)  → negate MAVLink/yaw cmd
		// Keep _*_stp / mount_orientation in MAVLink logical frame; flip only
		// for Gazebo. Without this, small forward cues look fine but large
		// off-boresight yaw (T1/T2 after pass) pans the wrong way.
		publishJointCommand(_gimbal_roll_cmd_publisher, _roll_stp, _roll_rate_stp, _last_roll_stp, _roll_min, _roll_max, dt,
				    -1.f);
		publishJointCommand(_gimbal_pitch_cmd_publisher, _pitch_stp, _pitch_rate_stp, _last_pitch_stp, math::radians(_mnt_min_pitch), math::radians(_mnt_max_pitch),
				    dt, 1.f);
		publishJointCommand(_gimbal_yaw_cmd_publisher, _yaw_stp, _yaw_rate_stp, _last_yaw_stp, _yaw_min, _yaw_max, dt,
				    -1.f);
	}

	// Joint angles commanded to Gazebo (≈ sim articulation). Always publish so GCS
	// can visualize hubs; MNT_MODE_OUT=2 otherwise skips gimbal module mount_orientation.
	publishMountOrientation();

	if (_mnt_mode_out == 2) {
		// We have a Mavlink gimbal capable of sending messages
		publishDeviceInfo();
		publishDeviceAttitude();
	}

	pthread_mutex_unlock(&_node_mutex);
}

void GZGimbal::stop()
{
	ScheduleClear();
}

void GZGimbal::gimbalIMUCallback(const gz::msgs::IMU &IMU_data)
{
	pthread_mutex_lock(&_node_mutex);

	static const matrix::Quatf q_FLU_to_FRD = matrix::Quatf(0.0f, 1.0f, 0.0f, 0.0f);
	static const matrix::Quatf q_ENU_to_NED = matrix::Quatf(0.0f, cosf(M_PI_4_F), cosf(M_PI_4_F), 0.0f);

	// Get the gimbal orientation. Gimbal frame is FLU in Gazebo, reference frame is ENU in Gazebo
	const matrix::Quatf q_gimbal_FLU = matrix::Quatf(IMU_data.orientation().w(),
					   IMU_data.orientation().x(),
					   IMU_data.orientation().y(),
					   IMU_data.orientation().z());

	_q_gimbal = q_ENU_to_NED * q_gimbal_FLU * q_FLU_to_FRD.inversed();

	matrix::Vector3f rate = q_FLU_to_FRD.rotateVector(matrix::Vector3f(IMU_data.angular_velocity().x(),
				IMU_data.angular_velocity().y(),
				IMU_data.angular_velocity().z()));

	_gimbal_rate[0] = rate(0);
	_gimbal_rate[1] = rate(1);
	_gimbal_rate[2] = rate(2);

	pthread_mutex_unlock(&_node_mutex);
}

void GZGimbal::updateParameters()
{
	param_get(_mnt_range_roll_handle, &_mnt_range_roll);
	param_get(_mnt_max_pitch_handle, &_mnt_max_pitch);
	param_get(_mnt_min_pitch_handle, &_mnt_min_pitch);
	param_get(_mnt_range_yaw_handle, &_mnt_range_yaw);
	param_get(_mnt_mode_out_handle, &_mnt_mode_out);
	param_get(_gmb_mroll_handle, &_mount_roll);
	param_get(_gmb_mpitch_handle, &_mount_pitch);
	param_get(_gmb_myaw_handle, &_mount_yaw);
}

bool GZGimbal::pollSetpoint()
{
	if (_gimbal_device_set_attitude_sub.updated()) {
		gimbal_device_set_attitude_s msg;

		if (_gimbal_device_set_attitude_sub.copy(&msg)) {
			// Rate-only manual control publishes NaN q; do not convert that through
			// Euler (undefined) — keep angle setpoints NaN so release can hold.
			const matrix::Quatf q(msg.q);

			_gimbal_device_flags = msg.flags;
			_roll_rate_stp = msg.angular_velocity_x;
			_pitch_rate_stp = msg.angular_velocity_y;
			_yaw_rate_stp = msg.angular_velocity_z;

			if (PX4_ISFINITE(q(0)) && PX4_ISFINITE(q(1)) && PX4_ISFINITE(q(2)) && PX4_ISFINITE(q(3))) {
				const bool lock_roll = msg.flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_ROLL_LOCK;
				const bool lock_pitch = msg.flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_PITCH_LOCK;
				const bool lock_yaw = msg.flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_LOCK;

				if (lock_roll || lock_pitch || lock_yaw) {
					// At least one axis is earth-frame. Joints are filled per axis in applyLockToJoints().
					_q_earth_stp = q;
					_earth_stp_valid = true;

				} else {
					// Body frame (FPV, or Follow yaw): quaternion components are joint angles.
					_earth_stp_valid = false;
					const matrix::Eulerf gimbal_att_stp(q);
					_roll_stp = gimbal_att_stp.phi();
					_pitch_stp = gimbal_att_stp.theta();
					_yaw_stp = gimbal_att_stp.psi();
				}

			} else {
				_earth_stp_valid = false;
				_roll_stp = NAN;
				_pitch_stp = NAN;
				_yaw_stp = NAN;
			}

			return true;
		}

	} else if (_gimbal_controls_sub.updated()) {
		gimbal_controls_s msg;

		if (_gimbal_controls_sub.copy(&msg)) {
			_earth_stp_valid = false;
			_gimbal_device_flags = 0;
			// map control inputs from [-1;1] to [min_angle; max_angle] using the range parameters
			_roll_stp = math::constrain(math::radians(msg.control[msg.INDEX_ROLL] * _mnt_range_roll / 2), _roll_min, _roll_max);
			_pitch_stp = math::radians(math::constrain(_mnt_min_pitch + 0.5f * (msg.control[msg.INDEX_PITCH] + 1.f) *
						   (_mnt_max_pitch - _mnt_min_pitch),
						   _mnt_min_pitch,
						   _mnt_max_pitch));
			_yaw_stp = math::constrain(math::radians(msg.control[msg.INDEX_YAW] * _mnt_range_yaw / 2), _yaw_min, _yaw_max);

			return true;
		}
	}

	return false;
}

bool GZGimbal::applyLockToJoints()
{
	const bool lock_roll = _gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_ROLL_LOCK;
	const bool lock_pitch = _gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_PITCH_LOCK;
	const bool lock_yaw = _gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_LOCK;

	if (!_earth_stp_valid || !(lock_roll || lock_pitch || lock_yaw)) {
		return false;
	}

	vehicle_attitude_s att{};

	if (!_vehicle_attitude_sub.copy(&att)) {
		return false;
	}

	// Each LOCK bit is its own frame (MAVLink gimbal v2):
	//   set  — earth angle; subtract vehicle Euler so the axis does not follow the airframe
	//   clear — body angle; the axis tracks the airframe
	// lock:   roll+pitch+yaw locked (inertial pointing)
	// follow: roll+pitch locked (horizon), yaw clear (tracks heading)
	// fpv:    no bits; pollSetpoint already stored body joints
	const matrix::Eulerf veh(matrix::Quatf(att.q));
	const matrix::Eulerf sp(_q_earth_stp);
	const float veh_e[3] = {veh.phi(), veh.theta(), veh.psi()};
	const float sp_e[3] = {sp.phi(), sp.theta(), sp.psi()};
	const bool locked[3] = {lock_roll, lock_pitch, lock_yaw};
	const float mount[3] = {_mount_roll, _mount_pitch, _mount_yaw};
	float *joint[3] = {&_roll_stp, &_pitch_stp, &_yaw_stp};

	for (int i = 0; i < 3; i++) {
		float angle = sp_e[i];

		if (locked[i]) {
			angle -= veh_e[i];
		}

		angle -= mount[i];
		*joint[i] = matrix::wrap_pi(angle);
	}

	return true;
}

void GZGimbal::publishDeviceInfo()
{
	if (_vehicle_command_sub.updated()) {
		vehicle_command_s cmd;
		_vehicle_command_sub.copy(&cmd);

		if (cmd.command == vehicle_command_s::VEHICLE_CMD_REQUEST_MESSAGE &&
		    (uint16_t)cmd.param1 == vehicle_command_s::VEHICLE_CMD_GIMBAL_DEVICE_INFORMATION) {
			// Acknowledge the command
			vehicle_command_ack_s command_ack{};

			command_ack.command = cmd.command;
			command_ack.result = (uint8_t)vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED;
			command_ack.target_system = cmd.source_system;
			command_ack.target_component = cmd.source_component;
			command_ack.timestamp = hrt_absolute_time();

			_vehicle_command_ack_pub.publish(command_ack);

			// Send the requested message
			gimbal_device_information_s device_info{};

			memcpy(device_info.vendor_name, _vendor_name, sizeof(_vendor_name));
			memcpy(device_info.model_name, _model_name, sizeof(_model_name));
			memcpy(device_info.custom_name, _custom_name, sizeof(_custom_name));
			device_info.firmware_version = _firmware_version;
			device_info.hardware_version = _hardware_version;
			device_info.uid = _uid;
			device_info.cap_flags = _cap_flags;
			device_info.custom_cap_flags = _custom_cap_flags;
			device_info.roll_min = _roll_min;
			device_info.roll_max = _roll_max;
			device_info.pitch_min = math::radians(_mnt_min_pitch);
			device_info.pitch_max = math::radians(_mnt_max_pitch);
			device_info.yaw_min = _yaw_min;
			device_info.yaw_max = _yaw_max;
			device_info.gimbal_device_id = _gimbal_device_id;
			device_info.timestamp = hrt_absolute_time();

			_gimbal_device_information_pub.publish(device_info);
		}
	}
}

void GZGimbal::publishDeviceAttitude()
{
	gimbal_device_attitude_status_s gimbal_att{};

	gimbal_att.target_system = 0; // Broadcast
	gimbal_att.target_component = 0; // Broadcast

	const bool yaw_lock = _gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_LOCK;

	if (yaw_lock) {
		gimbal_att.device_flags = gimbal_device_attitude_status_s::DEVICE_FLAGS_YAW_LOCK |
					  gimbal_device_attitude_status_s::DEVICE_FLAGS_YAW_IN_EARTH_FRAME;

		if (_gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_ROLL_LOCK) {
			gimbal_att.device_flags |= gimbal_device_attitude_status_s::DEVICE_FLAGS_ROLL_LOCK;
		}

		if (_gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_PITCH_LOCK) {
			gimbal_att.device_flags |= gimbal_device_attitude_status_s::DEVICE_FLAGS_PITCH_LOCK;
		}

	} else {
		gimbal_att.device_flags = gimbal_device_attitude_status_s::DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME;
	}

	// _q_gimbal is the camera IMU in NED. YAW_IN_VEHICLE_FRAME requires the
	// quaternion relative to the vehicle (1 0 0 0 = aligned with the body).
	matrix::Quatf q_out = _q_gimbal;

	if (!yaw_lock) {
		vehicle_attitude_s att{};

		if (_vehicle_attitude_sub.copy(&att)) {
			q_out = matrix::Quatf(att.q).inversed() * _q_gimbal;
		}
	}

	q_out.copyTo(gimbal_att.q);
	gimbal_att.angular_velocity_x = _gimbal_rate[0];
	gimbal_att.angular_velocity_y = _gimbal_rate[1];
	gimbal_att.angular_velocity_z = _gimbal_rate[2];
	gimbal_att.failure_flags = 0;
	gimbal_att.timestamp = hrt_absolute_time();

	_gimbal_device_attitude_status_pub.publish(gimbal_att);
}

void GZGimbal::publishMountOrientation()
{
	mount_orientation_s mount{};
	mount.attitude_euler_angle[0] = _last_roll_stp;
	mount.attitude_euler_angle[1] = _last_pitch_stp;
	mount.attitude_euler_angle[2] = _last_yaw_stp;
	mount.timestamp = hrt_absolute_time();
	_mount_orientation_pub.publish(mount);
}

void GZGimbal::publishJointCommand(gz::transport::Node::Publisher &publisher, const float att_stp, const float rate_stp,
				   float &last_stp, const float min_stp, const float max_stp, const float dt,
				   const float axis_sign)
{
	gz::msgs::Double msg;

	float new_stp = computeJointSetpoint(att_stp, rate_stp, last_stp, dt);
	new_stp = math::constrain(new_stp, min_stp, max_stp);
	last_stp = new_stp;
	// axis_sign maps MAVLink logical angle → SDF revolute joint (see Run()).
	msg.set_data(axis_sign * new_stp);

	publisher.Publish(msg);
}

float GZGimbal::computeJointSetpoint(const float att_stp, const float rate_stp, const float last_stp, const float dt)
{
	// MAVLink gimbal output publishes 0 (not NaN) for unused angular rates. Treat ~0 as
	// position-only; otherwise rate_diff==0 keeps last_stp via min/max and cannot reverse.
	const bool use_rate = PX4_ISFINITE(rate_stp) && fabsf(rate_stp) > FLT_EPSILON;

	if (use_rate) {
		const float rate_diff = dt * rate_stp;
		const float stp_from_rate = last_stp + rate_diff;

		if (PX4_ISFINITE(att_stp)) {
			// We use the attitude rate setpoint but we constrain it by the desired angle
			return rate_diff > 0 ? math::min(att_stp, stp_from_rate) : math::max(att_stp, stp_from_rate);

		} else {
			// The rate setpoint is valid while the angle one is not
			return stp_from_rate;
		}

	} else if (PX4_ISFINITE(att_stp)) {
		// Only the angle setpoint is valid
		return att_stp;

	} else {
		// Rate stop (≈0) with no angle setpoint: hold last joint angle (release ≠ go-home).
		// Explicit home/neutral still arrives as a finite angle (or Neutral flag path).
		return last_stp;
	}
}
