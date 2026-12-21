#!/usr/bin/env python3
# -*- coding:utf-8 -*-


import rospy
import math
import time
import threading
from collections import deque
from statistics import median


from std_msgs.msg import Bool, Float64MultiArray, Int32, String


from pymavlink import mavutil


from pid import PID





class ControlNode:


    def __init__(self):


        rospy.init_node(
            "control_node_offboard"
        )



        #################################################
        # PX4 MAVLink连接
        #################################################

        self._mav_lock=threading.RLock()
        self._reader_stop=threading.Event()
        self._reader_thread=None

        # The companion must use the vehicle system id and its own component
        # id. System id 255 is normally used by QGroundControl and can cause
        # companion STATUSTEXT messages to be treated as GCS traffic.
        self.mav_source_system=int(
            rospy.get_param("~mav_source_system", 1)
        )
        self.mav_source_component=int(
            rospy.get_param(
                "~mav_source_component",
                getattr(
                    mavutil.mavlink,
                    "MAV_COMP_ID_ONBOARD_COMPUTER",
                    191
                )
            )
        )
        # Keep the Linux USB device configurable while defaulting to the
        # stable CUAV 7 Nano USB identity used on the deployed Orange Pi.
        self.mavlink_device=str(
            rospy.get_param(
                "~mavlink_device",
                "/dev/serial/by-id/usb-CUAV_PX4_CUAV_7_Nano_0-if00"
            )
        ).strip()
        self.mavlink_baud=int(
            rospy.get_param("~mavlink_baud", 921600)
        )
        if not self.mavlink_device:
            raise ValueError("~mavlink_device must not be empty")
        if self.mavlink_baud <= 0:
            raise ValueError("~mavlink_baud must be greater than zero")
        self.qgc_statustext_enabled=bool(
            rospy.get_param("~qgc_statustext_enabled", True)
        )
        self.qgc_target_summary_interval=max(
            1.0,
            float(rospy.get_param("~qgc_target_summary_interval", 3.0))
        )

        #################################################
        # Payload release bridge
        #################################################
        # The separate vision/drop node publishes only a Boolean request.
        # This controller remains the sole owner of the MAVLink connection and
        # chooses the actuator, value, allowed flight state and allowed mode.
        self.payload_release_enabled=bool(
            rospy.get_param("~payload_release_enabled", False)
        )
        self.payload_request_topic=str(
            rospy.get_param("~payload_request_topic", "/payload/drop_request")
        )
        self.payload_result_topic=str(
            rospy.get_param("~payload_result_topic", "/payload/drop_result")
        )
        self.payload_status_topic=str(
            rospy.get_param("~payload_status_topic", "/payload/drop_status")
        )
        self.payload_actuator_index=int(
            rospy.get_param("~payload_actuator_index", 1)
        )
        if not 1 <= self.payload_actuator_index <= 6:
            raise ValueError("~payload_actuator_index must be in range 1..6")
        self.payload_release_value=max(
            -1.0,
            min(1.0, float(rospy.get_param("~payload_release_value", 1.0)))
        )
        self.payload_safe_value=max(
            -1.0,
            min(1.0, float(rospy.get_param("~payload_safe_value", -1.0)))
        )
        self.payload_require_vision_enabled=bool(
            rospy.get_param("~payload_require_vision_enabled", True)
        )
        payload_allowed_states=rospy.get_param(
            "~payload_allowed_states", ["ATTACK_RUN"]
        )
        if isinstance(payload_allowed_states, str):
            payload_allowed_states=[
                item.strip() for item in payload_allowed_states.split(",")
            ]
        self.payload_allowed_states={
            str(item).strip().upper()
            for item in payload_allowed_states
            if str(item).strip()
        }
        payload_allowed_modes=rospy.get_param(
            "~payload_allowed_modes", ["OFFBOARD"]
        )
        if isinstance(payload_allowed_modes, str):
            payload_allowed_modes=[
                item.strip() for item in payload_allowed_modes.split(",")
            ]
        self.payload_allowed_modes={
            str(item).strip().upper().replace("_", ".")
            for item in payload_allowed_modes
            if str(item).strip()
        }
        self.payload_request_timeout=max(
            0.1, float(rospy.get_param("~payload_request_timeout", 0.75))
        )
        self.payload_command_timeout=max(
            0.2, float(rospy.get_param("~payload_command_timeout", 1.0))
        )
        self.payload_command_retries=max(
            1, int(rospy.get_param("~payload_command_retries", 3))
        )
        # A COMMAND_ACK only confirms that PX4 accepted the command; it does
        # not prove that the physical output stayed at the release value.
        # Keep the aircraft in ATTACK_RUN and refresh the release command for
        # a bounded interval before declaring the release complete.  Nothing
        # in this hold phase commands the actuator back to the safe value.
        self.payload_release_hold_duration=max(
            0.0,
            float(rospy.get_param("~payload_release_hold_duration", 2.0))
        )
        self.payload_release_repeat_interval=max(
            0.05,
            float(rospy.get_param("~payload_release_repeat_interval", 0.2))
        )
        # The main controller can make the release decision from target GPS,
        # height and groundspeed.  External ROS release requests stay available
        # for backwards compatibility, but can be disabled by the launch file.
        self.payload_accept_external_requests=bool(rospy.get_param(
            "~payload_accept_external_requests", True
        ))
        self.ballistic_drop_enabled=bool(rospy.get_param(
            "~ballistic_drop_enabled", False
        ))
        self.ballistic_gravity=max(
            0.1, float(rospy.get_param("~ballistic_gravity", 9.80665))
        )
        self.ballistic_release_delay=max(
            0.0, float(rospy.get_param("~ballistic_release_delay", 0.0))
        )
        self.ballistic_distance_scale=max(
            0.0, float(rospy.get_param("~ballistic_distance_scale", 1.0))
        )
        # Positive values release this many metres earlier than the ideal
        # no-drag ballistic solution.  Keep it configurable for flight tuning.
        self.ballistic_release_lead=max(
            0.0, float(rospy.get_param("~ballistic_release_lead", 3.0))
        )
        self.ballistic_min_height=max(
            0.5, float(rospy.get_param("~ballistic_min_height", 3.0))
        )
        self.ballistic_min_groundspeed=max(
            0.1, float(rospy.get_param("~ballistic_min_groundspeed", 3.0))
        )
        self.ballistic_max_cross_track=max(
            1.0, float(rospy.get_param("~ballistic_max_cross_track", 7.0))
        )
        self.ballistic_retry_max_cross_track=max(
            1.0,
            float(rospy.get_param(
                "~ballistic_retry_max_cross_track", 15.0
            ))
        )
        self.ballistic_first_pass_max_impact_error=max(
            0.1,
            float(rospy.get_param(
                "~ballistic_first_pass_max_impact_error", 6.0
            ))
        )
        self.ballistic_entry_margin=max(
            0.0, float(rospy.get_param("~ballistic_entry_margin", 15.0))
        )
        self.ballistic_design_groundspeed=max(
            self.ballistic_min_groundspeed,
            float(rospy.get_param("~ballistic_design_groundspeed", 15.0))
        )
        self.payload_lock=threading.RLock()
        self.payload_request_pending=False
        self.payload_request_time=0.0
        self.payload_command_in_progress=False
        self.payload_command_sent_at=0.0
        self.payload_command_attempts=0
        self.payload_ack_result=None
        self.payload_command_purpose=None
        self.payload_command_value=0.0
        self.payload_safe_initialized=False
        self.payload_released=False
        self.payload_release_hold_started=None
        self.payload_release_hold_last_sent=0.0
        self.ballistic_release_requested=False

        #################################################
        # Survey geolocation, mandatory configured survey cycles and attack route
        #################################################
        # Attack is opt-in.  Missing/invalid camera calibration never falls
        # back to a guessed focal length: the original mission simply resumes.
        self.attack_enabled=bool(rospy.get_param("~attack_enabled", False))
        self.attack_require_payload_ready=bool(
            rospy.get_param("~attack_require_payload_ready", True)
        )
        # Complete ordinary mission navigation through this sequence before
        # replacing the mission path with the generated attack route.
        self.attack_start_after_wp_seq=int(
            rospy.get_param("~attack_start_after_wp_seq", 12)
        )
        self.attack_pending_after_survey=False
        self.attack_pending_allow_partial=False
        # Gazebo/competition camera calibration supplied for this airframe:
        # 1920x1080 with a 51 degree horizontal field of view.  With square
        # pixels this gives fx=fy=1920/(2*tan(51deg/2))=2012.68 px.  Explicit
        # ROS parameters still override these defaults for the real camera.
        self.camera_image_width=int(
            rospy.get_param("~camera_image_width", 1920)
        )
        self.camera_image_height=int(
            rospy.get_param("~camera_image_height", 1080)
        )
        self.camera_horizontal_fov_deg=float(
            rospy.get_param("~camera_horizontal_fov_deg", 95.0)
        )
        self.camera_vertical_fov_deg = float(
            rospy.get_param("~camera_vertical_fov_deg", 70.0)
        )

        default_camera_focal_px=(
            float(self.camera_image_width)
            / (
                2.0
                * math.tan(
                    math.radians(self.camera_horizontal_fov_deg) / 2.0
                )
            )
        )
        default_camera_fy = (
            float(self.camera_image_height)
            / (
                2.0
                * math.tan(
                math.radians(self.camera_vertical_fov_deg) / 2.0
                )
            )
        )
        self.camera_fx=float(
            rospy.get_param("~camera_fx", default_camera_focal_px)
        )
        self.camera_fy=float(
            rospy.get_param("~camera_fy", default_camera_fy)
        )
        self.camera_mount_down_deg=float(
            rospy.get_param("~camera_mount_down_deg", 45.0)
        )
        self.camera_mount_yaw_deg=float(
            rospy.get_param("~camera_mount_yaw_deg", 0.0)
        )
        self.camera_mount_roll_deg=float(
            rospy.get_param("~camera_mount_roll_deg", 0.0)
        )
        # Flat-ground model: 0 means target ground is level with PX4 Home.
        self.target_ground_relative_alt=float(
            rospy.get_param("~target_ground_relative_alt", 0.0)
        )
        self.target_geo_min_confidence=float(
            rospy.get_param("~target_geo_min_confidence", 0.50)
        )
        self.target_class_confirm_frames=max(
            1, int(rospy.get_param("~target_class_confirm_frames", 1))
        )
        self.target_min_samples=max(
            1, int(rospy.get_param("~target_min_samples", 1))
        )
        self.target_max_samples=max(
            self.target_min_samples,
            int(rospy.get_param("~target_max_samples", 50))
        )
        self.target_sample_interval=max(
            0.02, float(rospy.get_param("~target_sample_interval", 0.15))
        )
        self.target_cluster_radius=max(
            0.5, float(rospy.get_param("~target_cluster_radius", 8.0))
        )
        self.target_max_ground_range=max(
            10.0, float(rospy.get_param("~target_max_ground_range", 500.0))
        )
        self.target_min_ray_down=max(
            0.01, float(rospy.get_param("~target_min_ray_down", 0.10))
        )
        # The synchronized vision message uses the Linux CLOCK_MONOTONIC
        # domain shared by all processes on this Orange Pi.  PX4 source
        # timestamps are mapped into that domain and pose is interpolated at
        # the image capture time.  Samples outside these bounds are rejected.
        self.vision_sync_topic=str(rospy.get_param(
            "~vision_sync_topic", "/vision/observation_sync"
        ))
        self.vision_sync_protocol_version=2.0
        self.vision_sync_max_capture_age=max(
            0.1, float(rospy.get_param("~vision_sync_max_capture_age", 1.0))
        )
        self.vision_sync_pending_timeout=max(
            0.1, float(rospy.get_param("~vision_sync_pending_timeout", 1.0))
        )
        self.vision_sync_history_seconds=max(
            2.0, float(rospy.get_param("~vision_sync_history_seconds", 6.0))
        )
        self.vision_sync_max_pose_gap=max(
            0.02, float(rospy.get_param("~vision_sync_max_pose_gap", 0.20))
        )
        self.vision_sync_clock_window=max(
            1.0, float(rospy.get_param("~vision_sync_clock_window", 5.0))
        )
        self.vision_sync_max_clock_jitter=max(
            0.001,
            float(rospy.get_param("~vision_sync_max_clock_jitter", 0.030))
        )
        self.vision_sync_require_timesync=bool(rospy.get_param(
            "~vision_sync_require_timesync",True
        ))
        self.vision_sync_timesync_interval=max(
            0.1,float(rospy.get_param("~vision_sync_timesync_interval",0.5))
        )
        self.vision_sync_max_rtt=max(
            0.005,float(rospy.get_param("~vision_sync_max_rtt",0.100))
        )
        self.vision_sync_position_rate_hz=max(
            5.0,float(rospy.get_param("~vision_sync_position_rate_hz",15.0))
        )
        self.vision_sync_attitude_rate_hz=max(
            10.0,float(rospy.get_param("~vision_sync_attitude_rate_hz",30.0))
        )
        self.attack_required_classes=max(
            1, int(rospy.get_param("~attack_required_classes", 3))
        )
        # The mission contains three physical targets.  False-positive class
        # IDs may still accumulate enough GPS samples to look valid, so only
        # expose the three classes with the strongest inlier confidence to
        # the survey-completion, QGC-reporting and attack-selection logic.
        self.target_max_output_classes=max(
            1, int(rospy.get_param("~target_max_output_classes", 3))
        )
        self.attack_target_corridor=max(
            5.0, float(rospy.get_param("~attack_target_corridor", 100.0))
        )
        self.attack_target_end_margin=max(
            0.0, float(rospy.get_param("~attack_target_end_margin", 30.0))
        )
        self.attack_entry_distance=max(
            20.0, float(rospy.get_param("~attack_entry_distance", 60.0))
        )
        self.attack_exit_distance=max(
            20.0, float(rospy.get_param("~attack_exit_distance", 20.0))
        )
        self.attack_entry_radius=max(
            10.0, float(rospy.get_param("~attack_entry_radius", 25.0))
        )
        self.attack_exit_radius=max(
            10.0, float(rospy.get_param("~attack_exit_radius", 30.0))
        )
        self.attack_heading_tolerance=math.radians(
            max(
                5.0,
                float(rospy.get_param("~attack_heading_tolerance_deg", 20.0))
            )
        )
        self.attack_altitude_offset=float(
            rospy.get_param("~attack_altitude_offset", 0.0)
        )
        # A finite value commands an exact altitude above PX4 Home for the
        # attack entry/run/exit. Set NaN to use attack_altitude_offset instead.
        self.attack_relative_altitude=float(
            rospy.get_param("~attack_relative_altitude", 15.0)
        )
        self.attack_abort_pass_distance=max(
            0.0, float(rospy.get_param("~attack_abort_pass_distance", 20.0))
        )
        self.attack_max_passes=max(
            1, int(rospy.get_param("~attack_max_passes", 2))
        )
        self.attack_drop_enable_topic=str(
            rospy.get_param("~attack_drop_enable_topic", "/attack/drop_enable")
        )
        self.attack_selected_class_topic=str(
            rospy.get_param("~attack_selected_class_topic", "/attack/selected_class")
        )
        self.target_record_lock=threading.RLock()
        self.target_records={}
        self.target_class_candidate=None
        self.target_class_candidate_frames=0
        self.target_last_sample_times={}
        self.vision_sync_lock=threading.RLock()
        self.position_history=deque(maxlen=512)
        self.attitude_history=deque(maxlen=1024)
        self.px4_clock_offset_candidates=deque(maxlen=512)
        self.px4_timesync_candidates=deque(maxlen=64)
        self.px4_boot_to_monotonic=None
        self.px4_clock_low_tail_jitter=math.inf
        self.px4_clock_last_update=0.0
        self.px4_last_boot_time=None
        self.px4_clock_source="none"
        self.timesync_pending={}
        self.last_timesync_request=0.0
        self.pending_synced_targets=[]
        self.last_sync_frame_seq=-1
        self.last_sync_capture_time=0.0
        self.selected_target_class=None
        self.selected_target=None
        self.attack_entry=None
        self.attack_exit=None
        self.attack_effective_entry_distance=self.attack_entry_distance
        self.attack_unit_n=0.0
        self.attack_unit_e=0.0
        self.attack_resume_wp=None
        self.attack_drop_enabled=False
        self.attack_pass_index=1

        self.master = mavutil.mavlink_connection(

            self.mavlink_device,

            baud=self.mavlink_baud,
            source_system=self.mav_source_system,
            source_component=self.mav_source_component

        )


        rospy.loginfo(
            "Waiting PX4 heartbeat on %s (baud=%d)...",
            self.mavlink_device,
            self.mavlink_baud
        )


        heartbeat=self.master.wait_heartbeat()

        # wait_heartbeat() 已经收到了一次有效的 PX4 心跳。记录这次心跳
        # 的真实时间，不能再把心跳时间初始化为 0.0，否则首次超时检查
        # 会在下一帧周期心跳到来之前误判连接已经丢失。
        self.last_heartbeat=time.monotonic()

        # Always address the autopilot that actually produced the heartbeat.
        # Hard-coding 1/1 can arm or command the wrong vehicle on a shared link.
        self.target_system=heartbeat.get_srcSystem()
        self.target_component=heartbeat.get_srcComponent()
        if self.mav_source_system != self.target_system:
            rospy.logwarn(
                "Companion MAVLink source system %d differs from PX4 system "
                "%d. Set ~mav_source_system to PX4 SYSID_THISMAV so QGC "
                "associates STATUSTEXT with this vehicle.",
                self.mav_source_system,
                self.target_system
            )
        # Keep one stable MAVLink identity for the lifetime of this process.
        # Do not impersonate a GCS: QGroundControl owns the GCS role, while
        # this node is an onboard/companion controller.
        self.master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavutil.mavlink.MAV_STATE_ACTIVE
        )
        rospy.loginfo(
            "PX4 Connected"
        )
        self.send_qgc_status(
            "COMPANION CONTROLLER CONNECTED",
            mavutil.mavlink.MAV_SEVERITY_NOTICE
        )

        rospy.sleep(5)
        


        #################################################
        # 状态机
        #################################################

        self.state="IDLE"
        self.state_entered=time.monotonic()



        # TAKEOFF
        # OFFBOARD
        # LAND





        #################################################
        # 起飞高度
        #################################################

        # PX4 fixed-wing offboard setpoint type bits. These are PX4
        # extensions to POSITION_TARGET_TYPEMASK.
        self.position_type_mask=0b0000111111111000

        # PX4 mission sequence 1 is the hand-launch takeoff target.
        self.takeoff_wp_seq=rospy.get_param("~takeoff_wp_seq", 0)
        self.takeoff_complete_margin=rospy.get_param(
            "~takeoff_complete_margin", 5.0
        )
        self.arrive_alt_tolerance=rospy.get_param(
            "~arrive_alt_tolerance", 10.0
        )
        # Refuse to arm if a middle OFFBOARD waypoint resolves essentially at
        # or below Home.  LAND/landing-entry items are excluded from this
        # check because their low altitude is intentional.
        self.min_offboard_relative_alt=max(
            0.0,
            float(rospy.get_param("~min_offboard_relative_alt", 3.0))
        )
        self.takeoff_target=None
        self.takeoff_target_pos=None

        # PX4 AUTO.MISSION executes TAKEOFF and the complete landing
        # sequence. OFFBOARD is used only for the middle navigation section.
        self.landing_target=None
        self.landing_sequence_start=None
        self.auto_landing_start_seq=-1
        self.touchdown_since=None
        self.touchdown_shutdown_started=False
        self.touchdown_confirmed=False
        self.touchdown_disarm_force=False
        self.disarm_started_at=None
        self.landing_fallback_warning_sent=False
        self.landing_attitude_failure=False
        self.last_disarm_request=0.0
        self.disarm_retry_interval=max(
            0.2,
            float(rospy.get_param("~disarm_retry_interval", 1.0))
        )
        self.disarm_timeout=max(
            self.disarm_retry_interval,
            float(rospy.get_param("~disarm_timeout", 10.0))
        )
        self.touchdown_confirm_time=rospy.get_param(
            "~touchdown_confirm_time", 2.0
        )
        self.touchdown_groundspeed=rospy.get_param(
            "~touchdown_groundspeed", 1.5
        )
        self.landing_fallback_altitude=rospy.get_param(
            "~landing_fallback_altitude", 0.4
        )
        self.landing_fallback_min_altitude=rospy.get_param(
            "~landing_fallback_min_altitude", -0.3
        )
        self.landing_fallback_groundspeed=rospy.get_param(
            "~landing_fallback_groundspeed", 5.0
        )
        self.landing_fallback_confirm_time=rospy.get_param(
            "~landing_fallback_confirm_time", 1.0
        )
        self.simulation_force_disarm=rospy.get_param(
            "~simulation_force_disarm", False
        )
        self.postflight_mode=str(
            rospy.get_param("~postflight_mode", "MANUAL")
        ).strip().upper()
        self.postflight_mode_requested=False
        self.auto_mode_timeout=rospy.get_param(
            "~auto_mode_timeout", 10.0
        )
        self.offboard_switch_timeout=rospy.get_param(
            "~offboard_switch_timeout", 8.0
        )
        self.prestream_seconds=rospy.get_param(
            "~prestream_seconds", 2.0
        )
        self.telemetry_timeout=rospy.get_param(
            "~telemetry_timeout", 3.0
        )
        self.telemetry_startup_timeout=rospy.get_param(
            "~telemetry_startup_timeout", 20.0
        )
        self.offboard_loss_timeout=rospy.get_param(
            "~offboard_loss_timeout", 1.0
        )
        pilot_override_modes=rospy.get_param(
            "~pilot_override_modes",
            ["MANUAL", "STABILIZED"]
        )
        if isinstance(pilot_override_modes, str):
            pilot_override_modes=pilot_override_modes.split(",")
        self.pilot_override_modes={
            str(mode).strip().upper().replace("_", ".")
            for mode in pilot_override_modes
            if str(mode).strip()
        }
        self.pilot_override_monitor_enabled=False
        self.pilot_override_latched=False
        self.pilot_override_mode=""
        self.pilot_override_latched_at=None
        self.relative_alt=0.0
        # GLOBAL_POSITION_INT.alt is AMSL while relative_alt is relative to
        # the PX4 home position. Keep both references explicitly.
        self.amsl_alt=math.nan
        # Derived PX4 home altitude in the same AMSL datum used by
        # GLOBAL_POSITION_INT.alt.  Every OFFBOARD waypoint is converted to
        # this one datum before it is sent, so a relative mission altitude can
        # never be mistaken for an AMSL altitude during a mode transition.
        self.home_amsl=math.nan
        self.offboard_home_amsl=math.nan
        self.groundspeed=0.0
        self.ground_velocity_north=0.0
        self.ground_velocity_east=0.0
        self.px4_mode=""
        self.px4_custom_mode=0
        self.px4_armed=False
        self.landed_state=mavutil.mavlink.MAV_LANDED_STATE_UNDEFINED
        self.relative_alt_received=False
        self.amsl_alt_received=False
        self.velocity_received=False
        self.state_received=False
        self.extended_state_received=False
        self.gps_last_update=0.0
        self.relative_alt_last_update=0.0
        self.amsl_alt_last_update=0.0
        self.home_amsl_last_update=0.0
        self.velocity_last_update=0.0
        self.ground_velocity_vector_last_update=0.0
        self.attitude_last_update=0.0
        self.state_last_update=0.0
        self.extended_state_last_update=0.0
        self.offboard_lost_since=None
        self.mission_current_seq=-1
        self.last_arm_request=0.0
        self.last_mode_request=0.0
        self.last_mission_current_request=0.0
        self.last_companion_heartbeat=0.0
        self.auto_takeoff_phase="IDLE"
        self.auto_takeoff_phase_entered=time.monotonic()
        self.initialized=False
        self.mission_requires_amsl=False
        self.altitude_plan_validated=False






        #################################################
        # OFFBOARD状态
        #################################################

        #################################################
        # Mission航点
        #################################################

        self.mission_wp=[]


        self.current_wp=0



        self.arrive_radius=rospy.get_param(

            "~arrive_radius",

            15.0

        )

        # Ordinary OFFBOARD navigation follows the line from the previous
        # waypoint to the current waypoint using a moving look-ahead target.
        # This prevents the fixed-wing controller from merely chasing each
        # waypoint as an unrelated point.  Visual guidance still owns the
        # visual survey leg while a stable target is active.
        self.navigation_line_tracking_enabled=bool(rospy.get_param(
            "~navigation_line_tracking_enabled", True
        ))
        self.navigation_line_lookahead=max(
            10.0,
            float(rospy.get_param("~navigation_line_lookahead", 40.0))
        )
        self.navigation_line_max_intercept_angle=math.radians(max(
            5.0,
            min(
                60.0,
                float(rospy.get_param(
                    "~navigation_line_max_intercept_angle_deg", 30.0
                ))
            )
        ))
        self.navigation_line_min_length=max(
            1.0,
            float(rospy.get_param("~navigation_line_min_length", 10.0))
        )
        self.navigation_line_pass_cross_track=max(
            self.arrive_radius,
            float(rospy.get_param(
                "~navigation_line_pass_cross_track", self.arrive_radius
            ))
        )
        # Used only after a non-sequential jump, such as survey retry or
        # returning from the generated attack pass.  Normal legs use the
        # preceding mission waypoint directly.
        self.navigation_line_anchor_override=None
        self.navigation_line_anchor_target_seq=None
        rospy.logwarn(
            "Navigation line tracking: enabled=%s lookahead=%.1fm "
            "max_intercept=%.1fdeg pass_cross=%.1fm",
            self.navigation_line_tracking_enabled,
            self.navigation_line_lookahead,
            math.degrees(self.navigation_line_max_intercept_angle),
            self.navigation_line_pass_cross_track
        )








        #################################################
        # 视觉开启关闭航点
        #################################################

        raw_vision_windows=rospy.get_param(
            "~vision_windows",
            None
        )
        if raw_vision_windows is None:
            raise ValueError(
                "~vision_windows is required; configure every visual "
                "[start_seq, stop_seq] pair in the launch file"
            )
        if not isinstance(raw_vision_windows, (list, tuple)):
            raise ValueError("~vision_windows must be a list of [start, stop] pairs")
        self.vision_windows=[]
        for item in raw_vision_windows:
            if not isinstance(item, (list, tuple)) or len(item) != 2:
                raise ValueError(
                    "each ~vision_windows item must be [start_seq, stop_seq]"
                )
            start_seq=int(item[0])
            stop_seq=int(item[1])
            if start_seq >= stop_seq:
                raise ValueError(
                    "vision window start %d must precede stop %d"
                    % (start_seq, stop_seq)
                )
            self.vision_windows.append((start_seq, stop_seq))
        if not self.vision_windows:
            raise ValueError("~vision_windows must contain at least one window")
        for previous, current in zip(
            self.vision_windows,
            self.vision_windows[1:]
        ):
            if previous[1] >= current[0]:
                raise ValueError(
                    "vision windows must be ordered and non-overlapping: %s"
                    % (self.vision_windows,)
                )
        # Keep the legacy scalar attributes for compatibility with existing
        # logs/tools.  Runtime guidance uses self.vision_windows.
        self.vision_start_wp=self.vision_windows[0][0]
        self.vision_stop_wp=self.vision_windows[0][1]
        self.final_vision_stop_wp=self.vision_windows[-1][1]
        rospy.logwarn("Configured vision windows: %s", self.vision_windows)
        # A survey cycle contains every configured vision window.  While
        # survey_retry_enabled is true, always fly every configured cycle,
        # regardless of how many GPS-qualified classes were found in an
        # earlier cycle.  Samples are intentionally accumulated across cycles.
        self.survey_retry_enabled=bool(rospy.get_param(
            "~survey_retry_enabled", True
        ))
        self.survey_max_cycles=max(
            1, int(rospy.get_param("~survey_max_cycles", 2))
        )
        self.survey_repeat_start_seq=None
        ordered_visual_endpoints=[]
        for start_seq,stop_seq in self.vision_windows:
            for sequence in (start_seq,stop_seq):
                if sequence not in ordered_visual_endpoints:
                    ordered_visual_endpoints.append(sequence)
        self.survey_fallback_center_seqs=tuple(ordered_visual_endpoints)
        if len(self.survey_fallback_center_seqs) != 4:
            raise ValueError(
                "zero-target fallback requires exactly four unique visual "
                "window endpoints; configured endpoints=%s"
                % (self.survey_fallback_center_seqs,)
            )
        self.survey_fallback_reference_number=int(rospy.get_param(
            "~survey_fallback_reference_number", 50
        ))
        self.survey_cycle=1
        self.survey_repeat_start_pos=None
        self.survey_fallback_center_target=None
        self.vision_min_confidence=rospy.get_param(
            "~vision_min_confidence", 0.50
        )

        # These are PX4 mission sequence numbers, not filtered-list indexes.
        self.visual_deadband_px=rospy.get_param(
            "~visual_deadband_px", 20.0
        )
        self.visual_kp=rospy.get_param("~visual_kp", 0.0004)
        self.visual_ki=rospy.get_param("~visual_ki", 0.0)
        self.visual_kd=rospy.get_param("~visual_kd", 0.0)
        self.visual_max_course=math.radians(
            rospy.get_param("~visual_max_course_deg", 8.0)
        )
        self.visual_lookahead=rospy.get_param(
            "~visual_lookahead", 60.0
        )
        self.visual_max_lateral=rospy.get_param(
            "~visual_max_lateral", 15.0
        )
        self.visual_lateral_slew=rospy.get_param(
            "~visual_lateral_slew", 6.0
        )
        self.visual_target_timeout=max(
            0.1,
            float(rospy.get_param("~visual_target_timeout", 1.5))
        )
        self.visual_sign=rospy.get_param("~visual_sign", 1.0)
        # A visual correction is accepted only when the configured number of
        # consecutive dx samples have the same sign and are close together.
        self.visual_min_valid_frames=max(
            1,
            int(rospy.get_param("~visual_min_valid_frames", 3))
        )
        self.visual_dx_consistency_px=rospy.get_param(
            "~visual_dx_consistency_px", 40.0
        )
        self.visual_stop_cross_track=rospy.get_param(
            "~visual_stop_cross_track", 25.0
        )









        #################################################
        # GPS状态
        #################################################

        self.lat=0.0

        self.lon=0.0

        self.alt=0.0







        #################################################
        # 姿态状态
        #################################################

        self.roll=0.0

        self.pitch=0.0

        self.yaw=0.0







        #################################################
        # 视觉状态
        #################################################

        self.vision_enable=False



        self.detected=False



        self.locked=False



        self.dx=0

        self.dy=0



        self.number=-1


        self.confidence=0.0
        self.visual_valid_frames=0
        self.visual_dx_history=[]
        self.visual_consistent_dx=0.0
        # Latches visual guidance after a stable acquisition.  A brief target
        # dropout therefore cannot switch the commanded point back and forth
        # between the real mission waypoint and a visual virtual waypoint.
        self.visual_guidance_active=False
        self.visual_guidance_activated_at=0.0
        # Send the target-acquired notification only once per enabled vision
        # window, even if detections briefly flicker.
        self.vision_target_notified=False
        # QGC class reporting has its own consecutive-frame filter.  It does
        # not change the existing flight-control acceptance logic.
        self.qgc_class_candidate=None
        self.qgc_class_candidate_frames=0
        self.qgc_notified_target_classes=set()
        # GPS-qualified targets are reported independently from the primary
        # steering target. Keep this set for the whole mission so every class
        # is announced exactly once even when the vision window is restarted.
        self.qgc_reported_geo_classes=set()
        self.qgc_last_target_summary_time=0.0







        #################################################
        # 视觉航段基础航向（由 vision_windows 动态确定）
        #################################################

        #################################################
        # 视觉航向修正
        #################################################

        self.visual_course_offset=0.0



        self.visual_lateral_offset=0.0
        self.visual_last_control_time=None
        self.vision_last_update=0.0
        self.vision_last_valid_time=0.0
        self.visual_route_start=None
        self.visual_route_end=None
        self.visual_routes=[]
        self.active_visual_route=None








        #################################################
        # 视觉Yaw PID
        #################################################

        # 输入:
        # dx(pixel)
        #
        # 输出:
        # yaw修正(rad)


        self.yaw_pid=PID(

            kp=self.visual_kp,

            ki=self.visual_ki,

            kd=self.visual_kd,


            output_limit=self.visual_max_course,


            integral_limit=500

        )








        #################################################
        # ROS carries vision data and a Boolean payload-release request.  All
        # PX4 telemetry and every flight/payload command still use the one
        # direct MAVLink connection above.
        #################################################


        # Latched command keeps the vision node synchronized even when the
        # two ROS nodes start in a different order.
        self.vision_start_pub=rospy.Publisher(
            "/vision/start",
            Bool,
            queue_size=1,
            latch=True
        )
        self.vision_start_pub.publish(Bool(data=False))
        rospy.on_shutdown(self.on_shutdown)

        rospy.Subscriber(
            self.vision_sync_topic,
            Float64MultiArray,
            self.vision_callback,
            queue_size=10,
            tcp_nodelay=True
        )

        # The request is deliberately non-latched: restarting this controller
        # must never replay an old release command.  The result is latched so
        # monitoring nodes can see that the one-shot payload is already gone.
        self.payload_result_pub=rospy.Publisher(
            self.payload_result_topic,
            Bool,
            queue_size=1,
            latch=True
        )
        self.payload_status_pub=rospy.Publisher(
            self.payload_status_topic,
            String,
            queue_size=10
        )
        rospy.Subscriber(
            self.payload_request_topic,
            Bool,
            self.payload_request_callback,
            queue_size=5
        )
        self.attack_drop_enable_pub=rospy.Publisher(
            self.attack_drop_enable_topic,
            Bool,
            queue_size=1,
            latch=True
        )
        self.attack_selected_class_pub=rospy.Publisher(
            self.attack_selected_class_topic,
            Int32,
            queue_size=1,
            latch=True
        )
        self.attack_drop_enable_pub.publish(Bool(data=False))
        self.attack_selected_class_pub.publish(Int32(data=-1))
        if self.payload_release_enabled:
            rospy.logwarn(
                "Payload release bridge ENABLED: topic=%s actuator=%d "
                "safe=%.2f release=%.2f hold=%.2fs repeat=%.2fs "
                "states=%s modes=%s",
                self.payload_request_topic,
                self.payload_actuator_index,
                self.payload_safe_value,
                self.payload_release_value,
                self.payload_release_hold_duration,
                self.payload_release_repeat_interval,
                sorted(self.payload_allowed_states),
                sorted(self.payload_allowed_modes)
            )
            if self.ballistic_drop_enabled:
                rospy.logwarn(
                    "BALLISTIC DROP ENABLED: g=%.5f delay=%.2fs scale=%.3f "
                    "lead=%.1fm cross_limits=(%.1f, %.1f)m passes=%d "
                    "first_pass_impact=%.1fm external_requests=%s",
                    self.ballistic_gravity,
                    self.ballistic_release_delay,
                    self.ballistic_distance_scale,
                    self.ballistic_release_lead,
                    self.ballistic_max_cross_track,
                    self.ballistic_retry_max_cross_track,
                    self.attack_max_passes,
                    self.ballistic_first_pass_max_impact_error,
                    self.payload_accept_external_requests
                )
        else:
            rospy.logwarn(
                "Payload release bridge is disabled; set "
                "~payload_release_enabled:=true only after dry-run testing"
            )
        if self.attack_enabled and not self.camera_calibration_valid():
            rospy.logerr(
                "Attack requested but camera calibration is invalid: "
                "set positive ~camera_fx and ~camera_fy. Survey flight will "
                "continue, but target geolocation and attack are inhibited."
            )
        elif self.attack_enabled:
            rospy.logwarn(
                "GPS attack ENABLED: camera=%dx%d hfov=%.1fdeg "
                "fx/fy=(%.1f, %.1f) down=%.1fdeg attack_rel_alt=%.1fm "
                "entry=%.1fm exit=%.1fm required_classes=%d",
                self.camera_image_width,
                self.camera_image_height,
                self.camera_horizontal_fov_deg,
                self.camera_fx,
                self.camera_fy,
                self.camera_mount_down_deg,
                self.attack_relative_altitude,
                self.attack_entry_distance,
                self.attack_exit_distance,
                self.attack_required_classes
            )






        rospy.loginfo(

            "Fixed Wing Vision Offboard Controller Ready"

        )








        #################################################
        # 读取Mission
        #################################################

        rospy.sleep(5)



        if not self.load_mission():


            rospy.logerr(

                "Mission download failed or mission is empty!"

            )


            return







        #################################################
        # ARM
        #################################################

        if not self.select_takeoff_and_landing_targets():
           return

        self.start_mavlink_reader()
        self.request_direct_telemetry_streams()
        self.state="WAIT_TELEMETRY"
        self.state_entered=time.monotonic()
        self.initialized=True
        rospy.logwarn(
            "Mission loaded. Waiting for direct PX4 heartbeat and "
            "GLOBAL_POSITION_INT before preparing TAKEOFF seq=%d",
            self.takeoff_target["index"]
        )

    #################################################
    # 读取PX4 Mission
    #################################################

    def position_target_frame(self, mission_frame):
        """Map mission frames to SET_POSITION_TARGET_GLOBAL_INT frames."""
        frame_map={
            mavutil.mavlink.MAV_FRAME_GLOBAL:
                mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_INT:
                mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT:
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT:
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        }
        if mission_frame not in frame_map:
            raise ValueError(
                "unsupported non-global MAVLink frame %d" % mission_frame
            )
        return frame_map[mission_frame]

    def waypoint_altitude_error(self, wp):
        """Return error in the same relative-Home datum used by OFFBOARD."""
        if math.isfinite(self.offboard_home_amsl):
            if not self.telemetry_is_fresh(self.relative_alt_last_update):
                return None
            target_relative=self.waypoint_altitude_relative(
                wp,
                use_locked_home=True
            )
            if target_relative is None:
                return None
            return abs(self.relative_alt-target_relative)

        # Before OFFBOARD Home is locked, retain the mission item's native
        # altitude semantics for AUTO.TAKEOFF monitoring.
        if (
            wp["setpoint_frame"]
            == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        ):
            if not self.telemetry_is_fresh(self.relative_alt_last_update):
                return None
            return abs(self.relative_alt-wp["alt"])
        if not self.telemetry_is_fresh(self.amsl_alt_last_update):
            return None
        return abs(self.amsl_alt-wp["alt"])

    def waypoint_altitude_relative(
        self,
        wp,
        altitude=None,
        use_locked_home=False
    ):
        """Convert one mission/setpoint altitude to metres above PX4 Home."""
        value=wp["alt"] if altitude is None else float(altitude)
        frame=wp["setpoint_frame"]
        if frame == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT:
            return value
        if frame == mavutil.mavlink.MAV_FRAME_GLOBAL_INT:
            home_reference=(
                self.offboard_home_amsl
                if (
                    use_locked_home
                    and math.isfinite(self.offboard_home_amsl)
                )
                else self.home_amsl
            )
            if not (
                math.isfinite(home_reference)
                and self.telemetry_is_fresh(self.home_amsl_last_update)
            ):
                return None
            return value-home_reference
        return None

    def waypoint_altitude_amsl(
        self,
        wp,
        altitude=None,
        use_locked_home=False
    ):
        """Convert one mission/setpoint altitude to the PX4 AMSL datum."""
        value=wp["alt"] if altitude is None else float(altitude)
        frame=wp["setpoint_frame"]
        if frame == mavutil.mavlink.MAV_FRAME_GLOBAL_INT:
            return value
        if frame == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT:
            home_reference=(
                self.offboard_home_amsl
                if (
                    use_locked_home
                    and math.isfinite(self.offboard_home_amsl)
                )
                else self.home_amsl
            )
            if not (
                math.isfinite(home_reference)
                and self.telemetry_is_fresh(self.home_amsl_last_update)
            ):
                return None
            return home_reference+value
        return None

    def validate_altitude_plan(self, lock_offboard_home=False):
        """Resolve every retained navigation altitude before allowing ARM."""
        if lock_offboard_home:
            # Re-lock after launch because PX4 may update Home when arming.
            # Small later estimator changes must not alter conversions from
            # absolute mission items into relative OFFBOARD setpoints.
            self.offboard_home_amsl=self.home_amsl
        resolved=[]
        for wp in self.mission_wp:
            target_amsl=self.waypoint_altitude_amsl(
                wp,
                use_locked_home=lock_offboard_home
            )
            if target_amsl is None or not math.isfinite(target_amsl):
                rospy.logerr(
                    "Cannot resolve mission seq %d altitude %.1f frame %d "
                    "to AMSL",
                    wp["index"],
                    wp["alt"],
                    wp["frame"]
                )
                return False
            wp["amsl_alt"]=target_amsl
            wp["relative_alt"]=self.waypoint_altitude_relative(
                wp,
                use_locked_home=lock_offboard_home
            )
            resolved.append(target_amsl)
            rospy.loginfo(
                "Altitude datum seq=%d frame=%d mission_alt=%.1fm "
                "resolved_relative=%.1fm resolved_amsl=%.1fm",
                wp["index"],
                wp["frame"],
                wp["alt"],
                wp["relative_alt"],
                target_amsl
            )

        landing_pos=(
            self.mission_wp.index(self.landing_sequence_start)
            if self.landing_sequence_start in self.mission_wp
            else len(self.mission_wp)
        )
        for pos in range(self.takeoff_target_pos+1, landing_pos):
            wp=self.mission_wp[pos]
            home_reference=(
                self.offboard_home_amsl
                if lock_offboard_home
                else self.home_amsl
            )
            relative_height=wp["amsl_alt"]-home_reference
            if relative_height < self.min_offboard_relative_alt:
                rospy.logerr(
                    "Unsafe OFFBOARD altitude at seq=%d: frame=%d "
                    "mission_alt=%.1fm resolves to only %.1fm above Home "
                    "(minimum %.1fm). Check QGC altitude frame.",
                    wp["index"],
                    wp["frame"],
                    wp["alt"],
                    relative_height,
                    self.min_offboard_relative_alt
                )
                return False

        if self.takeoff_target_pos+1 < landing_pos:
            first_wp=self.mission_wp[self.takeoff_target_pos+1]
            takeoff_amsl=self.takeoff_target["amsl_alt"]
            rospy.logwarn(
                "TAKEOFF-to-OFFBOARD altitude check: takeoff seq=%d "
                "AMSL=%.1fm -> first seq=%d AMSL=%.1fm (delta=%+.1fm)",
                self.takeoff_target["index"],
                takeoff_amsl,
                first_wp["index"],
                first_wp["amsl_alt"],
                first_wp["amsl_alt"]-takeoff_amsl
            )

        self.altitude_plan_validated=True
        return bool(resolved)

    def takeoff_altitude_reached(self, wp):
        """Return True once the fixed wing reaches the minimum TAKEOFF height."""
        threshold=wp["alt"]-self.takeoff_complete_margin
        if wp["setpoint_frame"] == mavutil.mavlink.MAV_FRAME_GLOBAL_INT:
            return (
                self.telemetry_is_fresh(self.amsl_alt_last_update)
                and self.amsl_alt >= threshold
            )
        if (
            wp["setpoint_frame"]
            == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        ):
            return (
                self.telemetry_is_fresh(self.relative_alt_last_update)
                and self.relative_alt >= threshold
            )
        return False


    def telemetry_is_fresh(self, timestamp):
        return (
            timestamp > 0.0
            and time.monotonic()-timestamp <= self.telemetry_timeout
        )

    def mavlink_heartbeat_is_fresh(self):
        return self.telemetry_is_fresh(self.last_heartbeat)

    def camera_calibration_valid(self):
        return (
            math.isfinite(self.camera_fx)
            and math.isfinite(self.camera_fy)
            and self.camera_fx > 1.0
            and self.camera_fy > 1.0
        )

    @staticmethod
    def wrap_pi(angle):
        return (float(angle)+math.pi) % (2.0*math.pi)-math.pi

    @staticmethod
    def gps_distance_between(lat1, lon1, lat2, lon2):
        radius=6371000.0
        phi1=math.radians(lat1)
        phi2=math.radians(lat2)
        dphi=phi2-phi1
        dlambda=math.radians(lon2-lon1)
        value=(
            math.sin(dphi/2.0)**2
            + math.cos(phi1)*math.cos(phi2)
            * math.sin(dlambda/2.0)**2
        )
        return radius*2.0*math.atan2(
            math.sqrt(value),
            math.sqrt(max(1.0-value, 0.0))
        )

    @staticmethod
    def ballistic_distance(height, groundspeed, gravity, release_delay=0.0,
                           distance_scale=1.0):
        """Ideal level-flight release distance, ignoring aerodynamic drag."""
        height=float(height)
        groundspeed=float(groundspeed)
        gravity=float(gravity)
        release_delay=float(release_delay)
        distance_scale=float(distance_scale)
        values=(height,groundspeed,gravity,release_delay,distance_scale)
        if (
            not all(math.isfinite(value) for value in values)
            or height <= 0.0
            or groundspeed < 0.0
            or gravity <= 0.0
            or release_delay < 0.0
            or distance_scale < 0.0
        ):
            return None
        fall_time=math.sqrt(2.0*height/gravity)
        distance=(groundspeed*(fall_time+release_delay)*distance_scale)
        if not math.isfinite(distance):
            return None
        return {
            "height":height,
            "groundspeed":groundspeed,
            "fall_time":fall_time,
            "release_distance":distance,
        }

    def camera_ray_body_frd(self, dx, dy):
        """Return an unnormalised OpenCV pixel ray in PX4 body FRD."""
        if not self.camera_calibration_valid():
            return None
        x_image=float(dx)/self.camera_fx
        y_image=float(dy)/self.camera_fy
        down=math.radians(self.camera_mount_down_deg)
        yaw=math.radians(self.camera_mount_yaw_deg)
        roll=math.radians(self.camera_mount_roll_deg)

        # At zero camera roll: image-right is horizontal to the optical axis,
        # image-down points toward the ground, and optical-z is forward/down.
        optical=(
            math.cos(down)*math.cos(yaw),
            math.cos(down)*math.sin(yaw),
            math.sin(down)
        )
        image_right_0=(-math.sin(yaw), math.cos(yaw), 0.0)
        image_down_0=(
            -math.sin(down)*math.cos(yaw),
            -math.sin(down)*math.sin(yaw),
            math.cos(down)
        )
        image_right=tuple(
            math.cos(roll)*image_right_0[i]
            + math.sin(roll)*image_down_0[i]
            for i in range(3)
        )
        image_down=tuple(
            -math.sin(roll)*image_right_0[i]
            + math.cos(roll)*image_down_0[i]
            for i in range(3)
        )
        return tuple(
            x_image*image_right[i]
            + y_image*image_down[i]
            + optical[i]
            for i in range(3)
        )

    def update_px4_clock_mapping(self, time_boot_ms, arrival_time):
        """Map PX4 boot time to companion CLOCK_MONOTONIC.

        MAVLink transport delay is non-negative, so the minimum offset in a
        rolling window is the least-delayed mapping sample.  A low-tail spread
        check rejects a congested or unstable link instead of silently pairing
        an image with an uncertain pose.
        """
        try:
            boot_time=float(time_boot_ms)*1.0e-3
        except (TypeError, ValueError, OverflowError):
            return None
        if not math.isfinite(boot_time) or boot_time < 0.0:
            return None
        arrival_time=float(arrival_time)
        with self.vision_sync_lock:
            if (
                self.px4_last_boot_time is not None
                and boot_time < self.px4_last_boot_time-5.0
            ):
                rospy.logwarn("PX4 clock reset detected; clearing sync history")
                self.position_history.clear()
                self.attitude_history.clear()
                self.px4_clock_offset_candidates.clear()
                self.px4_timesync_candidates.clear()
                self.pending_synced_targets=[]
                self.px4_boot_to_monotonic=None
                self.px4_clock_low_tail_jitter=math.inf
                self.px4_clock_last_update=0.0
                self.px4_clock_source="none"
                self.timesync_pending={}
                self.px4_last_boot_time=None
            self.px4_last_boot_time=(
                boot_time
                if self.px4_last_boot_time is None
                else max(self.px4_last_boot_time,boot_time)
            )
            self.px4_clock_offset_candidates.append(
                (arrival_time,arrival_time-boot_time)
            )
            cutoff=arrival_time-self.vision_sync_clock_window
            while (
                self.px4_clock_offset_candidates
                and self.px4_clock_offset_candidates[0][0] < cutoff
            ):
                self.px4_clock_offset_candidates.popleft()
            offsets=sorted(
                value for _,value in self.px4_clock_offset_candidates
            )
            # Do not let receive-time estimates overwrite a two-way TIMESYNC
            # solution.  They remain available as an explicitly enabled
            # fallback for older autopilots which do not answer TIMESYNC.
            if (
                self.px4_clock_source == "timesync"
                and arrival_time-self.px4_clock_last_update
                <= self.telemetry_timeout
            ):
                return boot_time
            self.px4_boot_to_monotonic=offsets[0]
            low_tail_index=min(
                len(offsets)-1,
                max(0,int(0.20*(len(offsets)-1)))
            )
            self.px4_clock_low_tail_jitter=(
                offsets[low_tail_index]-offsets[0]
            )
            self.px4_clock_last_update=arrival_time
            self.px4_clock_source="arrival_fallback"
        return boot_time

    def send_timesync_request(self):
        """Request a two-way companion/PX4 clock measurement."""
        now=time.monotonic()
        if now-self.last_timesync_request < self.vision_sync_timesync_interval:
            return
        request_ns=int(round(now*1.0e9))
        # Register the token before writing the packet.  PX4 can answer almost
        # immediately on a local UDP/SITL link, so registering it after send()
        # leaves a race in which the receive thread discards a valid response.
        with self.vision_sync_lock:
            self.timesync_pending[request_ns]=now
            cutoff=now-max(2.0,4.0*self.vision_sync_max_rtt)
            self.timesync_pending={
                key:value for key,value in self.timesync_pending.items()
                if value >= cutoff
            }
        try:
            with self._mav_lock:
                self.master.mav.timesync_send(0,request_ns)
            self.last_timesync_request=now
        except Exception as exc:
            with self.vision_sync_lock:
                self.timesync_pending.pop(request_ns,None)
            rospy.logwarn_throttle(2.0,"MAVLink TIMESYNC request failed: %s",exc)

    def handle_timesync_message(self,msg,arrival_time):
        """Answer remote requests and consume replies to our requests.

        The accepted estimate maps PX4 boot seconds to Linux CLOCK_MONOTONIC:
        companion_time = px4_boot_time + offset.  RTT-limited midpoint
        estimation avoids treating serial receive latency as clock offset.
        """
        try:
            tc1=int(msg.tc1)
            ts1=int(msg.ts1)
        except (AttributeError,TypeError,ValueError,OverflowError):
            return
        if tc1 == 0:
            # MAVLink TIMESYNC request from PX4.  The response puts our local
            # timestamp in tc1 and mirrors PX4's request token in ts1.
            try:
                local_ns=int(round(time.monotonic()*1.0e9))
                with self._mav_lock:
                    self.master.mav.timesync_send(local_ns,ts1)
            except Exception as exc:
                rospy.logwarn_throttle(
                    2.0,"MAVLink TIMESYNC response failed: %s",exc
                )
            return

        # In a TIMESYNC response tc1 is the responding component's timestamp,
        # while ts1 is our original request timestamp mirrored unchanged.
        with self.vision_sync_lock:
            sent_time=self.timesync_pending.pop(ts1,None)
        if sent_time is None:
            return
        arrival_time=float(arrival_time)
        rtt=arrival_time-sent_time
        remote_time=float(tc1)*1.0e-9
        if (
            not math.isfinite(rtt)
            or not math.isfinite(remote_time)
            or rtt < 0.0
            or rtt > self.vision_sync_max_rtt
            or remote_time < 0.0
        ):
            rospy.logwarn_throttle(
                2.0,"MAVLink TIMESYNC sample rejected: rtt=%.3fs",rtt
            )
            return
        # PX4 TIMESYNC normally reports time since boot. Refuse epoch-domain
        # replies because they cannot be combined with GLOBAL_POSITION_INT and
        # ATTITUDE time_boot_ms histories.
        if (
            self.px4_last_boot_time is not None
            and abs(remote_time-self.px4_last_boot_time)
            > max(10.0,2.0*self.vision_sync_history_seconds)
        ):
            rospy.logwarn_throttle(
                2.0,
                "MAVLink TIMESYNC clock domain rejected: remote=%.3f boot=%.3f",
                remote_time,
                self.px4_last_boot_time
            )
            return
        midpoint=0.5*(sent_time+arrival_time)
        offset=midpoint-remote_time
        with self.vision_sync_lock:
            was_ready=(
                self.px4_clock_source == "timesync"
                and len(self.px4_timesync_candidates) >= 5
            )
            self.px4_timesync_candidates.append(
                {"arrival":arrival_time,"offset":offset,"rtt":rtt}
            )
            cutoff=arrival_time-self.vision_sync_clock_window
            while (
                self.px4_timesync_candidates
                and self.px4_timesync_candidates[0]["arrival"] < cutoff
            ):
                self.px4_timesync_candidates.popleft()
            offsets=sorted(
                sample["offset"] for sample in self.px4_timesync_candidates
            )
            estimate=median(offsets)
            deviations=sorted(abs(value-estimate) for value in offsets)
            rtts=sorted(
                sample["rtt"] for sample in self.px4_timesync_candidates
            )
            # Include half the measured round trip in the quality bound.  This
            # makes the configured limit cover both estimator variation and
            # the unavoidable uncertainty of the two-way measurement.
            jitter=(
                median(deviations)+0.5*median(rtts)
                if deviations and rtts else math.inf
            )
            self.px4_boot_to_monotonic=estimate
            self.px4_clock_low_tail_jitter=jitter
            self.px4_clock_last_update=arrival_time
            self.px4_clock_source="timesync"
            sample_count=len(self.px4_timesync_candidates)
            ready_now=sample_count >= 5
            median_rtt=median(rtts) if rtts else math.inf
        if ready_now and not was_ready:
            rospy.logwarn(
                "MAVLink TIMESYNC ready: samples=%d median_rtt=%.3fs "
                "uncertainty=%.3fs",
                sample_count,
                median_rtt,
                jitter
            )

    def append_position_history(
        self,boot_time,lat,lon,amsl_alt,relative_alt,home_amsl
    ):
        if boot_time is None:
            return
        sample={
            "t":float(boot_time),
            "lat":float(lat),
            "lon":float(lon),
            "amsl_alt":float(amsl_alt),
            "relative_alt":float(relative_alt),
            "home_amsl":float(home_amsl),
        }
        with self.vision_sync_lock:
            self._append_timed_sample(self.position_history,sample)

    def append_attitude_history(self,boot_time,roll,pitch,yaw):
        if boot_time is None:
            return
        sample={
            "t":float(boot_time),
            "roll":float(roll),
            "pitch":float(pitch),
            "yaw":float(yaw),
        }
        with self.vision_sync_lock:
            self._append_timed_sample(self.attitude_history,sample)

    def _append_timed_sample(self,history,sample):
        if history and abs(history[-1]["t"]-sample["t"]) <= 1.0e-6:
            history[-1]=sample
        elif not history or sample["t"] > history[-1]["t"]:
            history.append(sample)
        else:
            ordered=list(history)
            ordered.append(sample)
            ordered.sort(key=lambda item:item["t"])
            history.clear()
            history.extend(ordered[-history.maxlen:])
        newest=history[-1]["t"]
        cutoff=newest-self.vision_sync_history_seconds
        while history and history[0]["t"] < cutoff:
            history.popleft()

    def interpolate_history(self,samples,target_time,fields,angle_fields=()):
        if len(samples) < 2:
            return None,"need_future"
        if target_time < samples[0]["t"]-1.0e-6:
            return None,"before_history"
        if target_time > samples[-1]["t"]+1.0e-6:
            return None,"need_future"
        left=None
        right=None
        for index,sample in enumerate(samples):
            if abs(sample["t"]-target_time) <= 1.0e-6:
                result={field:sample[field] for field in fields}
                result["sync_gap"]=0.0
                return result,"ok"
            if sample["t"] > target_time:
                right=sample
                left=samples[index-1]
                break
        if left is None or right is None:
            return None,"need_future"
        gap=right["t"]-left["t"]
        if gap <= 0.0 or gap > self.vision_sync_max_pose_gap:
            return None,"pose_gap_%.3f" % gap
        alpha=(target_time-left["t"])/gap
        result={}
        angle_fields=set(angle_fields)
        for field in fields:
            if field in angle_fields:
                delta=self.wrap_pi(right[field]-left[field])
                result[field]=self.wrap_pi(left[field]+alpha*delta)
            else:
                result[field]=left[field]+alpha*(right[field]-left[field])
        result["sync_gap"]=gap
        return result,"ok"

    def synchronized_pose_at(self,capture_time):
        now=time.monotonic()
        with self.vision_sync_lock:
            if self.vision_sync_require_timesync:
                clock_ready=(
                    self.px4_clock_source == "timesync"
                    and len(self.px4_timesync_candidates) >= 5
                )
            else:
                clock_ready=(
                    self.px4_clock_source == "timesync"
                    and len(self.px4_timesync_candidates) >= 2
                ) or (
                    self.px4_clock_source == "arrival_fallback"
                    and len(self.px4_clock_offset_candidates) >= 5
                )
            if self.px4_boot_to_monotonic is None or not clock_ready:
                return None,"clock_not_ready"
            if now-self.px4_clock_last_update > self.telemetry_timeout:
                return None,"clock_stale"
            if (
                self.px4_clock_low_tail_jitter
                > self.vision_sync_max_clock_jitter
            ):
                return None,"clock_jitter_%.3f" % self.px4_clock_low_tail_jitter
            capture_boot=(
                float(capture_time)-self.px4_boot_to_monotonic
            )
            positions=list(self.position_history)
            attitudes=list(self.attitude_history)
            clock_jitter=self.px4_clock_low_tail_jitter
        position,status=self.interpolate_history(
            positions,
            capture_boot,
            ("lat","lon","amsl_alt","relative_alt","home_amsl")
        )
        if position is None:
            return None,"position_"+status
        attitude,status=self.interpolate_history(
            attitudes,
            capture_boot,
            ("roll","pitch","yaw"),
            ("roll","pitch","yaw")
        )
        if attitude is None:
            return None,"attitude_"+status
        pose={}
        pose.update(position)
        pose.update(attitude)
        pose["capture_boot_time"]=capture_boot
        pose["sync_gap"]=max(
            position["sync_gap"],attitude["sync_gap"]
        )
        pose["clock_jitter"]=clock_jitter
        return pose,"ok"

    def body_frd_to_ned(self, vector, roll=None, pitch=None, yaw=None):
        """Rotate a body-FRD vector into NED using the supplied PX4 pose."""
        if roll is None:
            roll=self.roll
        if pitch is None:
            pitch=self.pitch
        if yaw is None:
            yaw=self.yaw
        cr,sr=math.cos(roll),math.sin(roll)
        cp,sp=math.cos(pitch),math.sin(pitch)
        cy,sy=math.cos(yaw),math.sin(yaw)
        x,y,z=vector
        return (
            cy*cp*x+(cy*sp*sr-sy*cr)*y+(cy*sp*cr+sy*sr)*z,
            sy*cp*x+(sy*sp*sr+cy*cr)*y+(sy*sp*cr-cy*sr)*z,
            -sp*x+cp*sr*y+cp*cr*z
        )

    def solve_target_gps_at(self,dx,dy,capture_time,frame_seq):
        """Intersect the camera ray using pose interpolated at frame capture."""
        if not self.camera_calibration_valid():
            return None,"camera_calibration"
        pose,status=self.synchronized_pose_at(capture_time)
        if pose is None:
            return None,status
        height=pose["relative_alt"]-self.target_ground_relative_alt
        if not math.isfinite(height) or height <= 1.0:
            return None,"height"
        ray_body=self.camera_ray_body_frd(dx,dy)
        if ray_body is None:
            return None,"camera_ray"
        ray_n,ray_e,ray_d=self.body_frd_to_ned(
            ray_body,pose["roll"],pose["pitch"],pose["yaw"]
        )
        if not all(math.isfinite(value) for value in (ray_n,ray_e,ray_d)):
            return None,"ray_nonfinite"
        if ray_d < self.target_min_ray_down:
            return None,"ray_not_down"
        scale=height/ray_d
        north=scale*ray_n
        east=scale*ray_e
        ground_range=math.hypot(north,east)
        if (
            not math.isfinite(ground_range)
            or ground_range > self.target_max_ground_range
        ):
            return None,"ground_range"
        lat,lon=self.local_ne_to_gps(
            north,east,pose["lat"],pose["lon"]
        )
        return {
            "lat":lat,
            "lon":lon,
            "range":ground_range,
            "height":height,
            "time":float(capture_time),
            "capture_time":float(capture_time),
            "solve_time":time.monotonic(),
            "px4_time_boot":pose["capture_boot_time"],
            "frame_seq":int(frame_seq),
            "sync_gap":pose["sync_gap"],
            "clock_jitter":pose["clock_jitter"],
        },"ok"

    def record_survey_target(
        self,current_class,confidence,now,capture_time,frame_seq,dx,dy
    ):
        """Queue a confirmed observation for capture-time pose interpolation."""
        if not (
            self.attack_enabled
            and self.state == "NAVIGATE"
            and self.vision_enable
            and self.camera_calibration_valid()
            and current_class >= 0
            and confidence > self.target_geo_min_confidence
        ):
            return
        if current_class == self.target_class_candidate:
            self.target_class_candidate_frames+=1
        else:
            self.target_class_candidate=current_class
            self.target_class_candidate_frames=1
        if self.target_class_candidate_frames < self.target_class_confirm_frames:
            return
        last_sample_time=self.target_last_sample_times.get(
            int(current_class),0.0
        )
        if capture_time-last_sample_time < self.target_sample_interval:
            return
        observation={
            "class":int(current_class),
            "confidence":float(confidence),
            "dx":float(dx),
            "dy":float(dy),
            "capture_time":float(capture_time),
            "frame_seq":int(frame_seq),
            "queued_time":float(now),
        }
        with self.vision_sync_lock:
            self.pending_synced_targets.append(observation)
            del self.pending_synced_targets[:-100]
        self.target_last_sample_times[int(current_class)]=float(capture_time)
        self.process_pending_synced_targets()

    def process_pending_synced_targets(self):
        """Solve queued observations only after both pose streams bracket them."""
        now=time.monotonic()
        with self.vision_sync_lock:
            pending=list(self.pending_synced_targets)
            self.pending_synced_targets=[]
        keep=[]
        for observation in pending:
            solved,status=self.solve_target_gps_at(
                observation["dx"],
                observation["dy"],
                observation["capture_time"],
                observation["frame_seq"]
            )
            if solved is None:
                may_receive_future_pose=(
                    status == "clock_not_ready"
                    or status.endswith("need_future")
                )
                waiting=now-observation["queued_time"]
                if (
                    may_receive_future_pose
                    and waiting <= self.vision_sync_pending_timeout
                ):
                    keep.append(observation)
                    continue
                rospy.logwarn_throttle(
                    1.0,
                    "Synchronized target sample rejected: %s wait=%.3fs",
                    status,
                    waiting
                )
                continue
            solved["confidence"]=observation["confidence"]
            target_class=observation["class"]
            with self.target_record_lock:
                samples=self.target_records.setdefault(target_class,[])
                samples.append(solved)
                del samples[:-self.target_max_samples]
                sample_count=len(samples)
            rospy.loginfo_throttle(
                0.5,
                "SURVEY SYNC class=%d gps=(%.7f, %.7f) range=%.1fm "
                "frame=%d pose_gap=%.3fs samples=%d",
                target_class,
                solved["lat"],
                solved["lon"],
                solved["range"],
                solved["frame_seq"],
                solved["sync_gap"],
                sample_count
            )
            self.report_qgc_survey_targets()
        if keep:
            with self.vision_sync_lock:
                self.pending_synced_targets=keep+self.pending_synced_targets
                del self.pending_synced_targets[:-100]

    def filtered_survey_targets(self):
        """Return class records with enough inliers around their GPS median."""
        result={}
        with self.target_record_lock:
            records={key:list(value) for key,value in self.target_records.items()}
        for target_class,samples in records.items():
            if len(samples) < self.target_min_samples:
                continue
            lat0=median(sample["lat"] for sample in samples)
            lon0=median(sample["lon"] for sample in samples)
            inliers=[
                sample for sample in samples
                if self.gps_distance_between(
                    lat0, lon0, sample["lat"], sample["lon"]
                ) <= self.target_cluster_radius
            ]
            if len(inliers) < self.target_min_samples:
                continue
            lat=median(sample["lat"] for sample in inliers)
            lon=median(sample["lon"] for sample in inliers)
            spread=max(
                self.gps_distance_between(
                    lat, lon, sample["lat"], sample["lon"]
                )
                for sample in inliers
            )
            result[int(target_class)]={
                "lat":lat,
                "lon":lon,
                "samples":len(inliers),
                "spread":spread,
                # A median prevents a single high-confidence false positive
                # from outranking a class observed consistently over time.
                "confidence":median(
                    sample["confidence"] for sample in inliers
                )
            }
        if len(result) <= self.target_max_output_classes:
            return result

        ranked=sorted(
            result.items(),
            key=lambda item:(
                item[1]["confidence"],
                item[1]["samples"],
                -item[1]["spread"],
                item[0],
            ),
            reverse=True
        )
        selected=ranked[:self.target_max_output_classes]
        rejected=ranked[self.target_max_output_classes:]
        rospy.logwarn_throttle(
            1.0,
            "More than %d GPS-qualified target classes; keeping highest "
            "confidence classes=%s rejected=%s",
            self.target_max_output_classes,
            [
                "%02d@%.3f" % (target_class,target["confidence"])
                for target_class,target in selected
            ],
            [
                "%02d@%.3f" % (target_class,target["confidence"])
                for target_class,target in rejected
            ]
        )
        return dict(selected)

    def build_survey_fallback_center_target(self):
        """Return the area centroid of the ordered visual-route endpoints."""
        mission_by_seq={wp["index"]:wp for wp in self.mission_wp}
        missing=[
            seq for seq in self.survey_fallback_center_seqs
            if seq not in mission_by_seq
        ]
        if missing:
            rospy.logerr(
                "Survey fallback center cannot be built; mission seqs are "
                "missing: %s",
                missing
            )
            return None

        waypoints=[
            mission_by_seq[seq]
            for seq in self.survey_fallback_center_seqs
        ]
        ref_lat=waypoints[0]["lat"]
        ref_lon=waypoints[0]["lon"]
        # Standard polygon formula uses x=east and y=north.  The configured
        # sequence is clockwise, but the signed formula works for either
        # winding and therefore remains safe if a mission is mirrored.
        points=[]
        for waypoint in waypoints:
            north,east=self.gps_to_local_ne(
                waypoint["lat"], waypoint["lon"], ref_lat, ref_lon
            )
            points.append((east,north))

        twice_area=0.0
        centroid_east_numerator=0.0
        centroid_north_numerator=0.0
        for current,following in zip(points, points[1:]+points[:1]):
            east,north=current
            next_east,next_north=following
            cross=east*next_north-next_east*north
            twice_area+=cross
            centroid_east_numerator+=(east+next_east)*cross
            centroid_north_numerator+=(north+next_north)*cross

        if abs(twice_area) >= 1.0:
            center_east=centroid_east_numerator/(3.0*twice_area)
            center_north=centroid_north_numerator/(3.0*twice_area)
            method="polygon-centroid"
        else:
            # Degenerate geometry must still produce a deterministic point;
            # averaging remains inside a coincident/collinear waypoint set.
            center_east=sum(point[0] for point in points)/len(points)
            center_north=sum(point[1] for point in points)/len(points)
            method="vertex-mean"
            rospy.logwarn(
                "Fallback waypoint polygon is degenerate; using vertex mean"
            )

        center_lat,center_lon=self.local_ne_to_gps(
            center_north, center_east, ref_lat, ref_lon
        )
        winding="CCW" if twice_area > 0.0 else "CW"
        rospy.logwarn(
            "Survey zero-target fallback ready: seqs=%s winding=%s "
            "method=%s center=(%.7f, %.7f)",
            list(self.survey_fallback_center_seqs),
            winding,
            method,
            center_lat,
            center_lon
        )
        return {
            "lat":center_lat,
            "lon":center_lon,
            "samples":0,
            "spread":0.0,
            "synthetic":True,
            "source":method
        }

    def restart_survey_cycle_if_needed(self, targets):
        """Return to the pre-survey waypoint until all cycles are complete."""
        if (
            not self.attack_enabled
            or not self.survey_retry_enabled
            or self.survey_cycle >= self.survey_max_cycles
        ):
            return False
        if self.survey_repeat_start_pos is None:
            self.enter_failsafe(
                "survey retry start waypoint is unavailable"
            )
            return True

        previous_cycle=self.survey_cycle
        self.survey_cycle+=1
        self.attack_pending_after_survey=False
        self.attack_pending_allow_partial=False
        self.set_vision_enabled(False)
        self.active_visual_route=None
        if self.visual_routes:
            self.visual_route_start=self.visual_routes[0]["start"]
            self.visual_route_end=self.visual_routes[0]["end"]
        self.current_wp=self.survey_repeat_start_pos
        self.set_navigation_line_anchor_from_current_position(
            self.get_current_target()
        )
        rospy.logwarn(
            "Survey cycle %d/%d ended with %d valid classes %s; "
            "returning to mission seq %d for cycle %d/%d without clearing "
            "existing GPS samples",
            previous_cycle,
            self.survey_max_cycles,
            len(targets),
            sorted(targets.keys()),
            self.survey_repeat_start_seq,
            self.survey_cycle,
            self.survey_max_cycles
        )
        self.send_qgc_status(
            "SURVEY REPEAT %d/%d WP%d VALID %d" % (
                self.survey_cycle,
                self.survey_max_cycles,
                self.survey_repeat_start_seq,
                len(targets)
            ),
            mavutil.mavlink.MAV_SEVERITY_WARNING
        )
        return True

    def send_qgc_target_summary(self, targets=None, force=False):
        """Repeat all GPS-qualified classes so QGC keeps them prominent."""
        if not self.qgc_statustext_enabled:
            return False
        if targets is None:
            targets=self.filtered_survey_targets()
        if not targets:
            return False
        now=time.monotonic()
        if (
            not force
            and now-self.qgc_last_target_summary_time
            < self.qgc_target_summary_interval
        ):
            return False
        ranked_classes=sorted(targets.keys())
        class_list=",".join("%02d" % value for value in ranked_classes)
        self.qgc_last_target_summary_time=now
        return self.send_qgc_status(
            class_list,
            mavutil.mavlink.MAV_SEVERITY_WARNING
        )

    def report_qgc_survey_targets(self):
        """Immediately announce every newly GPS-qualified survey target."""
        targets=self.filtered_survey_targets()
        new_classes=[
            target_class for target_class in sorted(targets.keys())
            if target_class not in self.qgc_reported_geo_classes
        ]
        if not new_classes:
            return self.send_qgc_target_summary(targets=targets)
        for target_class in new_classes:
            target=targets[target_class]
            self.qgc_reported_geo_classes.add(target_class)
            rospy.logwarn(
                "QGC target report: class=%d gps=(%.7f, %.7f) "
                "samples=%d spread=%.1fm",
                target_class,
                target["lat"],
                target["lon"],
                target["samples"],
                target["spread"]
            )
            self.send_qgc_status(
                "TARGET %02d VALID %.7f %.7f" % (
                    target_class,
                    target["lat"],
                    target["lon"]
                ),
                mavutil.mavlink.MAV_SEVERITY_WARNING
            )
        # Leave the new-target warning visible for one full repeat interval.
        # The persistent all-target summary is sent by the main loop after it.
        self.qgc_last_target_summary_time=time.monotonic()
        return True

    def set_attack_drop_enabled(self, enabled):
        enabled=bool(enabled)
        if enabled == self.attack_drop_enabled:
            return
        self.attack_drop_enabled=enabled
        self.attack_drop_enable_pub.publish(Bool(data=enabled))
        rospy.logwarn("Attack drop authorization: %s", enabled)

    def prepare_attack_route(self, allow_partial=False):
        """Lock an attack point after the final survey cycle.

        Normal completion (three or more valid number classes) keeps the
        established median-number rule.  After the configured last survey
        cycle, two classes select the number closest to 50, one class selects
        itself, and zero classes select the mission-quadrilateral centroid.
        """
        if not self.attack_enabled:
            return False
        if (
            self.attack_require_payload_ready
            and (
                not self.payload_release_enabled
                or self.payload_released
            )
        ):
            rospy.logerr(
                "Attack skipped: payload bridge is disabled or already used"
            )
            return False
        targets=self.filtered_survey_targets()
        if len(targets) < self.attack_required_classes and not allow_partial:
            rospy.logwarn(
                "Attack skipped: only %d/%d valid target classes; records=%s",
                len(targets),
                self.attack_required_classes,
                sorted((key, len(value)) for key,value in self.target_records.items())
            )
            return False
        if targets and not self.camera_calibration_valid():
            rospy.logerr("Attack skipped: camera fx/fy are not calibrated")
            return False
        if self.visual_route_start is None or self.visual_route_end is None:
            rospy.logerr("Attack skipped: survey route endpoints are unavailable")
            return False
        geometry=self.get_visual_route_geometry()
        if geometry is None:
            rospy.logerr("Attack skipped: survey route geometry is invalid")
            return False

        ranked_classes=sorted(targets.keys())
        fallback_center=False
        if len(ranked_classes) >= self.attack_required_classes:
            # Keep the established median-number rule for a complete survey.
            # For an even count, use the lower middle observed class.
            selected_class=ranked_classes[(len(ranked_classes)-1)//2]
            selected=targets[selected_class]
            selection_reason="median"
        elif len(ranked_classes) == 2 and allow_partial:
            # A numeric tie around 50 is resolved toward the smaller number.
            selected_class=min(
                ranked_classes,
                key=lambda value:(
                    abs(value-self.survey_fallback_reference_number),
                    value
                )
            )
            selected=targets[selected_class]
            selection_reason="closest-to-%d" % (
                self.survey_fallback_reference_number
            )
        elif len(ranked_classes) == 1 and allow_partial:
            selected_class=ranked_classes[0]
            selected=targets[selected_class]
            selection_reason="only-valid-target"
        elif not ranked_classes and allow_partial:
            selected_class=-1
            selected=self.survey_fallback_center_target
            fallback_center=True
            selection_reason="four-waypoint-center"
            if selected is None:
                rospy.logerr(
                    "Attack skipped: zero-target fallback center is unavailable"
                )
                return False
        else:
            rospy.logerr(
                "Attack selection has no rule for %d valid classes "
                "(allow_partial=%s)",
                len(ranked_classes),
                allow_partial
            )
            return False

        selected_n,selected_e=self.gps_to_local_ne(
            selected["lat"],
            selected["lon"],
            self.visual_route_start["lat"],
            self.visual_route_start["lon"]
        )
        selected_along=(
            selected_n*geometry["unit_n"]
            + selected_e*geometry["unit_e"]
        )
        selected_cross=abs(
            selected_n*(-geometry["unit_e"])
            + selected_e*geometry["unit_n"]
        )
        if (
            not fallback_center
            and (
            selected_cross > self.attack_target_corridor
            or selected_along < -self.attack_target_end_margin
            or selected_along
            > geometry["route_length"]+self.attack_target_end_margin
            )
        ):
            rospy.logerr(
                "Attack skipped: selected target is outside survey corridor "
                "along=%.1fm cross=%.1fm",
                selected_along,
                selected_cross
            )
            return False
        if fallback_center:
            rospy.logwarn(
                "Zero-target fallback center selected from mission seqs %s; "
                "survey-corridor rejection is not applied to this "
                "mission-derived point (along=%.1fm cross=%.1fm)",
                list(self.survey_fallback_center_seqs),
                selected_along,
                selected_cross
            )
        self.selected_target_class=selected_class
        self.selected_target=selected
        # Attack opposite to the final survey direction.  The selected ground
        # GPS anchors the straight run; it is not a terminal loiter waypoint.
        self.attack_unit_n=-geometry["unit_n"]
        self.attack_unit_e=-geometry["unit_e"]
        self.attack_effective_entry_distance=self.attack_entry_distance
        if self.ballistic_drop_enabled:
            design_height=(
                self.attack_relative_altitude-self.target_ground_relative_alt
                if math.isfinite(self.attack_relative_altitude)
                else self.relative_alt-self.target_ground_relative_alt
            )
            design_speed=max(
                self.groundspeed,
                self.ballistic_design_groundspeed
            )
            design_solution=self.ballistic_distance(
                design_height,
                design_speed,
                self.ballistic_gravity,
                self.ballistic_release_delay,
                self.ballistic_distance_scale
            )
            if design_solution is not None:
                required_entry=(
                    design_solution["release_distance"]
                    + self.ballistic_release_lead
                    + self.ballistic_entry_margin
                )
                self.attack_effective_entry_distance=max(
                    self.attack_effective_entry_distance,
                    required_entry
                )
        entry_n=-self.attack_unit_n*self.attack_effective_entry_distance
        entry_e=-self.attack_unit_e*self.attack_effective_entry_distance
        exit_n=self.attack_unit_n*self.attack_exit_distance
        exit_e=self.attack_unit_e*self.attack_exit_distance
        entry_lat,entry_lon=self.local_ne_to_gps(
            entry_n, entry_e, selected["lat"], selected["lon"]
        )
        exit_lat,exit_lon=self.local_ne_to_gps(
            exit_n, exit_e, selected["lat"], selected["lon"]
        )
        base=self.visual_route_end
        if math.isfinite(self.attack_relative_altitude):
            if (
                base["setpoint_frame"]
                == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
            ):
                attack_alt=self.attack_relative_altitude
            elif (
                base["setpoint_frame"]
                == mavutil.mavlink.MAV_FRAME_GLOBAL_INT
                and math.isfinite(self.offboard_home_amsl)
            ):
                attack_alt=(
                    self.offboard_home_amsl
                    + self.attack_relative_altitude
                )
            else:
                rospy.logerr(
                    "Attack skipped: cannot express %.1fm relative attack "
                    "altitude in mission frame %d",
                    self.attack_relative_altitude,
                    base["setpoint_frame"]
                )
                return False
        else:
            attack_alt=float(base["alt"])+self.attack_altitude_offset
        self.attack_entry=dict(base)
        self.attack_entry.update({
            "index":-100,
            "lat":entry_lat,
            "lon":entry_lon,
            "alt":attack_alt
        })
        self.attack_exit=dict(base)
        self.attack_exit.update({
            "index":-101,
            "lat":exit_lat,
            "lon":exit_lon,
            "alt":attack_alt
        })
        self.attack_resume_wp=self.current_wp+1
        self.attack_pass_index=1
        self.ballistic_release_requested=False
        self.attack_selected_class_pub.publish(Int32(data=selected_class))
        self.set_attack_drop_enabled(False)
        # Reset the survey latch before the attack pass.  Class -1 is the
        # deliberate zero-target center fallback, so no observation can
        # activate lateral visual correction and GPS guidance stays primary.
        self.set_vision_enabled(False)
        self.set_vision_enabled(True)
        self.state="ATTACK_ENTRY"
        self.state_entered=time.monotonic()
        selected_label=(
            "CENTER" if fallback_center else "%02d" % selected_class
        )
        rospy.logwarn(
            "Attack route ready: selection=%s target=%s valid_classes=%s "
            "gps=(%.7f, %.7f) samples=%d spread=%.1fm "
            "entry=%.0fm exit=%.0fm",
            selection_reason,
            selected_label,
            ranked_classes,
            selected["lat"],
            selected["lon"],
            selected["samples"],
            selected["spread"],
            self.attack_effective_entry_distance,
            self.attack_exit_distance
        )
        if fallback_center:
            center_seq_text="/".join(
                str(value) for value in self.survey_fallback_center_seqs
            )
            self.send_qgc_status(
                "ATTACK CENTER WP%s LOCKED" % center_seq_text,
                mavutil.mavlink.MAV_SEVERITY_WARNING
            )
        else:
            self.send_qgc_status(
                "ATTACK %02d %s: %s" % (
                    selected_class,
                    selection_reason.upper(),
                    ",".join("%02d" % value for value in ranked_classes)
                ),
                mavutil.mavlink.MAV_SEVERITY_WARNING
            )
        return True

    def payload_request_callback(self, msg):
        """Queue one release request without touching MAVLink in ROS thread."""
        if not bool(msg.data):
            return
        if not self.payload_accept_external_requests:
            rospy.logwarn_throttle(
                2.0,
                "External payload request ignored; ballistic release owns "
                "the drop decision"
            )
            return
        self.queue_payload_release_request("external ROS request")

    def queue_payload_release_request(self, source):
        """Queue a release while preserving the existing actuator safety gate."""
        if not self.payload_release_enabled:
            self.publish_payload_result(False, "payload bridge disabled")
            return False
        if self.pilot_override_latched:
            self.publish_payload_result(False, "pilot override is latched")
            return False
        if self.state == "FAILSAFE":
            self.publish_payload_result(False, "controller is in FAILSAFE")
            return False
        with self.payload_lock:
            if self.payload_released:
                self.payload_result_pub.publish(Bool(data=True))
                return False
            if (
                self.payload_command_in_progress
                or self.payload_request_pending
                or self.payload_release_hold_started is not None
            ):
                return False
            self.payload_request_pending=True
            self.payload_request_time=time.monotonic()
        rospy.logwarn(
            "Payload release request queued by %s; awaiting safety gate",
            source
        )
        return True

    def payload_gate_error(self):
        """Return None only when the main controller authorizes release."""
        if not self.payload_release_enabled:
            return "payload bridge disabled"
        if not self.payload_safe_initialized:
            return "payload actuator safe position was not confirmed after arming"
        if not self.attack_drop_enabled:
            return "attack-run drop authorization is disabled"
        if self.selected_target_class is None:
            return "attack target class is not locked"
        if self.payload_released:
            return "payload already released"
        if self.pilot_override_latched:
            return "pilot override is latched"
        if self.state == "FAILSAFE":
            return "controller is in FAILSAFE"
        if str(self.state).upper() not in self.payload_allowed_states:
            return "state %s is not allowed" % self.state
        mode=self.canonical_mode_name(self.px4_mode)
        if self.payload_allowed_modes and mode not in self.payload_allowed_modes:
            return "mode %s is not allowed" % (mode or "UNKNOWN")
        if not self.px4_armed:
            return "PX4 is not armed"
        if self.payload_require_vision_enabled and not self.vision_enable:
            return "vision release window is not enabled"
        if not self.mavlink_heartbeat_is_fresh():
            return "PX4 heartbeat is stale"
        if not self.telemetry_is_fresh(self.state_last_update):
            return "PX4 mode/arm state is stale"
        if not self.telemetry_is_fresh(self.gps_last_update):
            return "PX4 global position is stale"
        return None

    def publish_payload_result(self, success, text):
        self.payload_result_pub.publish(Bool(data=bool(success)))
        self.payload_status_pub.publish(String(data=str(text)))
        if success:
            rospy.logwarn("PAYLOAD RELEASE CONFIRMED: %s", text)
            self.send_qgc_status(
                "PAYLOAD RELEASE CONFIRMED",
                mavutil.mavlink.MAV_SEVERITY_NOTICE
            )
        else:
            rospy.logerr("PAYLOAD RELEASE REJECTED/FAILED: %s", text)
            self.send_qgc_status(
                "PAYLOAD RELEASE FAILED - CHECK LOCAL LOG",
                mavutil.mavlink.MAV_SEVERITY_ERROR
            )

    def reject_payload_request(self, reason):
        with self.payload_lock:
            had_request=(
                self.payload_request_pending
                or self.payload_command_in_progress
                or self.payload_release_hold_started is not None
            )
            self.payload_request_pending=False
            self.payload_command_in_progress=False
            self.payload_ack_result=None
            self.payload_command_attempts=0
            self.payload_command_purpose=None
            self.payload_release_hold_started=None
            self.payload_release_hold_last_sent=0.0
        if had_request:
            self.publish_payload_result(False, reason)

    def fail_payload_safe_initialization(self, reason):
        """Fail closed if PX4 cannot confirm the armed safe-position command."""
        with self.payload_lock:
            self.payload_command_in_progress=False
            self.payload_ack_result=None
            self.payload_command_attempts=0
            self.payload_command_purpose=None
            self.payload_safe_initialized=False
        message="payload safe-position initialization failed: %s" % reason
        rospy.logerr(message)
        self.send_qgc_status(
            "PAYLOAD SAFE INIT FAILED",
            mavutil.mavlink.MAV_SEVERITY_ERROR
        )
        self.enter_failsafe(message)

    def begin_payload_safe_initialization(self):
        """Command the safe value once after PX4 arms, before hand launch."""
        if not self.payload_release_enabled:
            self.payload_safe_initialized=True
            return True
        with self.payload_lock:
            if self.payload_safe_initialized:
                return True
            if self.payload_command_in_progress:
                return self.payload_command_purpose == "safe_init"
            if self.payload_request_pending or self.payload_released:
                self.fail_payload_safe_initialization(
                    "unexpected release state before takeoff"
                )
                return False
            self.payload_command_attempts=0
        rospy.logwarn(
            "PX4 armed; commanding payload SAFE position before launch: "
            "actuator=%d value=%.2f",
            self.payload_actuator_index,
            self.payload_safe_value
        )
        self.send_payload_actuator_command(
            self.payload_safe_value,
            purpose="safe_init"
        )
        return False

    def send_payload_actuator_command(self, value=None, purpose="release"):
        """Send one MAV_CMD_DO_SET_ACTUATOR through the owned MAVLink link."""
        if value is None:
            value=self.payload_release_value
        value=max(-1.0,min(1.0,float(value)))
        params=[float("nan")]*6
        params[self.payload_actuator_index-1]=value
        command=getattr(
            mavutil.mavlink,
            "MAV_CMD_DO_SET_ACTUATOR",
            187
        )
        # Mark the transaction active before writing to the link.  SITL can
        # return COMMAND_ACK quickly enough for the reader thread to observe it
        # immediately after command_long_send returns.
        with self.payload_lock:
            self.payload_command_attempts+=1
            attempt=self.payload_command_attempts
            self.payload_command_sent_at=time.monotonic()
            self.payload_ack_result=None
            self.payload_command_in_progress=True
            self.payload_command_purpose=str(purpose)
            self.payload_command_value=value
        with self._mav_lock:
            self.master.mav.command_long_send(
                self.target_system,
                self.target_component,
                command,
                0,
                params[0], params[1], params[2],
                params[3], params[4], params[5],
                0.0
            )
        rospy.logwarn(
            "Sent payload actuator command: purpose=%s actuator=%d "
            "value=%.2f attempt=%d/%d",
            purpose,
            self.payload_actuator_index,
            value,
            attempt,
            self.payload_command_retries
        )

    def process_payload_release(self):
        """Non-blocking request/COMMAND_ACK state machine called at 20 Hz."""
        now=time.monotonic()
        with self.payload_lock:
            pending=self.payload_request_pending
            in_progress=self.payload_command_in_progress
            request_time=self.payload_request_time
            sent_at=self.payload_command_sent_at
            ack_result=self.payload_ack_result
            attempts=self.payload_command_attempts
            command_purpose=self.payload_command_purpose
            command_value=self.payload_command_value
            hold_started=self.payload_release_hold_started
            hold_last_sent=self.payload_release_hold_last_sent

        if self.payload_released:
            return

        if hold_started is not None:
            gate_error=self.payload_gate_error()
            if gate_error is not None:
                self.reject_payload_request(
                    "release hold interrupted: %s" % gate_error
                )
                return
            hold_elapsed=now-hold_started
            if (
                hold_elapsed >= self.payload_release_hold_duration
                and not in_progress
            ):
                with self.payload_lock:
                    self.payload_released=True
                    self.payload_request_pending=False
                    self.payload_command_in_progress=False
                    self.payload_ack_result=None
                    self.payload_command_attempts=0
                    self.payload_command_purpose=None
                    self.payload_release_hold_started=None
                    self.payload_release_hold_last_sent=0.0
                self.publish_payload_result(
                    True,
                    "PX4 accepted MAV_CMD_DO_SET_ACTUATOR actuator=%d "
                    "value=%.2f and release was held for %.2fs without "
                    "automatic safe reset"
                    % (
                        self.payload_actuator_index,
                        self.payload_release_value,
                        self.payload_release_hold_duration
                    )
                )
                return
            if (
                not in_progress
                and now-hold_last_sent
                >= self.payload_release_repeat_interval
            ):
                self.send_payload_actuator_command(
                    self.payload_release_value,
                    purpose="release_hold"
                )
                with self.payload_lock:
                    self.payload_release_hold_last_sent=now
                return

        if pending and not in_progress:
            if now-request_time > self.payload_request_timeout:
                self.reject_payload_request("release request expired")
                return
            gate_error=self.payload_gate_error()
            if gate_error is not None:
                self.reject_payload_request(gate_error)
                return
            self.send_payload_actuator_command(
                self.payload_release_value,
                purpose="release"
            )
            return

        if not in_progress:
            return

        accepted=getattr(mavutil.mavlink, "MAV_RESULT_ACCEPTED", 0)
        in_progress_result=getattr(
            mavutil.mavlink,
            "MAV_RESULT_IN_PROGRESS",
            5
        )
        if ack_result is not None:
            if ack_result == accepted:
                if command_purpose == "safe_init":
                    with self.payload_lock:
                        self.payload_safe_initialized=True
                        self.payload_command_in_progress=False
                        self.payload_ack_result=None
                        self.payload_command_attempts=0
                        self.payload_command_purpose=None
                    rospy.logwarn(
                        "PAYLOAD SAFE POSITION CONFIRMED: PX4 accepted "
                        "actuator=%d value=%.2f",
                        self.payload_actuator_index,
                        command_value
                    )
                    self.send_qgc_status(
                        "PAYLOAD SAFE POSITION CONFIRMED",
                        mavutil.mavlink.MAV_SEVERITY_NOTICE
                    )
                    return
                if command_purpose == "release_hold":
                    with self.payload_lock:
                        self.payload_command_in_progress=False
                        self.payload_ack_result=None
                        self.payload_command_attempts=0
                        self.payload_command_purpose=None
                    rospy.loginfo_throttle(
                        0.5,
                        "PAYLOAD RELEASE HOLD active: actuator=%d value=%.2f",
                        self.payload_actuator_index,
                        command_value
                    )
                    return
                if self.payload_release_hold_duration > 0.0:
                    with self.payload_lock:
                        self.payload_request_pending=False
                        self.payload_command_in_progress=False
                        self.payload_ack_result=None
                        self.payload_command_attempts=0
                        self.payload_command_purpose=None
                        self.payload_release_hold_started=now
                        self.payload_release_hold_last_sent=sent_at
                    rospy.logwarn(
                        "PX4 accepted initial payload RELEASE; holding "
                        "actuator=%d value=%.2f for %.2fs with %.2fs refresh",
                        self.payload_actuator_index,
                        self.payload_release_value,
                        self.payload_release_hold_duration,
                        self.payload_release_repeat_interval
                    )
                    self.send_qgc_status(
                        "PAYLOAD RELEASE HOLD %.1FS"
                        % self.payload_release_hold_duration,
                        mavutil.mavlink.MAV_SEVERITY_WARNING
                    )
                    return
                with self.payload_lock:
                    self.payload_released=True
                    self.payload_request_pending=False
                    self.payload_command_in_progress=False
                    self.payload_ack_result=None
                    self.payload_command_attempts=0
                    self.payload_command_purpose=None
                    self.payload_release_hold_started=None
                    self.payload_release_hold_last_sent=0.0
                self.publish_payload_result(
                    True,
                    "PX4 accepted MAV_CMD_DO_SET_ACTUATOR actuator=%d value=%.2f"
                    % (self.payload_actuator_index, self.payload_release_value)
                )
                return
            if ack_result == in_progress_result:
                with self.payload_lock:
                    self.payload_ack_result=None
                    self.payload_command_sent_at=now
                return
            if attempts >= self.payload_command_retries:
                if command_purpose == "safe_init":
                    self.fail_payload_safe_initialization(
                        "PX4 rejected command result=%d after %d attempts"
                        % (ack_result, attempts)
                    )
                    return
                self.reject_payload_request(
                    "PX4 command rejected result=%d after %d attempts"
                    % (ack_result, attempts)
                )
                return
            self.send_payload_actuator_command(
                command_value,
                purpose=command_purpose or "release"
            )
            return

        if now-sent_at >= self.payload_command_timeout:
            if attempts >= self.payload_command_retries:
                if command_purpose == "safe_init":
                    self.fail_payload_safe_initialization(
                        "COMMAND_ACK timeout after %d attempts" % attempts
                    )
                    return
                self.reject_payload_request(
                    "PX4 payload COMMAND_ACK timeout after %d attempts"
                    % attempts
                )
            else:
                self.send_payload_actuator_command(
                    command_value,
                    purpose=command_purpose or "release"
                )

    def set_vision_enabled(self, enabled):
        enabled=bool(enabled)
        if enabled == self.vision_enable:
            return
        self.vision_enable=enabled
        self.vision_start_pub.publish(Bool(data=enabled))
        self.yaw_pid.reset()
        self.visual_course_offset=0.0
        self.visual_lateral_offset=0.0
        self.visual_last_control_time=None
        self.visual_valid_frames=0
        self.visual_dx_history=[]
        self.visual_consistent_dx=0.0
        self.vision_last_valid_time=0.0
        self.visual_guidance_active=False
        self.visual_guidance_activated_at=0.0
        self.target_class_candidate=None
        self.target_class_candidate_frames=0
        self.target_last_sample_times={}
        with self.vision_sync_lock:
            self.pending_synced_targets=[]
        self.last_sync_frame_seq=-1
        self.last_sync_capture_time=0.0
        if enabled:
            self.vision_target_notified=False
            self.qgc_class_candidate=None
            self.qgc_class_candidate_frames=0
            self.qgc_notified_target_classes.clear()
        if not enabled:
            self.detected=False
            self.locked=False
            self.qgc_class_candidate=None
            self.qgc_class_candidate_frames=0
        rospy.loginfo(
            "Vision correction: %s",
            "enabled" if enabled else "disabled"
        )
        self.send_qgc_status(
            "VISION WINDOW ENABLED" if enabled
            else "VISION WINDOW DISABLED"
        )

    def on_shutdown(self):
        if hasattr(self, "_reader_stop"):
            self._reader_stop.set()
        if hasattr(self, "vision_start_pub"):
            self.vision_start_pub.publish(Bool(data=False))
        if hasattr(self, "attack_drop_enable_pub"):
            self.attack_drop_enable_pub.publish(Bool(data=False))

    def start_mavlink_reader(self):
        """Receive all PX4 telemetry on the single direct MAVLink link."""
        if self._reader_thread is not None:
            return
        self._reader_thread=threading.Thread(
            target=self.mavlink_reader_loop,
            name="px4_mavlink_reader",
            daemon=True
        )
        self._reader_thread.start()

    def request_message_interval(self, message_id, rate_hz):
        interval_us=int(1.0e6/max(float(rate_hz), 0.1))
        with self._mav_lock:
            self.master.mav.command_long_send(
                self.target_system,
                self.target_component,
                getattr(
                    mavutil.mavlink,
                    "MAV_CMD_SET_MESSAGE_INTERVAL",
                    511
                ),
                0,
                float(message_id),
                float(interval_us),
                0.0, 0.0, 0.0, 0.0, 0.0
            )

    def request_direct_telemetry_streams(self):
        """Ask PX4 for the direct streams used by the state machine."""
        streams=(
            (
                getattr(
                    mavutil.mavlink,
                    "MAVLINK_MSG_ID_GLOBAL_POSITION_INT",
                    33
                ),
                self.vision_sync_position_rate_hz
            ),
            (
                getattr(
                    mavutil.mavlink,
                    "MAVLINK_MSG_ID_ATTITUDE",
                    30
                ),
                self.vision_sync_attitude_rate_hz
            ),
            (
                getattr(
                    mavutil.mavlink,
                    "MAVLINK_MSG_ID_VFR_HUD",
                    74
                ),
                5.0
            ),
            (
                getattr(
                    mavutil.mavlink,
                    "MAVLINK_MSG_ID_EXTENDED_SYS_STATE",
                    245
                ),
                2.0
            ),
            (
                getattr(
                    mavutil.mavlink,
                    "MAVLINK_MSG_ID_MISSION_CURRENT",
                    42
                ),
                2.0
            )
        )
        for message_id, rate_hz in streams:
            self.request_message_interval(message_id, rate_hz)

    def mavlink_reader_loop(self):
        while (
            not rospy.is_shutdown()
            and not self._reader_stop.is_set()
        ):
            try:
                with self._mav_lock:
                    msg=self.master.recv_match(blocking=False)
                if msg is None:
                    time.sleep(0.01)
                    continue
                if msg.get_srcSystem() != self.target_system:
                    continue
                msg_type=msg.get_type()
                now=time.monotonic()
                if msg_type == "TIMESYNC":
                    self.handle_timesync_message(msg,now)
                elif msg_type == "HEARTBEAT":
                    if msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                        self.last_heartbeat=now
                        self.state_last_update=now
                        self.state_received=True
                        self.px4_armed=bool(
                            msg.base_mode
                            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                        )
                        self.px4_custom_mode=int(msg.custom_mode)
                        main_mode=(self.px4_custom_mode >> 16) & 0xFF
                        sub_mode=(self.px4_custom_mode >> 24) & 0xFF
                        mode=mavutil.mode_string_v10(msg)
                        self.px4_mode=(
                            "" if mode is None else str(mode)
                        )
                        if main_mode == 6:
                            self.px4_mode="OFFBOARD"
                        elif main_mode == 4 and sub_mode == 4:
                            self.px4_mode="AUTO.MISSION"
                elif msg_type == "GLOBAL_POSITION_INT":
                    lat=float(msg.lat)*1.0e-7
                    lon=float(msg.lon)*1.0e-7
                    amsl=float(msg.alt)*1.0e-3
                    relative=float(msg.relative_alt)*1.0e-3
                    if not (
                        math.isfinite(lat)
                        and math.isfinite(lon)
                        and math.isfinite(amsl)
                        and math.isfinite(relative)
                        and -90.0 <= lat <= 90.0
                        and -180.0 <= lon <= 180.0
                    ):
                        rospy.logerr_throttle(
                            2,
                            "Reject invalid GLOBAL_POSITION_INT sample"
                        )
                        continue
                    boot_time=self.update_px4_clock_mapping(
                        getattr(msg,"time_boot_ms",None),now
                    )
                    self.lat=lat
                    self.lon=lon
                    self.amsl_alt=amsl
                    self.alt=amsl
                    self.relative_alt=relative
                    # PX4 reports both values from the same sample. Their
                    # difference is the AMSL altitude of the current Home
                    # origin and is the only conversion used by this node.
                    self.home_amsl=amsl-relative
                    self.append_position_history(
                        boot_time,lat,lon,amsl,relative,self.home_amsl
                    )
                    self.ground_velocity_north=float(msg.vx)*0.01
                    self.ground_velocity_east=float(msg.vy)*0.01
                    self.groundspeed=math.hypot(
                        self.ground_velocity_north,
                        self.ground_velocity_east
                    )
                    self.gps_last_update=now
                    self.amsl_alt_last_update=now
                    self.relative_alt_last_update=now
                    self.home_amsl_last_update=now
                    self.velocity_last_update=now
                    self.ground_velocity_vector_last_update=now
                    self.relative_alt_received=True
                    self.amsl_alt_received=True
                    self.velocity_received=True
                elif msg_type == "VFR_HUD":
                    speed=float(msg.groundspeed)
                    if math.isfinite(speed):
                        self.groundspeed=speed
                        self.velocity_last_update=now
                elif msg_type == "ATTITUDE":
                    attitude=(
                        float(msg.roll),
                        float(msg.pitch),
                        float(msg.yaw)
                    )
                    if all(math.isfinite(value) for value in attitude):
                        boot_time=self.update_px4_clock_mapping(
                            getattr(msg,"time_boot_ms",None),now
                        )
                        self.roll,self.pitch,self.yaw=attitude
                        self.append_attitude_history(
                            boot_time,
                            attitude[0],
                            attitude[1],
                            attitude[2]
                        )
                        self.attitude_last_update=now
                elif msg_type == "EXTENDED_SYS_STATE":
                    self.landed_state=int(msg.landed_state)
                    self.extended_state_received=True
                    self.extended_state_last_update=now
                elif msg_type == "MISSION_CURRENT":
                    self.mission_current_seq=int(msg.seq)
                elif msg_type == "COMMAND_ACK":
                    rospy.loginfo(
                        "PX4 COMMAND_ACK command=%d result=%d",
                        int(msg.command),
                        int(msg.result)
                    )
                    if int(msg.command) == getattr(
                        mavutil.mavlink,
                        "MAV_CMD_DO_SET_ACTUATOR",
                        187
                    ):
                        with self.payload_lock:
                            if self.payload_command_in_progress:
                                self.payload_ack_result=int(msg.result)
                elif msg_type == "STATUSTEXT":
                    status=msg.text
                    if isinstance(status, bytes):
                        status=status.decode("utf-8", errors="replace")
                    status=str(status).rstrip(chr(0))
                    if (
                        self.state == "AUTO_LAND"
                        and "Attitude failure" in status
                    ):
                        self.landing_attitude_failure=True
                    rospy.logwarn("PX4: %s", status)
            except Exception as exc:
                rospy.logerr_throttle(
                    2,
                    "MAVLink receive loop error: %s",
                    exc
                )
                time.sleep(0.05)

    def send_companion_heartbeat(self):
        now=time.monotonic()
        if now-self.last_companion_heartbeat < 1.0:
            return
        with self._mav_lock:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                mavutil.mavlink.MAV_STATE_ACTIVE
            )
        self.last_companion_heartbeat=now

    def send_qgc_status(
        self,
        text,
        severity=mavutil.mavlink.MAV_SEVERITY_INFO
    ):
        """Send one short, event-driven STATUSTEXT to QGroundControl."""
        if not self.qgc_statustext_enabled:
            return False

        try:
            # Keep QGC messages ASCII-only. Some telemetry/QGC combinations
            # display valid UTF-8 Chinese as mojibake, and STATUSTEXT is only
            # 50 bytes long. Detailed Chinese diagnostics remain in ROS logs.
            encoded=str(text).encode("ascii", errors="replace")[:50]

            if not encoded:
                return False

            with self._mav_lock:
                self.master.mav.statustext_send(
                    int(severity),
                    encoded
                )
            return True
        except Exception as exc:
            # QGC display is diagnostic only. It must never interrupt flight
            # control or turn a telemetry problem into a controller failure.
            rospy.logwarn_throttle(
                2,
                "Unable to send QGC STATUSTEXT: %s",
                exc
            )
            return False

    @staticmethod
    def canonical_mode_name(mode):
        return str(mode).strip().upper().replace("_", ".")

    def latch_pilot_override(self, mode):
        """Permanently surrender control to the pilot until node restart."""
        if self.pilot_override_latched:
            return
        self.pilot_override_latched=True
        self.pilot_override_mode=self.canonical_mode_name(mode)
        self.pilot_override_latched_at=time.monotonic()
        self.set_attack_drop_enabled(False)
        self.set_vision_enabled(False)
        self.reject_payload_request("pilot override latched: %s" % mode)
        self.state="PILOT_OVERRIDE"
        self.state_entered=self.pilot_override_latched_at
        rospy.logfatal(
            "PILOT OVERRIDE LATCHED: PX4 entered %s. All position "
            "setpoints, mission-current changes, mode requests and "
            "arm/disarm commands are blocked until this node is restarted.",
            self.pilot_override_mode
        )
        self.send_qgc_status(
            "PILOT OVERRIDE: %s" % self.pilot_override_mode,
            mavutil.mavlink.MAV_SEVERITY_CRITICAL
        )

    def check_pilot_override(self, active_states):
        """Latch only after this node has first established auto control."""
        if self.pilot_override_latched:
            return True
        if self.state not in active_states:
            return False
        if not self.telemetry_is_fresh(self.state_last_update):
            return False

        mode=self.canonical_mode_name(self.px4_mode)
        if mode in ("MISSION", "AUTO.MISSION", "OFFBOARD"):
            self.pilot_override_monitor_enabled=True
            return False

        if (
            self.pilot_override_monitor_enabled
            and mode in self.pilot_override_modes
        ):
            self.latch_pilot_override(mode)
            return True
        return False

    def enter_failsafe(self, reason):
        if self.state == "FAILSAFE":
            return
        rospy.logfatal(
            "COMPANION FAILSAFE: %s. Stop setpoints and let PX4 execute "
            "COM_OF_LOSS_T/COM_OBL_RC_ACT.",
            reason
        )
        self.send_qgc_status(
            "COMPANION FAILSAFE - CHECK LOCAL LOG",
            mavutil.mavlink.MAV_SEVERITY_CRITICAL
        )
        self.set_attack_drop_enabled(False)
        self.set_vision_enabled(False)
        self.reject_payload_request("controller failsafe: %s" % reason)
        self.state="FAILSAFE"

    def monitor_offboard(self):
        """Detect loss of the direct heartbeat stream or OFFBOARD mode."""
        if not self.telemetry_is_fresh(self.state_last_update):
            self.enter_failsafe("direct PX4 state heartbeat timeout")
            return False

        if self.px4_mode == "OFFBOARD":
            self.offboard_lost_since=None
            return True

        now=time.monotonic()
        if self.offboard_lost_since is None:
            self.offboard_lost_since=now
        elif now-self.offboard_lost_since >= self.offboard_loss_timeout:
            self.enter_failsafe(
                "PX4 left OFFBOARD mode (current mode: %s)"
                % self.px4_mode
            )
            return False
        return True


    def load_mission(self):
        """Download a complete mission and preserve coordinate semantics."""
        self.mission_wp=[]
        while self.master.recv_match(blocking=False):
            pass

        count_msg=None
        for attempt in range(3):
            rospy.logwarn(
                "Request mission list from PX4 (attempt %d/3)",
                attempt+1
            )
            self.master.mav.mission_request_list_send(
                self.target_system,
                self.target_component
            )
            count_msg=self.master.recv_match(
                type="MISSION_COUNT",
                blocking=True,
                timeout=15
            )
            if (
                count_msg is not None
                and count_msg.get_srcSystem() == self.target_system
            ):
                break
            count_msg=None

        if count_msg is None or count_msg.count <= 0:
            rospy.logerr("Mission count timeout or mission is empty")
            return False

        allowed_commands={
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            mavutil.mavlink.MAV_CMD_NAV_LOITER_TO_ALT
        }

        for seq in range(count_msg.count):
            item=None
            for attempt in range(3):
                self.master.mav.mission_request_int_send(
                    self.target_system,
                    self.target_component,
                    seq
                )
                candidate=self.master.recv_match(
                    type=["MISSION_ITEM_INT", "MISSION_ITEM"],
                    blocking=True,
                    timeout=5
                )
                if (
                    candidate is not None
                    and candidate.get_srcSystem() == self.target_system
                    and candidate.seq == seq
                ):
                    item=candidate
                    break
                rospy.logwarn(
                    "Mission item %d missing/out of sequence "
                    "(attempt %d/3)",
                    seq,
                    attempt+1
                )

            if item is None:
                rospy.logerr(
                    "Mission download incomplete at sequence %d; refusing "
                    "to arm",
                    seq
                )
                self.mission_wp=[]
                return False

            # Non-navigation mission commands may legitimately use NaN or
            # sentinel values in x/y/z. They are downloaded to complete the
            # MAVLink transaction, but are not executed by this navigator, so
            # skip them before validating positional coordinates.
            if item.command not in allowed_commands:
                rospy.loginfo(
                    "Mission seq %d command %d downloaded but not used by "
                    "the offboard navigator",
                    seq,
                    item.command
                )
                continue

            if item.get_type() == "MISSION_ITEM_INT":
                lat=float(item.x)/1e7
                lon=float(item.y)/1e7
            else:
                lat=float(item.x)
                lon=float(item.y)

            if not (
                math.isfinite(lat)
                and math.isfinite(lon)
                and math.isfinite(float(item.z))
                and -90.0 <= lat <= 90.0
                and -180.0 <= lon <= 180.0
            ):
                rospy.logerr(
                    "Mission item %d command %d contains invalid "
                    "coordinates",
                    seq,
                    item.command
                )
                self.mission_wp=[]
                return False

            wp={
                "index":seq,
                "lat":lat,
                "lon":lon,
                "alt":float(item.z),
                "command":item.command,
                "frame":item.frame
            }
            try:
                wp["setpoint_frame"]=self.position_target_frame(item.frame)
            except ValueError as exc:
                rospy.logerr("Mission item %d: %s", seq, exc)
                self.mission_wp=[]
                return False

            self.mission_wp.append(wp)
            rospy.loginfo(
                "Mission seq %d lat %.7f lon %.7f alt %.1f frame %d",
                seq,
                lat,
                lon,
                wp["alt"],
                item.frame
            )

        # Finish the mission-protocol transaction explicitly.
        self.master.mav.mission_ack_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_MISSION_ACCEPTED
        )
        rospy.logwarn(
            "Downloaded all %d mission items; %d navigation items retained",
            count_msg.count,
            len(self.mission_wp)
        )
        return bool(self.mission_wp)

    def select_takeoff_and_landing_targets(self):
        """Select PX4 mission TAKEOFF and the complete landing sequence."""
        takeoff_items=[
            wp for wp in self.mission_wp
            if wp["command"] == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        ]
        for pos, wp in enumerate(self.mission_wp):
            if (
                wp["index"] == self.takeoff_wp_seq
                and wp["command"]
                == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
            ):
                self.takeoff_target=wp
                self.takeoff_target_pos=pos
                break

        if self.takeoff_target is None and takeoff_items:
            self.takeoff_target=takeoff_items[0]
            self.takeoff_target_pos=self.mission_wp.index(
                self.takeoff_target
            )
            rospy.logwarn(
                "Configured TAKEOFF seq %d was not found; using first "
                "mission TAKEOFF seq %d",
                self.takeoff_wp_seq,
                self.takeoff_target["index"]
            )

        if self.takeoff_target is None:
            rospy.logerr(
                "Mission has no MAV_CMD_NAV_TAKEOFF item "
                "(configured seq %d)",
                self.takeoff_wp_seq
            )
            return False

        land_items=[
            wp for wp in self.mission_wp
            if wp["command"] == mavutil.mavlink.MAV_CMD_NAV_LAND
        ]
        if land_items:
            self.landing_target=land_items[-1]
        else:
            rospy.logerr(
                "Mission has no MAV_CMD_NAV_LAND item; refusing to invent "
                "a grass-landing target"
            )
            return False
        if self.landing_target is not self.mission_wp[-1]:
            rospy.logerr(
                "The final retained navigation item must be NAV_LAND "
                "(last LAND is mission seq %d)",
                self.landing_target["index"]
            )
            return False
        if len(self.mission_wp) < 3:
            rospy.logerr(
                "Mission needs a takeoff target, at least one approach/"
                "navigation point, and a final LAND item"
            )
            return False

        self.mission_requires_amsl=any(
            wp["setpoint_frame"]
            == mavutil.mavlink.MAV_FRAME_GLOBAL_INT
            for wp in self.mission_wp
        )

        land_pos=self.mission_wp.index(self.landing_target)
        if land_pos <= 0:
            rospy.logerr(
                "Final LAND seq %d has no preceding navigation item; "
                "PX4 cannot build a fixed-wing landing approach",
                self.landing_target["index"]
            )
            return False

        # Hand control to PX4 at the navigation item immediately before
        # LAND. PX4 must execute that approach item itself so that advancing
        # to LAND produces previous=approach and current=LAND. Jumping
        # directly from companion-controlled OFFBOARD flight to LAND leaves
        # previous.valid=false and can command a large turn while descending.
        self.landing_sequence_start=self.mission_wp[land_pos-1]
        if self.landing_sequence_start["command"] not in (
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            mavutil.mavlink.MAV_CMD_NAV_LOITER_TO_ALT
        ):
            rospy.logerr(
                "Final LAND seq %d must be preceded by NAV_WAYPOINT or "
                "NAV_LOITER_TO_ALT (found seq %d cmd %d)",
                self.landing_target["index"],
                self.landing_sequence_start["index"],
                self.landing_sequence_start["command"]
            )
            return False
        self.auto_landing_start_seq=(
            self.landing_sequence_start["index"]
        )
        rospy.logwarn(
            "Automatic landing handoff determined from mission: "
            "PX4 will execute approach seq=%d cmd=%d, then LAND seq=%d",
            self.landing_sequence_start["index"],
            self.landing_sequence_start["command"],
            self.landing_target["index"]
        )

        mission_by_seq={wp["index"]: wp for wp in self.mission_wp}
        mission_position={
            wp["index"]: position
            for position,wp in enumerate(self.mission_wp)
        }
        if self.attack_enabled:
            attack_start_pos=mission_position.get(
                self.attack_start_after_wp_seq
            )
            final_vision_stop_pos=mission_position.get(
                self.final_vision_stop_wp
            )
            landing_handoff_pos=mission_position.get(
                self.landing_sequence_start["index"]
            )
            if attack_start_pos is None:
                rospy.logerr(
                    "Attack start-after mission seq %d is unavailable",
                    self.attack_start_after_wp_seq
                )
                return False
            if (
                final_vision_stop_pos is None
                or attack_start_pos <= final_vision_stop_pos
            ):
                rospy.logerr(
                    "Attack start-after seq %d must follow final vision "
                    "stop seq %d",
                    self.attack_start_after_wp_seq,
                    self.final_vision_stop_wp
                )
                return False
            if (
                landing_handoff_pos is not None
                and attack_start_pos >= landing_handoff_pos
            ):
                rospy.logerr(
                    "Attack start-after seq %d must precede automatic "
                    "landing handoff seq %d",
                    self.attack_start_after_wp_seq,
                    self.landing_sequence_start["index"]
                )
                return False
            rospy.logwarn(
                "Attack scheduling: survey ends at seq=%d; generated "
                "attack starts only after seq=%d is reached",
                self.final_vision_stop_wp,
                self.attack_start_after_wp_seq
            )
        if self.attack_enabled and self.survey_retry_enabled:
            first_vision_start_seq=self.vision_windows[0][0]
            first_vision_start_pos=mission_position.get(
                first_vision_start_seq
            )
            if first_vision_start_pos is None:
                rospy.logerr(
                    "First vision start mission seq %d is unavailable",
                    first_vision_start_seq
                )
                return False
            if first_vision_start_pos <= 0:
                rospy.logerr(
                    "First vision start seq %d has no preceding retained "
                    "navigation waypoint for a survey retry",
                    first_vision_start_seq
                )
                return False
            self.survey_repeat_start_pos=first_vision_start_pos-1
            self.survey_repeat_start_seq=self.mission_wp[
                self.survey_repeat_start_pos
            ]["index"]
            self.survey_fallback_center_target=(
                self.build_survey_fallback_center_target()
            )
            if self.survey_fallback_center_target is None:
                return False
            rospy.logwarn(
                "Survey retry configured: cycles=%d repeat_seq=%d "
                "required_classes=%d fallback_center_seqs=%s",
                self.survey_max_cycles,
                self.survey_repeat_start_seq,
                self.attack_required_classes,
                list(self.survey_fallback_center_seqs)
            )

        self.visual_routes=[]
        for route_index,(start_seq,stop_seq) in enumerate(
            self.vision_windows
        ):
            start=mission_by_seq.get(start_seq)
            end=mission_by_seq.get(stop_seq)
            if start is None or end is None:
                rospy.logerr(
                    "Vision route %d mission seq %d -> %d not found; "
                    "all vision correction disabled",
                    route_index+1,
                    start_seq,
                    stop_seq
                )
                self.visual_routes=[]
                break
            if mission_position[start_seq] >= mission_position[stop_seq]:
                rospy.logerr(
                    "Vision route %d start seq %d must precede stop seq %d; "
                    "all vision correction disabled",
                    route_index+1,
                    start_seq,
                    stop_seq
                )
                self.visual_routes=[]
                break
            if start["setpoint_frame"] != end["setpoint_frame"]:
                rospy.logerr(
                    "Vision route %d endpoints seq %d -> %d use different "
                    "altitude frames; all vision correction disabled",
                    route_index+1,
                    start_seq,
                    stop_seq
                )
                self.visual_routes=[]
                break
            self.visual_routes.append({
                "route_index":route_index,
                "start_seq":start_seq,
                "stop_seq":stop_seq,
                "start":start,
                "end":end
            })

        if len(self.visual_routes) == len(self.vision_windows):
            # The active pair is changed when each survey leg begins.  Keep
            # the first pair as a harmless default before navigation starts.
            self.visual_route_start=self.visual_routes[0]["start"]
            self.visual_route_end=self.visual_routes[0]["end"]
            rospy.logwarn(
                "Validated %d vision routes: %s",
                len(self.visual_routes),
                [
                    (route["start_seq"], route["stop_seq"])
                    for route in self.visual_routes
                ]
            )
        else:
            self.visual_route_start=None
            self.visual_route_end=None

        self.current_wp=self.takeoff_target_pos

        rospy.logwarn(
            "Takeoff target: mission seq %d (%.7f, %.7f, %.1fm)",
            self.takeoff_target["index"],
            self.takeoff_target["lat"],
            self.takeoff_target["lon"],
            self.takeoff_target["alt"]
        )
        rospy.logwarn(
            "PX4 automatic landing target: mission seq %d "
            "(%.7f, %.7f, %.1fm)",
            self.landing_target["index"],
            self.landing_target["lat"],
            self.landing_target["lon"],
            self.landing_target["alt"]
        )
        return True










    #################################################
    # ARM
    #################################################




    # PX4 position, altitude and velocity are updated in mavlink_reader_loop.







    #################################################
    # IMU回调
    #################################################

    # PX4 attitude, landed state and flight mode are updated in the direct
    # MAVLink receive loop. No MAVROS telemetry callbacks are required.









    #################################################
    # 视觉回调
    #################################################

    def vision_callback(self,msg):


        now=time.monotonic()
        try:
            data=[float(value) for value in msg.data]
        except (TypeError,ValueError,OverflowError):
            rospy.logerr_throttle(1.0,"Invalid synchronized vision payload")
            return
        if len(data) < 5:
            rospy.logerr_throttle(
                1.0,"Synchronized vision payload has %d fields; expected >=5",
                len(data)
            )
            return
        (
            protocol_version,
            capture_time,
            frame_seq_value,
            publish_time,
            target_count_value,
        )=data[:5]
        if protocol_version != self.vision_sync_protocol_version:
            rospy.logerr_throttle(
                1.0,
                "Unsupported vision sync protocol %.1f",
                protocol_version
            )
            return
        if not all(math.isfinite(value) for value in data):
            rospy.logerr_throttle(1.0,"Non-finite synchronized vision data")
            return
        target_count=int(round(target_count_value))
        expected_fields=5+5*target_count
        if (
            target_count < 0
            or target_count > 100
            or abs(target_count_value-target_count) > 1.0e-6
            or len(data) != expected_fields
        ):
            rospy.logerr_throttle(
                1.0,
                "Invalid multi-target payload: count=%.3f fields=%d expected=%d",
                target_count_value,len(data),expected_fields
            )
            return
        observations=[]
        for index in range(target_count):
            offset=5+5*index
            dx,dy,number_value,confidence,move_value=data[offset:offset+5]
            number=int(round(number_value))
            if (
                abs(number_value-number) > 1.0e-6
                or number < 0
                or number > 99
                or confidence <= self.target_geo_min_confidence
            ):
                continue
            observations.append({
                "dx":float(dx),
                "dy":float(dy),
                "number":number,
                "confidence":float(confidence),
                "move":bool(move_value),
            })
        capture_age=now-capture_time
        processing_delay=publish_time-capture_time
        transport_delay=now-publish_time
        if (
            capture_age < -0.050
            or processing_delay < -0.050
            or transport_delay < -0.050
            or capture_age > self.vision_sync_max_capture_age
        ):
            rospy.logwarn_throttle(
                1.0,
                "Vision frame rejected by clock/age check: age=%.3fs "
                "process=%.3fs transport=%.3fs",
                capture_age,
                processing_delay,
                transport_delay
            )
            return
        frame_seq=int(round(frame_seq_value))
        if (
            frame_seq >= 0
            and self.last_sync_capture_time > 0.0
            and (
                capture_time <= self.last_sync_capture_time
                or (
                    frame_seq == self.last_sync_frame_seq
                    and abs(capture_time-self.last_sync_capture_time) < 1.0e-6
                )
            )
        ):
            rospy.logwarn_throttle(
                1.0,"Duplicate/out-of-order vision frame rejected: %d",frame_seq
            )
            return
        if frame_seq >= 0:
            self.last_sync_frame_seq=frame_seq
            self.last_sync_capture_time=capture_time
        if self.state == "ATTACK_RUN":
            primary=next((
                item for item in observations
                if self.selected_target_class is not None
                and item["number"] == self.selected_target_class
            ),None)
        else:
            primary=next(
                (item for item in observations if item["move"]),None
            )
        self.dx=0.0 if primary is None else primary["dx"]
        self.dy=0.0 if primary is None else primary["dy"]
        self.number=-1 if primary is None else primary["number"]
        self.confidence=0.0 if primary is None else primary["confidence"]
        self.locked=False if primary is None else primary["move"]
        current_class=int(self.number)
        self.detected=(
            self.vision_enable
            and primary is not None
            and float(self.confidence) > self.vision_min_confidence
        )
        self.vision_last_update=now

        # Every item retains the same capture time and frame number.  Record
        # all qualified signs; only the primary item below drives steering.
        for observation in observations:
            self.record_survey_target(
                observation["number"],
                observation["confidence"],
                now,
                capture_time,
                frame_seq,
                observation["dx"],
                observation["dy"]
            )

        # Target lock, class number and detector confidence are telemetry only.
        # A single invalid frame does not immediately discard the last stable
        # correction.  Only a continuous loss longer than the configured
        # timeout expires it.
        if not self.detected:
            if (
                self.vision_last_valid_time <= 0.0
                or now-self.vision_last_valid_time
                > self.visual_target_timeout
            ):
                self.deactivate_visual_guidance(
                    "stable target lost for %.1fs"
                    % self.visual_target_timeout
                )
                self.visual_dx_history=[]
                self.visual_valid_frames=0
                self.visual_consistent_dx=0.0
                self.vision_last_valid_time=0.0
                self.qgc_class_candidate=None
                self.qgc_class_candidate_frames=0
            return

        # After a genuine timeout, require a complete new consecutive-frame
        # confirmation instead of mixing old and new dx samples.
        if (
            self.vision_last_valid_time > 0.0
            and now-self.vision_last_valid_time
            > self.visual_target_timeout
        ):
            self.deactivate_visual_guidance(
                "stable target gap exceeded %.1fs"
                % self.visual_target_timeout
            )
            self.visual_dx_history=[]
            self.visual_valid_frames=0
            self.visual_consistent_dx=0.0
            self.vision_last_valid_time=0.0

        if current_class < 0:
            self.qgc_class_candidate=None
            self.qgc_class_candidate_frames=0
        elif current_class == self.qgc_class_candidate:
            self.qgc_class_candidate_frames+=1
        else:
            self.qgc_class_candidate=current_class
            self.qgc_class_candidate_frames=1

        self.visual_dx_history.append(float(self.dx))
        self.visual_dx_history=self.visual_dx_history[
            -self.visual_min_valid_frames:
        ]

        if len(self.visual_dx_history) < self.visual_min_valid_frames:
            self.visual_valid_frames=0
            return

        min_dx=min(self.visual_dx_history)
        max_dx=max(self.visual_dx_history)
        same_sign=(min_dx >= 0.0 or max_dx <= 0.0)
        close_enough=(
            max_dx-min_dx <= self.visual_dx_consistency_px
        )

        if same_sign and close_enough:
            self.visual_consistent_dx=(
                sum(self.visual_dx_history)
                / len(self.visual_dx_history)
            )
            self.visual_valid_frames=self.visual_min_valid_frames
            self.vision_last_valid_time=now
            if not self.visual_guidance_active:
                self.visual_guidance_active=True
                self.visual_guidance_activated_at=now
                rospy.logwarn(
                    "Stable visual target acquired (%d frames); "
                    "switching from mission waypoint to visual virtual "
                    "waypoint",
                    self.visual_min_valid_frames
                )
                self.send_qgc_status(
                    "VISUAL TARGET STABLE - VIRTUAL WAYPOINT ACTIVE",
                    mavutil.mavlink.MAV_SEVERITY_NOTICE
                )
        else:
            # Reject this dx window, but retain a still-fresh previously
            # confirmed target.  It will expire naturally if no stable window
            # is accepted before visual_target_timeout.
            rospy.logwarn_throttle(
                1,
                "Reject dx window %s: same_sign=%s spread=%.1fpx",
                [round(value, 1) for value in self.visual_dx_history],
                same_sign,
                max_dx-min_dx
            )







    #################################################
    # 两点距离
    #################################################

    def distance_to_wp(self,wp):


        if wp is None:

            return 99999



        R=6371000



        lat1=math.radians(

            self.lat

        )


        lat2=math.radians(

            wp["lat"]

        )


        dlat=lat2-lat1



        dlon=math.radians(

            wp["lon"]-self.lon

        )




        a=(

            math.sin(dlat/2)**2

            +

            math.cos(lat1)

            *

            math.cos(lat2)

            *

            math.sin(dlon/2)**2

        )



        c=2*math.atan2(

            math.sqrt(a),

            math.sqrt(1-a)

        )



        return R*c

    def gps_to_local_ne(self, lat, lon, ref_lat, ref_lon):
        """Small-area GPS conversion to north/east metres."""
        earth_radius=6371000.0
        north=earth_radius*math.radians(lat-ref_lat)
        east=(
            earth_radius
            * math.cos(math.radians(ref_lat))
            * math.radians(lon-ref_lon)
        )
        return north,east

    def local_ne_to_gps(self, north, east, ref_lat, ref_lon):
        """Small-area north/east metres to GPS."""
        earth_radius=6371000.0
        cos_lat=max(abs(math.cos(math.radians(ref_lat))), 1e-6)
        lat=ref_lat+math.degrees(north/earth_radius)
        lon=ref_lon+math.degrees(east/(earth_radius*cos_lat))
        return lat,lon

    def clear_navigation_line_anchor(self):
        self.navigation_line_anchor_override=None
        self.navigation_line_anchor_target_seq=None

    def set_navigation_line_anchor_from_current_position(self, target_wp):
        """Anchor a non-sequential leg at the aircraft's current position."""
        if (
            target_wp is None
            or not math.isfinite(self.lat)
            or not math.isfinite(self.lon)
            or self.lat == 0.0
            or self.lon == 0.0
        ):
            self.clear_navigation_line_anchor()
            return False
        self.navigation_line_anchor_override={
            "index":-1000,
            "lat":float(self.lat),
            "lon":float(self.lon),
        }
        self.navigation_line_anchor_target_seq=int(target_wp["index"])
        rospy.logwarn(
            "Navigation line re-anchored at aircraft position for seq=%d",
            target_wp["index"]
        )
        return True

    def navigation_line_start(self, target_wp):
        """Return the start point for the active ordinary-navigation leg."""
        if (
            self.navigation_line_anchor_override is not None
            and self.navigation_line_anchor_target_seq
            == int(target_wp["index"])
        ):
            return self.navigation_line_anchor_override
        if (
            self.current_wp <= 0
            or self.current_wp >= len(self.mission_wp)
            or self.mission_wp[self.current_wp] is not target_wp
        ):
            return None
        return self.mission_wp[self.current_wp-1]

    def get_navigation_line_geometry(self, target_wp):
        """Project the aircraft onto previous-waypoint -> current-waypoint."""
        if (
            not self.navigation_line_tracking_enabled
            or target_wp is None
            or not math.isfinite(self.lat)
            or not math.isfinite(self.lon)
            or self.lat == 0.0
            or self.lon == 0.0
        ):
            return None
        start=self.navigation_line_start(target_wp)
        if start is None:
            return None
        end_n,end_e=self.gps_to_local_ne(
            target_wp["lat"], target_wp["lon"],
            start["lat"], start["lon"]
        )
        aircraft_n,aircraft_e=self.gps_to_local_ne(
            self.lat, self.lon, start["lat"], start["lon"]
        )
        route_length=math.hypot(end_n,end_e)
        if route_length < self.navigation_line_min_length:
            return None
        unit_n=end_n/route_length
        unit_e=end_e/route_length
        along_track=aircraft_n*unit_n+aircraft_e*unit_e
        cross_track=aircraft_n*(-unit_e)+aircraft_e*unit_n
        return {
            "start":start,
            "unit_n":unit_n,
            "unit_e":unit_e,
            "route_length":route_length,
            "along_track":along_track,
            "cross_track":cross_track,
        }

    def send_navigation_line_target(self, target_wp):
        """Send a moving carrot point on the active mission line."""
        geometry=self.get_navigation_line_geometry(target_wp)
        if geometry is None:
            return self.send_position_target(target_wp)

        route_length=geometry["route_length"]
        along_track=geometry["along_track"]
        cross_track=geometry["cross_track"]
        projected_along=max(0.0,min(route_length,along_track))
        tangent=max(
            math.tan(self.navigation_line_max_intercept_angle),
            1.0e-3
        )
        intercept_forward=abs(cross_track)/tangent
        forward_distance=max(
            self.navigation_line_lookahead,
            intercept_forward
        )
        target_along=min(
            route_length,
            projected_along+forward_distance
        )
        target_n=geometry["unit_n"]*target_along
        target_e=geometry["unit_e"]*target_along
        start=geometry["start"]
        target_lat,target_lon=self.local_ne_to_gps(
            target_n,target_e,start["lat"],start["lon"]
        )
        rospy.loginfo_throttle(
            1.0,
            "NAV LINE seq=%d from=%d length=%.1fm along=%.1fm "
            "cross=%.1fm carrot=%.1fm",
            target_wp["index"],
            int(start.get("index",-1)),
            route_length,
            along_track,
            cross_track,
            target_along
        )
        return self.send_position_target(
            target_wp,
            lat=target_lat,
            lon=target_lon
        )

    def passed_navigation_target(self, target_wp, altitude_error):
        """Accept a waypoint after crossing its end plane near the line."""
        geometry=self.get_navigation_line_geometry(target_wp)
        return bool(
            geometry is not None
            and geometry["along_track"] >= geometry["route_length"]
            and abs(geometry["cross_track"])
            <= self.navigation_line_pass_cross_track
            and altitude_error is not None
            and altitude_error <= self.arrive_alt_tolerance
        )

    def vision_route_for_target_seq(self, mission_seq):
        """Return the survey leg used while flying toward mission_seq."""
        for route in self.visual_routes:
            # The start waypoint is reached under ordinary mission guidance.
            # Vision is active on the following leg through the stop waypoint.
            if route["start_seq"] < mission_seq <= route["stop_seq"]:
                return route
        return None

    def get_visual_route_geometry(self):
        """Return aircraft projection geometry on the active survey line."""
        if (
            self.visual_route_start is None
            or self.visual_route_end is None
            or self.lat == 0.0
            or self.lon == 0.0
        ):
            return None

        start=self.visual_route_start
        end=self.visual_route_end
        end_n,end_e=self.gps_to_local_ne(
            end["lat"],
            end["lon"],
            start["lat"],
            start["lon"]
        )
        aircraft_n,aircraft_e=self.gps_to_local_ne(
            self.lat,
            self.lon,
            start["lat"],
            start["lon"]
        )
        route_length=math.hypot(end_n,end_e)
        if route_length < 1.0:
            return None

        unit_n=end_n/route_length
        unit_e=end_e/route_length
        along_track=aircraft_n*unit_n+aircraft_e*unit_e
        cross_track=aircraft_n*(-unit_e)+aircraft_e*unit_n
        return {
            "aircraft_n":aircraft_n,
            "aircraft_e":aircraft_e,
            "unit_n":unit_n,
            "unit_e":unit_e,
            "route_length":route_length,
            "along_track":along_track,
            "cross_track":cross_track
        }

    def passed_visual_stop(self):
        geometry=self.get_visual_route_geometry()
        altitude_error=(
            self.waypoint_altitude_error(self.visual_route_end)
            if self.visual_route_end is not None
            else None
        )
        passed=(
            geometry is not None
            and geometry["along_track"] >= geometry["route_length"]
            and altitude_error is not None
            and altitude_error <= self.arrive_alt_tolerance
        )
        if (
            passed
            and abs(geometry["cross_track"])
            > self.visual_stop_cross_track
        ):
            # Cross-track error describes route quality, but must not trap a
            # fixed-wing aircraft forever on the route extension.
            rospy.logwarn(
                "Visual end plane passed with cross-track error %.1fm "
                "(limit %.1fm); continuing to the next mission waypoint",
                geometry["cross_track"],
                self.visual_stop_cross_track
            )
        return passed

    def deactivate_visual_guidance(self, reason=""):
        """Release the visual latch only after a sustained target loss."""
        was_active=self.visual_guidance_active
        self.visual_guidance_active=False
        self.visual_guidance_activated_at=0.0
        if was_active:
            self.yaw_pid.reset()
            self.visual_course_offset=0.0
            self.visual_lateral_offset=0.0
            self.visual_last_control_time=None
            rospy.logwarn(
                "Visual virtual waypoint released: %s; resuming mission "
                "waypoint",
                reason or "target no longer valid"
            )
            self.send_qgc_status(
                "VISUAL TARGET LOST - RESUME MISSION WAYPOINT",
                mavutil.mavlink.MAV_SEVERITY_WARNING
            )

    def visual_target_is_fresh(self):
        """Return the debounced visual-guidance latch state."""
        if not self.vision_enable or not self.visual_guidance_active:
            return False
        if (
            self.vision_last_valid_time > 0.0
            and time.monotonic()-self.vision_last_valid_time
            <= self.visual_target_timeout
        ):
            return True
        self.deactivate_visual_guidance(
            "no stable detection for %.1fs" % self.visual_target_timeout
        )
        return False







    #################################################
    # 航点更新
    #################################################


    def run_navigation(self):
        """Fly OFFBOARD until PX4 must execute approach-to-LAND itself."""
        wp=self.get_current_target()
        if wp is None:
            self.enter_failsafe("current mission waypoint is invalid")
            return

        if (
            self.landing_sequence_start is not None
            and wp["index"] == self.landing_sequence_start["index"]
        ):
            self.set_vision_enabled(False)
            self.state="AUTO_LAND_SWITCH"
            self.state_entered=time.monotonic()
            self.touchdown_since=None
            self.touchdown_shutdown_started=False
            self.touchdown_confirmed=False
            self.touchdown_disarm_force=False
            self.disarm_started_at=None
            self.last_disarm_request=0.0
            self.landing_fallback_warning_sent=False
            self.auto_landing_start_seq=wp["index"]
            rospy.logwarn(
                "Handing approach seq=%d and final LAND seq=%d to PX4; "
                "switching from OFFBOARD to AUTO.MISSION before the "
                "approach waypoint",
                wp["index"],
                self.landing_target["index"]
            )
            self.set_mission_current(wp["index"])
            self.request_mode("MISSION")
            return

        active_visual_route=self.vision_route_for_target_seq(wp["index"])
        if active_visual_route is not None:
            if self.active_visual_route is not active_visual_route:
                self.active_visual_route=active_visual_route
                self.visual_route_start=active_visual_route["start"]
                self.visual_route_end=active_visual_route["end"]
                rospy.logwarn(
                    "Entering vision route %d/%d: mission seq %d -> %d",
                    active_visual_route["route_index"]+1,
                    len(self.visual_routes),
                    active_visual_route["start_seq"],
                    active_visual_route["stop_seq"]
                )
        else:
            self.active_visual_route=None
        enable_vision=active_visual_route is not None
        self.set_vision_enabled(enable_vision)

        visual_active=self.visual_target_is_fresh()
        if self.vision_enable and visual_active:
            # A stable, latched target is required before replacing the real
            # mission waypoint with a laterally corrected virtual waypoint.
            self.send_visual_control()
        else:
            # Before target acquisition, and after a confirmed sustained
            # loss, follow the previous->current mission line with a moving
            # look-ahead target instead of chasing the endpoint directly.
            self.send_navigation_line_target(wp)

        distance=self.distance_to_wp(wp)
        altitude_error=self.waypoint_altitude_error(wp)
        rospy.loginfo_throttle(
            1,
            "NAV seq=%d distance=%.1fm alt_error=%s "
            "vision_window=%s visual_active=%s",
            wp["index"],
            distance,
            (
                "%.1fm" % altitude_error
                if altitude_error is not None
                else "NO_DATA"
            ),
            self.vision_enable,
            visual_active
        )
        reached=(
            distance <= self.arrive_radius
            and altitude_error is not None
            and altitude_error <= self.arrive_alt_tolerance
        )
        reached=(
            reached
            or self.passed_navigation_target(wp, altitude_error)
        )
        if (
            self.vision_enable
            and active_visual_route is not None
            and wp["index"] == active_visual_route["stop_seq"]
        ):
            reached=reached or self.passed_visual_stop()

        if reached:
            if (
                self.vision_enable
                and active_visual_route is not None
                and wp["index"] == active_visual_route["stop_seq"]
            ):
                pass_number=active_visual_route["route_index"]+1
                final_pass=(pass_number == len(self.visual_routes))
                # Accumulate class/GPS records across every route and survey
                # cycle.  At the end of every non-final configured cycle,
                # return to the navigation item immediately before the first
                # visual start regardless of the current class count.  At the
                # end of the last cycle, partial/zero-target rules apply.
                if final_pass:
                    valid_targets=self.filtered_survey_targets()
                    if self.restart_survey_cycle_if_needed(valid_targets):
                        return
                    allow_partial=(
                        self.survey_retry_enabled
                        and self.survey_cycle >= self.survey_max_cycles
                    )
                    if self.attack_enabled:
                        self.attack_pending_after_survey=True
                        self.attack_pending_allow_partial=allow_partial
                        rospy.logwarn(
                            "Survey complete; deferring generated attack "
                            "until mission seq %d is reached",
                            self.attack_start_after_wp_seq
                        )
                        self.send_qgc_status(
                            "ATTACK PENDING AFTER WP%d"
                            % self.attack_start_after_wp_seq,
                            mavutil.mavlink.MAV_SEVERITY_NOTICE
                        )
                self.set_vision_enabled(False)
                if final_pass:
                    self.send_qgc_status(
                        "ALL VISUAL ROUTES COMPLETE, RESUMING MISSION",
                        mavutil.mavlink.MAV_SEVERITY_NOTICE
                    )
                else:
                    self.send_qgc_status(
                        "VISUAL ROUTE %d/%d COMPLETE, CONTINUING TURN"
                        % (pass_number, len(self.visual_routes)),
                        mavutil.mavlink.MAV_SEVERITY_NOTICE
                    )
            if (
                self.attack_pending_after_survey
                and wp["index"] == self.attack_start_after_wp_seq
            ):
                allow_partial=self.attack_pending_allow_partial
                self.attack_pending_after_survey=False
                self.attack_pending_allow_partial=False
                rospy.logwarn(
                    "Mission seq %d reached; preparing generated attack "
                    "route now",
                    wp["index"]
                )
                self.send_qgc_status(
                    "WP%d REACHED - STARTING ATTACK" % wp["index"],
                    mavutil.mavlink.MAV_SEVERITY_WARNING
                )
                if self.prepare_attack_route(
                    allow_partial=allow_partial
                ):
                    return
                rospy.logwarn(
                    "Generated attack was not started after seq %d; "
                    "continuing the downloaded mission",
                    wp["index"]
                )
            rospy.loginfo("Reached mission waypoint seq=%d", wp["index"])
            self.send_qgc_status(
                "WAYPOINT %d REACHED" % wp["index"]
            )
            self.clear_navigation_line_anchor()
            self.current_wp+=1
            if self.current_wp >= len(self.mission_wp):
                self.enter_failsafe(
                    "mission ended without an executable LAND item"
                )






    def vision_course_control(self):
        """Convert fresh horizontal image error to course correction."""
        fresh_target=self.visual_target_is_fresh()
        if not fresh_target:
            self.yaw_pid.reset()
            self.visual_course_offset=0.0
            return 0.0

        if not self.vision_target_notified:
            self.vision_target_notified=True
            self.send_qgc_status(
                "VISION CORRECTION ACTIVE",
                mavutil.mavlink.MAV_SEVERITY_NOTICE
            )

        confirmed_class=self.qgc_class_candidate
        if (
            confirmed_class is not None
            and self.qgc_class_candidate_frames
            >= self.visual_min_valid_frames
            and confirmed_class not in self.qgc_notified_target_classes
        ):
            self.qgc_notified_target_classes.add(confirmed_class)
            rospy.logwarn(
                "Vision target class confirmed: class=%d confidence=%.3f",
                confirmed_class,
                float(self.confidence)
            )
            self.send_qgc_status(
                "TARGET CLASS %d DETECTED" % confirmed_class,
                mavutil.mavlink.MAV_SEVERITY_NOTICE
            )

        error=float(self.visual_consistent_dx)
        if abs(error) <= self.visual_deadband_px:
            error=0.0
        else:
            error=math.copysign(
                abs(error)-self.visual_deadband_px,
                error
            )

        error*=self.visual_sign
        offset=self.yaw_pid.update(error)
        offset=max(
            min(offset, self.visual_max_course),
            -self.visual_max_course
        )
        self.visual_course_offset=offset
        return offset

    def update_visual_lateral_offset(self, desired_offset):
        """Slew-limit lateral movement so target loss cannot cause a jump."""
        now=time.monotonic()
        if self.visual_last_control_time is None:
            dt=0.05
        else:
            dt=max(min(now-self.visual_last_control_time, 0.2), 0.0)
        self.visual_last_control_time=now

        max_change=self.visual_lateral_slew*dt
        delta=desired_offset-self.visual_lateral_offset
        delta=max(min(delta, max_change), -max_change)
        self.visual_lateral_offset+=delta
        return self.visual_lateral_offset

    def send_visual_control(self):
        """Track the active survey leg with a shifted virtual point."""
        geometry=self.get_visual_route_geometry()
        if geometry is None:
            rospy.logerr_throttle(
                2,
                "Vision route geometry unavailable; use real waypoint"
            )
            wp=self.get_current_target()
            if wp is not None:
                self.send_navigation_line_target(wp)
            return

        route_length=geometry["route_length"]
        along_track=geometry["along_track"]
        unit_n=geometry["unit_n"]
        unit_e=geometry["unit_e"]

        # Vision may move the target laterally, but never extends it beyond
        # the real visual-route endpoint.  Its stop waypoint remains the hard
        # limit and the next mission waypoint takes over after that end plane.
        clamped_track=max(along_track, 0.0)
        command_track=min(
            clamped_track+self.visual_lookahead,
            route_length
        )

        forward_distance=max(command_track-along_track, 0.0)
        if forward_distance <= 0.0:
            wp=self.get_current_target()
            if wp is not None:
                self.send_navigation_line_target(wp)
            return

        course_offset=self.vision_course_control()
        desired_lateral=(
            forward_distance
            * math.tan(course_offset)
        )
        desired_lateral=max(
            min(desired_lateral, self.visual_max_lateral),
            -self.visual_max_lateral
        )
        lateral_offset=self.update_visual_lateral_offset(
            desired_lateral
        )

        # In north/east coordinates, right of the route is (-east, north).
        right_n=-unit_e
        right_e=unit_n
        target_n=(
            command_track*unit_n
            + lateral_offset*right_n
        )
        target_e=(
            command_track*unit_e
            + lateral_offset*right_e
        )
        target_lat,target_lon=self.local_ne_to_gps(
            target_n,
            target_e,
            self.visual_route_start["lat"],
            self.visual_route_start["lon"]
        )
        altitude_fraction=max(
            0.0,
            min(command_track/route_length, 1.0)
        )
        target_alt=(
            self.visual_route_start["alt"]
            + altitude_fraction
            * (
                self.visual_route_end["alt"]
                - self.visual_route_start["alt"]
            )
        )

        self.send_position_target(
            self.visual_route_end,
            lat=target_lat,
            lon=target_lon,
            alt=target_alt
        )

        rospy.loginfo_throttle(
            1,
            "VISION raw_dx=%.1f filtered_dx=%.1f "
            "course=%.2fdeg lateral=%.1fm "
            "ahead=%.1fm",
            self.dx,
            self.visual_consistent_dx,
            math.degrees(course_offset),
            lateral_offset,
            forward_distance
        )

    def get_attack_route_geometry(self):
        if self.attack_entry is None or self.attack_exit is None:
            return None
        end_n,end_e=self.gps_to_local_ne(
            self.attack_exit["lat"],
            self.attack_exit["lon"],
            self.attack_entry["lat"],
            self.attack_entry["lon"]
        )
        route_length=math.hypot(end_n,end_e)
        if route_length < 1.0:
            return None
        unit_n=end_n/route_length
        unit_e=end_e/route_length
        aircraft_n,aircraft_e=self.gps_to_local_ne(
            self.lat,
            self.lon,
            self.attack_entry["lat"],
            self.attack_entry["lon"]
        )
        return {
            "route_length":route_length,
            "unit_n":unit_n,
            "unit_e":unit_e,
            "along_track":aircraft_n*unit_n+aircraft_e*unit_e,
            "cross_track":aircraft_n*(-unit_e)+aircraft_e*unit_n
        }

    def send_attack_run_control(self):
        """Fly through the selected target toward the exit, with dx overlay."""
        geometry=self.get_attack_route_geometry()
        if geometry is None or self.attack_exit is None:
            self.enter_failsafe("attack route geometry became unavailable")
            return
        visual_active=self.visual_target_is_fresh()
        if not visual_active:
            self.send_position_target(self.attack_exit)
            return
        along=geometry["along_track"]
        route_length=geometry["route_length"]
        command_track=min(
            max(along, 0.0)+self.visual_lookahead,
            route_length
        )
        ahead=max(command_track-along, 0.0)
        if ahead <= 0.0:
            self.send_position_target(self.attack_exit)
            return
        course_offset=self.vision_course_control()
        desired_lateral=max(
            min(
                ahead*math.tan(course_offset),
                self.visual_max_lateral
            ),
            -self.visual_max_lateral
        )
        lateral=self.update_visual_lateral_offset(desired_lateral)
        unit_n=geometry["unit_n"]
        unit_e=geometry["unit_e"]
        target_n=command_track*unit_n+lateral*(-unit_e)
        target_e=command_track*unit_e+lateral*unit_n
        target_lat,target_lon=self.local_ne_to_gps(
            target_n,
            target_e,
            self.attack_entry["lat"],
            self.attack_entry["lon"]
        )
        self.send_position_target(
            self.attack_exit,
            lat=target_lat,
            lon=target_lon,
            alt=self.attack_exit["alt"]
        )
        attack_target_label=(
            "CENTER"
            if self.selected_target_class is not None
            and self.selected_target_class < 0
            else str(self.selected_target_class)
        )
        rospy.loginfo_throttle(
            1,
            "ATTACK_RUN target=%s dx=%.1f course=%.2fdeg lateral=%.1fm "
            "along=%.1f/%.1fm payload=%s",
            attack_target_label,
            self.visual_consistent_dx,
            math.degrees(course_offset),
            lateral,
            along,
            route_length,
            self.payload_released
        )

    def current_ballistic_cross_track_limit(self):
        """Return the release cross-track limit for the active attack pass."""
        if self.attack_pass_index >= 2:
            return self.ballistic_retry_max_cross_track
        return self.ballistic_max_cross_track

    def update_ballistic_release(self):
        """Release from live GPS; pass one also gates predicted impact."""
        if (
            not self.ballistic_drop_enabled
            or self.payload_released
            or self.ballistic_release_requested
            or self.selected_target is None
        ):
            return
        if not self.telemetry_is_fresh(self.gps_last_update):
            rospy.logwarn_throttle(1.0,"Ballistic release waiting for fresh GPS")
            return
        if not self.telemetry_is_fresh(self.relative_alt_last_update):
            rospy.logwarn_throttle(
                1.0,"Ballistic release waiting for fresh relative altitude"
            )
            return
        if not self.telemetry_is_fresh(self.velocity_last_update):
            rospy.logwarn_throttle(
                1.0,"Ballistic release waiting for fresh groundspeed"
            )
            return

        height=self.relative_alt-self.target_ground_relative_alt
        speed=self.groundspeed
        if height < self.ballistic_min_height:
            rospy.logwarn_throttle(
                1.0,
                "Ballistic release inhibited: height %.1fm < %.1fm",
                height,
                self.ballistic_min_height
            )
            return
        if speed < self.ballistic_min_groundspeed:
            rospy.logwarn_throttle(
                1.0,
                "Ballistic release inhibited: groundspeed %.1fm/s < %.1fm/s",
                speed,
                self.ballistic_min_groundspeed
            )
            return

        solution=self.ballistic_distance(
            height,
            speed,
            self.ballistic_gravity,
            self.ballistic_release_delay,
            self.ballistic_distance_scale
        )
        geometry=self.get_attack_route_geometry()
        if solution is None or geometry is None:
            rospy.logwarn_throttle(
                1.0,"Ballistic release solution is unavailable"
            )
            return

        first_pass_impact_gate=(self.attack_pass_index == 1)
        impact_error=None
        impact_gate_ok=True
        if first_pass_impact_gate:
            if not self.telemetry_is_fresh(
                self.ground_velocity_vector_last_update
            ):
                rospy.logwarn_throttle(
                    1.0,
                    "First-pass release waiting for fresh GPS velocity vector"
                )
                return
            travel_time=(
                solution["fall_time"]+self.ballistic_release_delay
            )*self.ballistic_distance_scale
            impact_n=self.ground_velocity_north*travel_time
            impact_e=self.ground_velocity_east*travel_time
            impact_lat,impact_lon=self.local_ne_to_gps(
                impact_n,
                impact_e,
                self.lat,
                self.lon
            )
            impact_error=self.gps_distance_between(
                impact_lat,
                impact_lon,
                self.selected_target["lat"],
                self.selected_target["lon"]
            )
            if not math.isfinite(impact_error):
                rospy.logwarn_throttle(
                    1.0,"First-pass predicted impact is unavailable"
                )
                return
            impact_gate_ok=(
                impact_error
                <= self.ballistic_first_pass_max_impact_error
            )

        target_distance=self.gps_distance_between(
            self.lat,
            self.lon,
            self.selected_target["lat"],
            self.selected_target["lon"]
        )
        target_remaining=(
            self.attack_effective_entry_distance-geometry["along_track"]
        )
        cross_track=abs(geometry["cross_track"])
        cross_track_limit=self.current_ballistic_cross_track_limit()
        # Add the configured lead to the live ballistic distance.  With the
        # default 3 m value the release gate opens about 3 m earlier.
        release_distance=(
            solution["release_distance"]+self.ballistic_release_lead
        )
        impact_gate_text=(
            "%.1f/%.1fm" % (
                impact_error,
                self.ballistic_first_pass_max_impact_error
            )
            if first_pass_impact_gate
            else "BYPASS"
        )
        rospy.loginfo_throttle(
            0.5,
            "BALLISTIC pass=%d/%d target=%.1fm along_remaining=%.1fm "
            "release=%.1fm height=%.1fm speed=%.1fm/s fall=%.2fs "
            "cross=%.1f/%.1fm predicted_impact=%s",
            self.attack_pass_index,
            self.attack_max_passes,
            target_distance,
            target_remaining,
            release_distance,
            height,
            speed,
            solution["fall_time"],
            cross_track,
            cross_track_limit,
            impact_gate_text
        )
        ready=(
            target_remaining > 0.0
            and target_remaining <= release_distance
            and cross_track <= cross_track_limit
            and impact_gate_ok
        )
        if not ready:
            return
        if self.queue_payload_release_request(
            "ballistic GPS/height/groundspeed solution"
        ):
            self.ballistic_release_requested=True
            rospy.logwarn(
                "BALLISTIC RELEASE TRIGGERED: pass=%d/%d target=%.1fm "
                "along_remaining=%.1fm release=%.1fm height=%.1fm "
                "speed=%.1fm/s cross=%.1f/%.1fm predicted_impact=%s",
                self.attack_pass_index,
                self.attack_max_passes,
                target_distance,
                target_remaining,
                release_distance,
                height,
                speed,
                cross_track,
                cross_track_limit,
                impact_gate_text
            )
            self.send_qgc_status(
                "BALLISTIC RELEASE %.1fM" % release_distance,
                mavutil.mavlink.MAV_SEVERITY_WARNING
            )

    def run_attack_entry(self):
        if self.attack_entry is None or self.selected_target is None:
            self.enter_failsafe("attack entry state has no locked route")
            return
        self.set_attack_drop_enabled(False)
        self.set_vision_enabled(True)
        self.send_position_target(self.attack_entry)
        distance=self.distance_to_wp(self.attack_entry)
        altitude_error=self.waypoint_altitude_error(self.attack_entry)
        desired_heading=math.atan2(self.attack_unit_e, self.attack_unit_n)
        heading_error=abs(self.wrap_pi(desired_heading-self.yaw))
        target_n,target_e=self.gps_to_local_ne(
            self.selected_target["lat"],
            self.selected_target["lon"],
            self.lat,
            self.lon
        )
        target_ahead=(
            target_n*self.attack_unit_n
            + target_e*self.attack_unit_e
        )
        rospy.loginfo_throttle(
            1,
            "ATTACK_ENTRY distance=%.1fm alt_error=%s heading_error=%.1fdeg "
            "target_ahead=%.1fm",
            distance,
            (
                "%.1fm" % altitude_error
                if altitude_error is not None else "NO_DATA"
            ),
            math.degrees(heading_error),
            target_ahead
        )
        ready=(
            distance <= self.attack_entry_radius
            and altitude_error is not None
            and altitude_error <= self.arrive_alt_tolerance
            and self.telemetry_is_fresh(self.attitude_last_update)
            and heading_error <= self.attack_heading_tolerance
            and target_ahead > 0.0
        )
        if ready:
            self.state="ATTACK_RUN"
            self.state_entered=time.monotonic()
            self.set_vision_enabled(False)
            self.set_vision_enabled(True)
            self.set_attack_drop_enabled(True)
            attack_target_label=(
                "CENTER"
                if self.selected_target_class is not None
                and self.selected_target_class < 0
                else "%02d" % self.selected_target_class
            )
            rospy.logwarn(
                "Attack entry aligned; starting pass %d/%d through %s",
                self.attack_pass_index,
                self.attack_max_passes,
                attack_target_label
            )
            self.send_qgc_status(
                "ATTACK PASS %d/%d - %s"
                % (
                    self.attack_pass_index,
                    self.attack_max_passes,
                    attack_target_label
                ),
                mavutil.mavlink.MAV_SEVERITY_WARNING
            )

    def start_attack_exit(self, reason):
        self.set_attack_drop_enabled(False)
        self.reject_payload_request(reason)
        self.set_vision_enabled(False)
        self.state="ATTACK_EXIT"
        self.state_entered=time.monotonic()
        rospy.logwarn("Attack exit started: %s", reason)
        self.send_qgc_status(
            "ATTACK EXIT - %s" % reason[:35],
            (
                mavutil.mavlink.MAV_SEVERITY_NOTICE
                if self.payload_released
                else mavutil.mavlink.MAV_SEVERITY_WARNING
            )
        )

    def start_attack_retry(self):
        """Return to the same entry point for one more unreleased pass."""
        if (
            self.payload_released
            or self.ballistic_release_requested
            or self.attack_pass_index >= self.attack_max_passes
        ):
            return False
        self.attack_pass_index+=1
        self.ballistic_release_requested=False
        self.set_attack_drop_enabled(False)
        self.reject_payload_request("preparing attack retry")
        self.set_vision_enabled(False)
        self.state="ATTACK_ENTRY"
        self.state_entered=time.monotonic()
        rospy.logwarn(
            "Attack pass %d produced no release decision; returning to the "
            "same entry point for pass %d/%d with max cross-track %.1fm",
            self.attack_pass_index-1,
            self.attack_pass_index,
            self.attack_max_passes,
            self.current_ballistic_cross_track_limit()
        )
        self.send_qgc_status(
            "NO DROP - RETRY PASS %d/%d"
            % (self.attack_pass_index, self.attack_max_passes),
            mavutil.mavlink.MAV_SEVERITY_WARNING
        )
        return True

    def run_attack_run(self):
        if self.payload_released:
            self.start_attack_exit("payload release confirmed")
            return
        self.set_vision_enabled(True)
        self.set_attack_drop_enabled(True)
        self.send_attack_run_control()
        if self.state == "FAILSAFE":
            return
        self.update_ballistic_release()
        geometry=self.get_attack_route_geometry()
        if geometry is None:
            self.enter_failsafe("attack run geometry unavailable")
            return
        target_track=self.attack_effective_entry_distance
        if (
            geometry["along_track"]
            >= target_track+self.attack_abort_pass_distance
        ):
            if self.start_attack_retry():
                return
            self.start_attack_exit(
                "target passed without confirmed payload release"
            )

    def run_attack_exit(self):
        if self.attack_exit is None or self.attack_resume_wp is None:
            self.enter_failsafe("attack exit state has no resume waypoint")
            return
        self.set_attack_drop_enabled(False)
        self.set_vision_enabled(False)
        self.send_position_target(self.attack_exit)
        geometry=self.get_attack_route_geometry()
        distance=self.distance_to_wp(self.attack_exit)
        altitude_error=self.waypoint_altitude_error(self.attack_exit)
        passed=(
            geometry is not None
            and geometry["along_track"] >= geometry["route_length"]
        )
        reached=(
            (distance <= self.attack_exit_radius or passed)
            and altitude_error is not None
            and altitude_error <= self.arrive_alt_tolerance
        )
        rospy.loginfo_throttle(
            1,
            "ATTACK_EXIT distance=%.1fm passed=%s alt_error=%s",
            distance,
            passed,
            (
                "%.1fm" % altitude_error
                if altitude_error is not None else "NO_DATA"
            )
        )
        if reached:
            self.current_wp=self.attack_resume_wp
            self.set_navigation_line_anchor_from_current_position(
                self.get_current_target()
            )
            self.attack_selected_class_pub.publish(Int32(data=-1))
            self.state="NAVIGATE"
            self.state_entered=time.monotonic()
            rospy.logwarn(
                "Attack pass complete; resuming downloaded mission at list "
                "position %d",
                self.current_wp
            )
            self.send_qgc_status(
                "ATTACK COMPLETE - RESUMING MISSION",
                mavutil.mavlink.MAV_SEVERITY_NOTICE
            )

    def set_mission_current(self, seq):
        if self.pilot_override_latched:
            return False
        with self._mav_lock:
            self.master.mav.mission_set_current_send(
                self.target_system,
                self.target_component,
                int(seq)
            )
        self.last_mission_current_request=time.monotonic()
        return True

    def request_mode(self, mode):
        if self.pilot_override_latched:
            return False
        with self._mav_lock:
            self.master.set_mode(mode)
        self.last_mode_request=time.monotonic()
        return True

    def is_mission_mode(self):
        mode=str(self.px4_mode).strip().upper().replace("_", ".")
        return mode in ("MISSION", "AUTO.MISSION")

    def is_offboard_mode(self):
        return str(self.px4_mode).strip().upper() == "OFFBOARD"

    def send_arm_command(self):
        if self.pilot_override_latched:
            return False
        with self._mav_lock:
            self.master.mav.command_long_send(
                self.target_system,
                self.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            )
        self.last_arm_request=time.monotonic()
        return True

    def send_disarm_command(self, force=False):
        if self.pilot_override_latched:
            return False
        with self._mav_lock:
            self.master.mav.command_long_send(
                self.target_system,
                self.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                0.0,
                21196.0 if force else 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0
            )
        self.last_disarm_request=time.monotonic()
        return True

    def send_position_target(self, wp, lat=None, lon=None, alt=None):
        """Send an AMSL target while mission altitudes remain Home-relative."""
        if self.pilot_override_latched:
            return False
        target_lat=wp["lat"] if lat is None else lat
        target_lon=wp["lon"] if lon is None else lon
        if not math.isfinite(self.offboard_home_amsl):
            rospy.logerr_throttle(
                1,
                "Refusing OFFBOARD seq=%d: Home altitude is not locked",
                wp["index"]
            )
            return False
        # Fixed-wing SET_POSITION_TARGET_GLOBAL_INT supports MAV_FRAME_GLOBAL.
        # Keep QGC mission altitudes in their original frame, but normalize the
        # outgoing OFFBOARD setpoint to AMSL using the Home datum locked after
        # takeoff.  This avoids coupling the target height to PX4's local EKF
        # origin, which is not guaranteed to coincide with Home.
        target_alt_amsl=self.waypoint_altitude_amsl(
            wp,
            altitude=alt,
            use_locked_home=True
        )
        if (
            target_alt_amsl is None
            or not math.isfinite(target_alt_amsl)
        ):
            rospy.logerr_throttle(
                1,
                "Refusing OFFBOARD seq=%d: altitude %.1f frame %d cannot "
                "be converted to AMSL using locked Home",
                wp["index"],
                wp["alt"] if alt is None else float(alt),
                wp["frame"]
            )
            return False
        with self._mav_lock:
            self.master.mav.set_position_target_global_int_send(
                int(time.monotonic()*1000) & 0xFFFFFFFF,
                self.target_system,
                self.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
                self.position_type_mask,
                int(target_lat*1e7),
                int(target_lon*1e7),
                float(target_alt_amsl),
                0, 0, 0,
                0, 0, 0,
                0,
                0
            )
        return True

    def run_auto_takeoff(self):
        """Stage Mission-current, AUTO.MISSION, arm and hand launch safely."""
        now=time.monotonic()
        target_seq=self.takeoff_target["index"]

        if self.auto_takeoff_phase == "SET_CURRENT":
            if self.mission_current_seq == target_seq:
                self.auto_takeoff_phase="SET_MODE"
                self.auto_takeoff_phase_entered=now
                rospy.loginfo(
                    "Mission start confirmed at TAKEOFF seq=%d; "
                    "requesting AUTO.MISSION",
                    target_seq
                )
                return
            if now-self.last_mission_current_request >= 1.0:
                rospy.logwarn(
                    "Setting mission start seq=%d (PX4 reports seq=%d)",
                    target_seq,
                    self.mission_current_seq
                )
                self.set_mission_current(target_seq)
            if (
                now-self.auto_takeoff_phase_entered
                >= self.auto_mode_timeout
            ):
                self.enter_failsafe(
                    "PX4 did not confirm TAKEOFF mission seq=%d "
                    "(current seq=%d)"
                    % (target_seq, self.mission_current_seq)
                )
            return

        if self.auto_takeoff_phase == "SET_MODE":
            if self.is_mission_mode():
                if self.mission_current_seq != target_seq:
                    rospy.logwarn(
                        "Mission sequence changed after entering "
                        "AUTO.MISSION; reconfirming TAKEOFF"
                    )
                    self.auto_takeoff_phase="SET_CURRENT"
                    self.auto_takeoff_phase_entered=now
                    self.last_mission_current_request=0.0
                    return
                self.auto_takeoff_phase="ARM"
                self.auto_takeoff_phase_entered=now
                rospy.loginfo(
                    "AUTO.MISSION and TAKEOFF seq confirmed; requesting ARM"
                )
                return
            if now-self.last_mode_request >= 1.0:
                self.request_mode("MISSION")
            if (
                now-self.auto_takeoff_phase_entered
                >= self.auto_mode_timeout
            ):
                self.enter_failsafe(
                    "PX4 did not enter AUTO.MISSION (current mode=%s)"
                    % (self.px4_mode or "UNKNOWN")
                )
            return

        if self.auto_takeoff_phase == "ARM":
            if not self.is_mission_mode():
                self.auto_takeoff_phase="SET_MODE"
                self.auto_takeoff_phase_entered=now
                self.last_mode_request=0.0
                return
            if self.mission_current_seq != target_seq:
                self.auto_takeoff_phase="SET_CURRENT"
                self.auto_takeoff_phase_entered=now
                self.last_mission_current_request=0.0
                return
            if self.px4_armed:
                if not self.payload_safe_initialized:
                    self.begin_payload_safe_initialization()
                    return
                self.auto_takeoff_phase="WAIT_LAUNCH"
                self.auto_takeoff_phase_entered=now
                rospy.logwarn(
                    "Armed at TAKEOFF seq=%d. Apply the Gazebo hand-launch "
                    "impulse now and wait for PX4 launch detection",
                    target_seq
                )
                return
            if now-self.last_arm_request >= 1.0:
                self.send_arm_command()
            if (
                now-self.auto_takeoff_phase_entered
                >= self.auto_mode_timeout
            ):
                self.enter_failsafe(
                    "arming timed out; resolve PX4 preflight/RC/safety "
                    "health failures"
                )
            return

        if self.auto_takeoff_phase == "WAIT_LAUNCH":
            if not self.px4_armed:
                self.payload_safe_initialized=False
                rospy.logwarn(
                    "PX4 disarmed while waiting for hand launch; "
                    "requesting ARM again"
                )
                self.auto_takeoff_phase="ARM"
                self.auto_takeoff_phase_entered=now
                self.last_arm_request=0.0
                return
            if not self.is_mission_mode():
                self.enter_failsafe(
                    "PX4 left AUTO.MISSION while waiting for hand launch "
                    "(mode=%s)" % (self.px4_mode or "UNKNOWN")
                )
                return
            if (
                self.mission_current_seq != target_seq
                and self.relative_alt < 2.0
            ):
                self.enter_failsafe(
                    "mission left TAKEOFF before launch "
                    "(expected=%d current=%d)"
                    % (target_seq, self.mission_current_seq)
                )
                return

        altitude_error=self.waypoint_altitude_error(self.takeoff_target)
        in_air=(
            (
                self.telemetry_is_fresh(
                    self.extended_state_last_update
                )
                and self.landed_state
                == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
            )
            or self.relative_alt > 2.0
        )
        rospy.loginfo_throttle(
            1,
            "AUTO_TAKEOFF rel_alt=%.1fm alt_error=%s phase=%s "
            "mode=%s mission_seq=%d armed=%s",
            self.relative_alt,
            (
                "%.1fm" % altitude_error
                if altitude_error is not None
                else "NO_DATA"
            ),
            self.auto_takeoff_phase,
            self.px4_mode or "UNKNOWN",
            self.mission_current_seq,
            self.px4_armed
        )
        if (
            in_air
            and self.takeoff_altitude_reached(self.takeoff_target)
        ):
            if not self.validate_altitude_plan(lock_offboard_home=True):
                self.enter_failsafe(
                    "mission altitude frames became unsafe after PX4 Home "
                    "was established"
                )
                return
            rospy.logwarn(
                "OFFBOARD altitude datum locked after takeoff: "
                "Home AMSL=%.1fm; relative mission altitudes will be "
                "converted to outgoing MAV_FRAME_GLOBAL_INT AMSL setpoints",
                self.offboard_home_amsl
            )
            self.current_wp=min(
                self.current_wp+1,
                len(self.mission_wp)-1
            )
            self.clear_navigation_line_anchor()
            next_wp=self.get_current_target()
            if (
                next_wp is None
                or next_wp["command"]
                == mavutil.mavlink.MAV_CMD_NAV_LAND
            ):
                self.enter_failsafe(
                    "no normal navigation waypoint follows TAKEOFF"
                )
                return
            self.state="OFFBOARD_PRESTREAM"
            self.state_entered=now
            rospy.logwarn(
                "PX4 automatic takeoff complete; prestreaming seq=%d for "
                "%.1fs before switching to OFFBOARD",
                next_wp["index"],
                self.prestream_seconds
            )
            self.send_qgc_status(
                "TAKEOFF COMPLETE, PRESTREAM WP %d" % next_wp["index"],
                mavutil.mavlink.MAV_SEVERITY_NOTICE
            )

    def run_offboard_prestream(self):
        wp=self.get_current_target()
        if wp is None:
            self.enter_failsafe(
                "no valid waypoint for OFFBOARD prestream"
            )
            return
        self.send_navigation_line_target(wp)
        elapsed=time.monotonic()-self.state_entered
        rospy.loginfo_throttle(
            1,
            "OFFBOARD prestream seq=%d elapsed=%.1fs mode=%s",
            wp["index"],
            elapsed,
            self.px4_mode or "UNKNOWN"
        )
        if elapsed >= self.prestream_seconds:
            rospy.logwarn(
                "Takeoff is stable; requesting OFFBOARD mode"
            )
            self.request_mode("OFFBOARD")
            self.state="OFFBOARD_SWITCH"
            self.state_entered=time.monotonic()

    def run_offboard_switch(self):
        wp=self.get_current_target()
        if wp is None:
            self.enter_failsafe(
                "waypoint became invalid while switching OFFBOARD"
            )
            return
        self.send_navigation_line_target(wp)
        if self.is_offboard_mode():
            self.state="NAVIGATE"
            self.state_entered=time.monotonic()
            self.offboard_lost_since=None
            rospy.logwarn(
                "PX4 entered OFFBOARD; executing mission seq=%d",
                wp["index"]
            )
            self.send_qgc_status(
                "OFFBOARD ACTIVE, WP %d" % wp["index"],
                mavutil.mavlink.MAV_SEVERITY_NOTICE
            )
            return
        elapsed=time.monotonic()-self.state_entered
        if elapsed >= self.offboard_switch_timeout:
            self.enter_failsafe(
                "OFFBOARD switch timed out (mode=%s)"
                % (self.px4_mode or "UNKNOWN")
            )
        elif (
            elapsed >= 1.0
            and time.monotonic()-self.last_mode_request >= 1.0
        ):
            self.request_mode("OFFBOARD")

    def run_auto_land_switch(self):
        entry=self.landing_sequence_start
        if entry is None:
            self.enter_failsafe("automatic landing entry is unavailable")
            return
        elapsed=time.monotonic()-self.state_entered
        accepted=(
            self.is_mission_mode()
            and self.mission_current_seq
            >= self.auto_landing_start_seq
            >= 0
        )
        if accepted:
            self.state="AUTO_LAND"
            self.state_entered=time.monotonic()
            rospy.logwarn(
                "PX4 accepted automatic landing at entry seq=%d; "
                "OFFBOARD setpoints stopped",
                self.auto_landing_start_seq
            )
            self.send_qgc_status(
                "AUTO LAND ACTIVE, ENTRY WP %d"
                % self.auto_landing_start_seq,
                mavutil.mavlink.MAV_SEVERITY_NOTICE
            )
            return

        # A fixed-wing vehicle cannot hold its current position. Continue
        # toward the mission landing-entry coordinate while PX4 accepts mode.
        self.send_position_target(entry)
        if elapsed >= self.auto_mode_timeout:
            self.enter_failsafe(
                "automatic landing switch timed out "
                "(mode=%s mission_seq=%d expected>=%d)"
                % (
                    self.px4_mode or "UNKNOWN",
                    self.mission_current_seq,
                    self.auto_landing_start_seq
                )
            )
            return
        if time.monotonic()-self.last_mode_request >= 1.0:
            self.set_mission_current(self.auto_landing_start_seq)
            self.request_mode("MISSION")
        rospy.loginfo_throttle(
            1,
            "Waiting for PX4 automatic landing: flying toward entry "
            "seq=%d mode=%s mission_seq=%d",
            self.auto_landing_start_seq,
            self.px4_mode or "UNKNOWN",
            self.mission_current_seq
        )

    def height_above_landing_target(self):
        frame=self.landing_target["setpoint_frame"]
        if frame == mavutil.mavlink.MAV_FRAME_GLOBAL_INT:
            if not self.telemetry_is_fresh(
                self.amsl_alt_last_update
            ):
                return None
            return self.amsl_alt-self.landing_target["alt"]
        if (
            frame
            == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        ):
            if not self.telemetry_is_fresh(
                self.relative_alt_last_update
            ):
                return None
            return self.relative_alt-self.landing_target["alt"]
        return None

    def retry_touchdown_disarm(self, now, force=False):
        """Retry a confirmed touchdown disarm without forcing real aircraft."""
        force=bool(force and self.simulation_force_disarm)
        if self.disarm_started_at is None:
            self.disarm_started_at=now

        if not self.touchdown_shutdown_started:
            self.touchdown_shutdown_started=True
            rospy.logwarn(
                "Touchdown confirmed; starting %sdisarm retries every %.1fs",
                "simulation force-" if force else "",
                self.disarm_retry_interval
            )

        if now-self.last_disarm_request >= self.disarm_retry_interval:
            rospy.logwarn(
                "Vehicle is still armed after touchdown; requesting "
                "%sdisarm",
                "simulation force-" if force else ""
            )
            self.send_disarm_command(force=force)

        if now-self.disarm_started_at >= self.disarm_timeout:
            rospy.logerr_throttle(
                5,
                "PX4 remains armed %.1fs after confirmed touchdown; "
                "continuing normal disarm retries%s",
                now-self.disarm_started_at,
                " (simulation force enabled)" if force else ""
            )

    def run_auto_landing(self):
        height=self.height_above_landing_target()
        speed_fresh=self.telemetry_is_fresh(
            self.velocity_last_update
        )
        px4_on_ground=(
            self.telemetry_is_fresh(
                self.extended_state_last_update
            )
            and self.landed_state
            == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
        )
        px4_touchdown=(
            px4_on_ground
            and speed_fresh
            and self.groundspeed <= self.touchdown_groundspeed
        )
        fallback_touchdown=(
            height is not None
            and self.landing_fallback_min_altitude
            <= height
            <= self.landing_fallback_altitude
            and speed_fresh
            and self.groundspeed
            <= self.landing_fallback_groundspeed
        )
        forced_sim_touchdown=(
            self.simulation_force_disarm and fallback_touchdown
        )
        candidate=px4_touchdown or forced_sim_touchdown
        confirm_time=(
            self.touchdown_confirm_time
            if px4_touchdown
            else self.landing_fallback_confirm_time
        )
        now=time.monotonic()

        if (
            height is not None
            and height < self.landing_fallback_min_altitude
        ):
            self.touchdown_since=None
            if self.simulation_force_disarm:
                if not self.touchdown_confirmed:
                    rospy.logerr(
                        "Gazebo model passed below LAND height by %.2fm; "
                        "forcing simulation-only disarm",
                        -height
                    )
                self.touchdown_confirmed=True
                self.touchdown_disarm_force=True
                self.retry_touchdown_disarm(now, force=True)
            else:
                self.enter_failsafe(
                    "model passed through LAND ground "
                    "(height_to_land=%.2fm); fix collision geometry or "
                    "enable ~simulation_force_disarm only in Gazebo"
                    % height
                )
            return

        if (
            fallback_touchdown
            and not self.simulation_force_disarm
            and not px4_touchdown
            and not self.landing_fallback_warning_sent
        ):
            self.landing_fallback_warning_sent=True
            rospy.logwarn(
                "Height/groundspeed satisfy the Gazebo fallback, but "
                "landed_state has not confirmed touchdown and "
                "~simulation_force_disarm is false"
            )

        if not self.touchdown_confirmed and candidate:
            if self.touchdown_since is None:
                self.touchdown_since=now
                rospy.logwarn(
                    "Touchdown candidate: height_to_land=%s "
                    "groundspeed=%.2fm/s landed_state=%d; confirming",
                    (
                        "%.2fm" % height
                        if height is not None
                        else "NO_DATA"
                    ),
                    self.groundspeed,
                    self.landed_state
                )
            elif (
                now-self.touchdown_since >= confirm_time
                or (
                    self.landing_attitude_failure
                    and fallback_touchdown
                )
            ):
                self.touchdown_confirmed=True
                self.touchdown_disarm_force=(
                    forced_sim_touchdown and not px4_touchdown
                )
                self.disarm_started_at=now
                self.last_disarm_request=0.0
        elif not self.touchdown_confirmed:
            self.touchdown_since=None

        if self.touchdown_confirmed:
            self.retry_touchdown_disarm(
                now,
                force=self.touchdown_disarm_force
            )

        if not self.px4_armed:
            self.complete_landing(
                "PX4 automatic landing completed and vehicle disarmed"
            )
            return
        rospy.loginfo_throttle(
            1,
            "AUTO_LAND rel_alt=%.1fm height_to_land=%s "
            "groundspeed=%.1fm/s landed_state=%d mode=%s mission_seq=%d",
            self.relative_alt,
            (
                "%.1fm" % height if height is not None else "NO_DATA"
            ),
            self.groundspeed,
            self.landed_state,
            self.px4_mode or "UNKNOWN",
            self.mission_current_seq
        )

    def complete_landing(self, reason):
        if self.state == "COMPLETE":
            return
        self.state="COMPLETE"
        self.set_attack_drop_enabled(False)
        self.set_vision_enabled(False)
        if self.postflight_mode and not self.postflight_mode_requested:
            try:
                self.request_mode(self.postflight_mode)
                rospy.loginfo(
                    "Requested post-flight mode: %s",
                    self.postflight_mode
                )
            except Exception as exc:
                rospy.logwarn(
                    "Unable to request post-flight mode %s: %s",
                    self.postflight_mode,
                    exc
                )
            self.postflight_mode_requested=True
        rospy.logwarn(
            "%s; OFFBOARD setpoints stopped and mission is complete",
            reason
        )
        self.send_qgc_status(
            "MISSION COMPLETE, VEHICLE DISARMED",
            mavutil.mavlink.MAV_SEVERITY_NOTICE
        )

    def get_current_target(self):


        if len(self.mission_wp)==0:

            return None



        if self.current_wp >= len(self.mission_wp):


            return self.mission_wp[-1]



        return self.mission_wp[

            self.current_wp

        ]



















    def run(self):
        """ROS1 loop for AUTO takeoff, OFFBOARD route and AUTO landing."""
        rate=rospy.Rate(20)
        active_states={
            "AUTO_TAKEOFF",
            "OFFBOARD_PRESTREAM",
            "OFFBOARD_SWITCH",
            "NAVIGATE",
            "ATTACK_ENTRY",
            "ATTACK_RUN",
            "ATTACK_EXIT",
            "AUTO_LAND_SWITCH",
            "AUTO_LAND"
        }
        while not rospy.is_shutdown():
            try:
                self.send_companion_heartbeat()
                self.send_timesync_request()
                self.process_pending_synced_targets()
                if (
                    self.qgc_reported_geo_classes
                    and self.state in (
                        "NAVIGATE","ATTACK_ENTRY","ATTACK_RUN"
                    )
                ):
                    self.send_qgc_target_summary()

                if self.state == "WAIT_TELEMETRY":
                    ready=(
                        self.mavlink_heartbeat_is_fresh()
                        and self.telemetry_is_fresh(
                            self.state_last_update
                        )
                        and self.telemetry_is_fresh(
                            self.gps_last_update
                        )
                        and self.telemetry_is_fresh(
                            self.relative_alt_last_update
                        )
                        and self.telemetry_is_fresh(
                            self.amsl_alt_last_update
                        )
                        and self.telemetry_is_fresh(
                            self.home_amsl_last_update
                        )
                        and (
                            not self.mission_requires_amsl
                            or self.telemetry_is_fresh(
                                self.amsl_alt_last_update
                            )
                        )
                    )
                    if ready:
                        if not self.altitude_plan_validated:
                            if not self.validate_altitude_plan():
                                self.enter_failsafe(
                                    "mission altitude frames could not be "
                                    "resolved safely before arming"
                                )
                            else:
                                rospy.logwarn(
                                    "Altitude datum verified before arming: "
                                    "current Home AMSL=%.1fm; it will be "
                                    "re-locked after takeoff",
                                    self.home_amsl
                                )
                        if self.state == "WAIT_TELEMETRY":
                            self.state="AUTO_TAKEOFF"
                            self.state_entered=time.monotonic()
                            self.auto_takeoff_phase="SET_CURRENT"
                            self.auto_takeoff_phase_entered=self.state_entered
                            rospy.logwarn(
                                "Direct PX4 telemetry ready; AUTO.MISSION "
                                "will execute hand-launch TAKEOFF seq=%d",
                                self.takeoff_target["index"]
                            )
                    elif (
                        time.monotonic()-self.state_entered
                        >= self.telemetry_startup_timeout
                    ):
                        self.enter_failsafe(
                            "direct PX4 GLOBAL_POSITION_INT/state telemetry "
                            "did not become ready before startup timeout"
                        )
                    else:
                        rospy.loginfo_throttle(
                            1,
                            "Waiting direct telemetry: heartbeat=%s "
                            "position=%s relative_alt=%s amsl=%s",
                            self.mavlink_heartbeat_is_fresh(),
                            self.telemetry_is_fresh(
                                self.gps_last_update
                            ),
                            self.telemetry_is_fresh(
                                self.relative_alt_last_update
                            ),
                            self.telemetry_is_fresh(
                                self.amsl_alt_last_update
                            )
                        )

                if self.check_pilot_override(active_states):
                    rospy.logwarn_throttle(
                        5,
                        "Pilot override remains latched in %s; companion "
                        "heartbeat is kept alive, but no flight-control "
                        "commands will be sent. Restart the node to re-enable "
                        "autonomous control.",
                        self.pilot_override_mode or "UNKNOWN"
                    )
                    rate.sleep()
                    continue

                if self.state in active_states:
                    if not self.mavlink_heartbeat_is_fresh():
                        self.enter_failsafe(
                            "direct PX4 MAVLink heartbeat timeout"
                        )
                    elif not (
                        self.telemetry_is_fresh(self.state_last_update)
                        and self.telemetry_is_fresh(
                            self.gps_last_update
                        )
                        and self.telemetry_is_fresh(
                            self.relative_alt_last_update
                        )
                        and self.telemetry_is_fresh(
                            self.amsl_alt_last_update
                        )
                        and self.telemetry_is_fresh(
                            self.home_amsl_last_update
                        )
                    ):
                        self.enter_failsafe(
                            "direct PX4 state/global-position/"
                            "altitude-datum telemetry timeout"
                        )
                    elif (
                        self.mission_requires_amsl
                        and not self.telemetry_is_fresh(
                            self.amsl_alt_last_update
                        )
                    ):
                        self.enter_failsafe(
                            "direct PX4 AMSL altitude telemetry timeout"
                        )

                if self.state in (
                    "NAVIGATE",
                    "ATTACK_ENTRY",
                    "ATTACK_RUN",
                    "ATTACK_EXIT"
                ):
                    self.monitor_offboard()

                if self.state == "FAILSAFE":
                    rospy.logfatal(
                        "Controller stopped; PX4 flight termination/disarm "
                        "was not commanded"
                    )
                    break

                # Payload decisions arrive over ROS, but all actuator MAVLink
                # commands are serialized here through this controller's one
                # owned flight-controller connection.
                self.process_payload_release()

                if self.state == "AUTO_TAKEOFF":
                    self.run_auto_takeoff()
                elif self.state == "OFFBOARD_PRESTREAM":
                    self.run_offboard_prestream()
                elif self.state == "OFFBOARD_SWITCH":
                    self.run_offboard_switch()
                elif self.state == "NAVIGATE":
                    self.run_navigation()
                elif self.state == "ATTACK_ENTRY":
                    self.run_attack_entry()
                elif self.state == "ATTACK_RUN":
                    self.run_attack_run()
                elif self.state == "ATTACK_EXIT":
                    self.run_attack_exit()
                elif self.state == "AUTO_LAND_SWITCH":
                    self.run_auto_land_switch()
                elif self.state == "AUTO_LAND":
                    if not self.px4_armed:
                        self.complete_landing(
                            "PX4 automatic landing completed and vehicle "
                            "disarmed"
                        )
                    else:
                        self.run_auto_landing()
                elif self.state == "COMPLETE":
                    rospy.logwarn("Flight complete")
                    break
            except Exception as exc:
                rospy.logerr("Control-loop exception: %r", exc)
                self.enter_failsafe(
                    "unhandled exception in the control state machine"
                )
            rate.sleep()


#################################################
# main
#################################################

if __name__=="__main__":



    try:



        node=ControlNode()



        if node.initialized:
            node.run()
        else:
            rospy.logfatal("Controller initialization failed; not running")




    except rospy.ROSInterruptException:



        pass

    except Exception as exc:
        rospy.logfatal("Unhandled controller exception: %s", exc)
