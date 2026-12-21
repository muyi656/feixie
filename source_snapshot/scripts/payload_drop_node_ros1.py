#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""One-shot fixed-wing payload release node for ROS 1 and PX4.

The node subscribes to vision_uav/VisionError and treats ``move`` as an
authorization gate.  It does not control the aircraft.  A fuzzy readiness
score built from dx/dy error and two PID outputs decides when the target has
remained inside the calibrated release window for several consecutive frames.

The recommended ``ros_request`` backend publishes a Boolean one-shot request.
The existing direct-MAVLink flight controller node validates that request and
sends MAV_CMD_DO_SET_ACTUATOR through its single owned PX4 connection.  MAVROS
and dry-run backends remain available for independent testing.
"""

import math
import threading
import time

import rospy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool, Float64, Float32, String
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse
from vision_uav.msg import VisionError

from pid import PID


MAV_CMD_DO_SET_ACTUATOR = 187
MAV_LANDED_STATE_IN_AIR = 2


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def canonical_mode(mode):
    return str(mode).strip().upper().replace("_", ".")


class PayloadDropNode:
    def __init__(self):
        rospy.init_node("payload_drop")

        # Vision and release-window configuration.
        self.vision_topic = rospy.get_param("~vision_topic", "/vision/error")
        self.enabled = bool(rospy.get_param("~enabled", False))
        self.min_confidence = float(rospy.get_param("~min_confidence", 0.5))
        self.required_number = int(rospy.get_param("~required_number", -1))
        self.message_timeout = float(rospy.get_param("~message_timeout", 0.5))
        self.required_stable_frames = max(
            1, int(rospy.get_param("~required_stable_frames", 5))
        )
        self.dx_setpoint = float(rospy.get_param("~dx_setpoint_px", 0.0))
        self.release_dy_base = float(
            rospy.get_param("~release_dy_px", 0.0)
        )
        self.dynamic_release_dy = bool(
            rospy.get_param("~dynamic_release_dy", False)
        )
        self.release_dy_alt_gain = float(
            rospy.get_param("~release_dy_alt_gain", 0.0)
        )
        self.release_dy_speed_gain = float(
            rospy.get_param("~release_dy_speed_gain", 0.0)
        )

        # Outer windows are hard safety limits.  The fuzzy score becomes zero
        # at these limits and approaches one near the calibrated setpoint.
        self.dx_outer = max(1.0, float(rospy.get_param("~dx_outer_px", 40.0)))
        self.dy_outer = max(1.0, float(rospy.get_param("~dy_outer_px", 50.0)))
        self.pid_x_outer = max(
            1.0, float(rospy.get_param("~pid_x_outer", 100.0))
        )
        self.pid_y_outer = max(
            1.0, float(rospy.get_param("~pid_y_outer", 120.0))
        )
        self.readiness_threshold = clamp(
            float(rospy.get_param("~readiness_threshold", 0.70)), 0.0, 1.0
        )

        # Optional release-line crossing test.  0 disables it.  +1 requires
        # dy error to cross from negative to non-negative; -1 requires the
        # opposite.  Calibrate this from the actual camera coordinate system.
        self.approach_direction = int(
            rospy.get_param("~approach_direction", 0)
        )
        if self.approach_direction not in (-1, 0, 1):
            raise ValueError("~approach_direction must be -1, 0, or 1")

        # PID outputs are used only to measure centering and motion stability;
        # this node never sends attitude, course, throttle, or position targets.
        self.pid_x = PID(
            kp=float(rospy.get_param("~pid_x_kp", 1.0)),
            ki=float(rospy.get_param("~pid_x_ki", 0.0)),
            kd=float(rospy.get_param("~pid_x_kd", 0.02)),
            output_limit=self.pid_x_outer * 2.0,
            integral_limit=float(rospy.get_param("~pid_integral_limit", 100.0)),
        )
        self.pid_y = PID(
            kp=float(rospy.get_param("~pid_y_kp", 1.0)),
            ki=float(rospy.get_param("~pid_y_ki", 0.0)),
            kd=float(rospy.get_param("~pid_y_kd", 0.02)),
            output_limit=self.pid_y_outer * 2.0,
            integral_limit=float(rospy.get_param("~pid_integral_limit", 100.0)),
        )

        # Vehicle-state gates.  Requiring MAVROS state prevents a vision-only
        # process from releasing a payload before takeoff or after pilot takeover.
        self.require_vehicle_state = bool(
            # ros_request delegates the authoritative flight-state gate to the
            # direct-MAVLink controller.  Set this true only when this node is
            # also connected to MAVROS state topics.
            rospy.get_param("~require_vehicle_state", False)
        )
        self.require_in_air = bool(rospy.get_param("~require_in_air", True))
        raw_modes = rospy.get_param("~allowed_modes", ["OFFBOARD"])
        if isinstance(raw_modes, str):
            raw_modes = [item.strip() for item in raw_modes.split(",")]
        self.allowed_modes = {
            canonical_mode(item) for item in raw_modes if str(item).strip()
        }
        self.vehicle_state_timeout = float(
            rospy.get_param("~vehicle_state_timeout", 2.5)
        )
        self.min_relative_altitude = float(
            rospy.get_param("~min_relative_altitude", 5.0)
        )
        self.min_groundspeed = float(rospy.get_param("~min_groundspeed", 8.0))

        # Actuator configuration.  PX4 maps actuator index 1..6 to an output
        # configured as "Peripheral via Actuator Set 1..6" in QGroundControl.
        self.backend = str(
            rospy.get_param("~backend", "ros_request")
        ).strip().lower()
        if self.backend not in ("ros_request", "mavros", "dry_run"):
            raise ValueError(
                "~backend must be 'ros_request', 'mavros', or 'dry_run'"
            )
        self.command_service_name = rospy.get_param(
            "~command_service", "/mavros/cmd/command"
        )
        self.actuator_index = int(rospy.get_param("~actuator_index", 1))
        if not 1 <= self.actuator_index <= 6:
            raise ValueError("~actuator_index must be in the range 1..6")
        self.release_value = clamp(
            float(rospy.get_param("~release_value", 1.0)), -1.0, 1.0
        )
        self.safe_value = clamp(
            float(rospy.get_param("~safe_value", -1.0)), -1.0, 1.0
        )
        self.return_to_safe = bool(rospy.get_param("~return_to_safe", False))
        self.release_hold_seconds = max(
            0.1, float(rospy.get_param("~release_hold_seconds", 1.0))
        )
        self.command_retries = max(1, int(rospy.get_param("~command_retries", 3)))
        self.command_retry_delay = max(
            0.05, float(rospy.get_param("~command_retry_delay", 0.25))
        )
        self.release_request_topic = str(
            rospy.get_param("~release_request_topic", "/payload/drop_request")
        )
        self.release_result_topic = str(
            rospy.get_param("~release_result_topic", "/payload/drop_result")
        )
        self.release_result_timeout = max(
            0.2, float(rospy.get_param("~release_result_timeout", 2.0))
        )

        # Runtime state.
        self.lock = threading.RLock()
        self.payload_released = False
        self.release_in_progress = False
        self.stable_frames = 0
        self.previous_dy_error = None
        self.release_line_crossed = False
        self.last_vision_time = 0.0
        self.last_readiness = 0.0
        self.last_gate_reason = "startup"
        self.release_request_waiting = False
        self.release_request_result = None
        self.release_result_event = threading.Event()

        self.vehicle_state_seen = False
        self.vehicle_state_time = 0.0
        self.vehicle_connected = False
        self.vehicle_armed = False
        self.vehicle_mode = "UNKNOWN"
        self.extended_state_seen = False
        self.landed_state = 0
        self.relative_altitude = float("nan")
        self.altitude_time = 0.0
        self.groundspeed = float("nan")
        self.velocity_time = 0.0

        self.status_pub = rospy.Publisher("~status", String, queue_size=10)
        self.released_pub = rospy.Publisher(
            "~released", Bool, queue_size=1, latch=True
        )
        self.readiness_pub = rospy.Publisher(
            "~readiness", Float32, queue_size=10
        )
        self.released_pub.publish(Bool(data=False))

        rospy.Subscriber(
            self.vision_topic, VisionError, self.vision_callback, queue_size=20
        )

        self.command_client = None
        self.release_request_pub = None
        if self.backend == "ros_request":
            # Never latch the request: a controller restart must not replay an
            # old payload command.  The controller publishes a latched result.
            self.release_request_pub = rospy.Publisher(
                self.release_request_topic, Bool, queue_size=1, latch=False
            )
            rospy.Subscriber(
                self.release_result_topic,
                Bool,
                self.release_result_callback,
                queue_size=5,
            )
        if self.backend == "mavros":
            try:
                from mavros_msgs.msg import ExtendedState, State
                from mavros_msgs.srv import CommandLong
            except ImportError as exc:
                raise RuntimeError(
                    "The mavros backend requires the ROS1 mavros_msgs package"
                ) from exc

            self.CommandLongRequest = __import__(
                "mavros_msgs.srv", fromlist=["CommandLongRequest"]
            ).CommandLongRequest
            self.command_client = rospy.ServiceProxy(
                self.command_service_name, CommandLong, persistent=False
            )
            rospy.Subscriber(
                "/mavros/state", State, self.state_callback, queue_size=10
            )
            rospy.Subscriber(
                "/mavros/extended_state",
                ExtendedState,
                self.extended_state_callback,
                queue_size=10,
            )
            rospy.Subscriber(
                "/mavros/global_position/rel_alt",
                Float64,
                self.altitude_callback,
                queue_size=10,
            )
            rospy.Subscriber(
                "/mavros/local_position/velocity_local",
                TwistStamped,
                self.velocity_callback,
                queue_size=10,
            )

        rospy.Service("~set_enabled", SetBool, self.set_enabled_service)
        rospy.Service("~reset_latch", Trigger, self.reset_latch_service)
        rospy.Timer(rospy.Duration(0.2), self.watchdog_callback)

        rospy.logwarn(
            "Payload drop node ready: enabled=%s backend=%s actuator=%d "
            "allowed_modes=%s",
            self.enabled,
            self.backend,
            self.actuator_index,
            sorted(self.allowed_modes),
        )
        if not self.enabled:
            rospy.logwarn(
                "Payload release is inhibited. Enable it with "
                "~enabled:=true or call ~set_enabled."
            )

    def set_enabled_service(self, request):
        with self.lock:
            self.enabled = bool(request.data)
            if not self.enabled:
                self.reset_tracking("operator disabled payload release")
        text = "payload release enabled" if self.enabled else "payload release disabled"
        rospy.logwarn(text)
        self.status_pub.publish(String(data=text))
        return SetBoolResponse(success=True, message=text)

    def reset_latch_service(self, _request):
        with self.lock:
            if self.vehicle_armed:
                return TriggerResponse(
                    success=False,
                    message="refusing to reset the one-shot latch while armed",
                )
            if self.release_in_progress:
                return TriggerResponse(
                    success=False, message="release command is still in progress"
                )
            self.payload_released = False
            self.released_pub.publish(Bool(data=False))
            self.reset_tracking("latch reset")
        rospy.logwarn("Payload one-shot latch reset while disarmed")
        return TriggerResponse(success=True, message="payload latch reset")

    def state_callback(self, msg):
        with self.lock:
            self.vehicle_state_seen = True
            self.vehicle_state_time = time.monotonic()
            self.vehicle_connected = bool(msg.connected)
            self.vehicle_armed = bool(msg.armed)
            self.vehicle_mode = canonical_mode(msg.mode)

    def release_result_callback(self, msg):
        with self.lock:
            if not self.release_request_waiting:
                return
            self.release_request_result = bool(msg.data)
            self.release_result_event.set()

    def extended_state_callback(self, msg):
        with self.lock:
            self.extended_state_seen = True
            self.landed_state = int(msg.landed_state)

    def altitude_callback(self, msg):
        with self.lock:
            self.relative_altitude = float(msg.data)
            self.altitude_time = time.monotonic()

    def velocity_callback(self, msg):
        with self.lock:
            self.groundspeed = math.hypot(
                float(msg.twist.linear.x), float(msg.twist.linear.y)
            )
            self.velocity_time = time.monotonic()

    def current_release_dy(self):
        release_dy = self.release_dy_base
        if self.dynamic_release_dy:
            if not (
                math.isfinite(self.relative_altitude)
                and math.isfinite(self.groundspeed)
            ):
                return None
            release_dy += self.release_dy_alt_gain * self.relative_altitude
            release_dy += self.release_dy_speed_gain * self.groundspeed
        return release_dy

    @staticmethod
    def fuzzy_membership(value, outer_limit):
        """Return 1 at zero error and 0 at/outside the outer limit."""
        return clamp(1.0 - abs(float(value)) / float(outer_limit), 0.0, 1.0)

    def vehicle_gate(self, now):
        if not self.enabled:
            return False, "payload release is disabled"
        if self.payload_released:
            return False, "payload already released"
        if self.release_in_progress:
            return False, "release command in progress"
        if not self.require_vehicle_state:
            return True, "vehicle-state gate disabled"
        if not self.vehicle_state_seen:
            return False, "no MAVROS vehicle state"
        if now - self.vehicle_state_time > self.vehicle_state_timeout:
            return False, "MAVROS vehicle state is stale"
        if not self.vehicle_connected:
            return False, "MAVROS is not connected to PX4"
        if not self.vehicle_armed:
            return False, "vehicle is not armed"
        if self.allowed_modes and self.vehicle_mode not in self.allowed_modes:
            return False, "mode %s is not allowed" % self.vehicle_mode
        if self.require_in_air:
            if not self.extended_state_seen:
                return False, "no MAVROS extended state"
            if self.landed_state != MAV_LANDED_STATE_IN_AIR:
                return False, "vehicle is not confirmed in air"
        if not math.isfinite(self.relative_altitude):
            return False, "relative altitude unavailable"
        if now - self.altitude_time > self.vehicle_state_timeout:
            return False, "relative altitude is stale"
        if self.relative_altitude < self.min_relative_altitude:
            return False, "relative altitude below release minimum"
        if not math.isfinite(self.groundspeed):
            return False, "groundspeed unavailable"
        if now - self.velocity_time > self.vehicle_state_timeout:
            return False, "groundspeed is stale"
        if self.groundspeed < self.min_groundspeed:
            return False, "groundspeed below release minimum"
        return True, "vehicle gate passed"

    def vision_callback(self, msg):
        now = time.monotonic()
        with self.lock:
            self.last_vision_time = now
            move = bool(getattr(msg, "move", False))
            detected = bool(getattr(msg, "detected", move))
            confidence = float(getattr(msg, "confidence", 0.0))
            number = int(getattr(msg, "number", -1))
            dx = float(getattr(msg, "dx", float("nan")))
            dy = float(getattr(msg, "dy", float("nan")))

            gate_ok, gate_reason = self.vehicle_gate(now)
            vision_ok = (
                move
                and detected
                and confidence >= self.min_confidence
                and math.isfinite(dx)
                and math.isfinite(dy)
                and (
                    self.required_number < 0
                    or number == self.required_number
                )
            )
            release_dy = self.current_release_dy()
            if not gate_ok or not vision_ok or release_dy is None:
                reason = gate_reason if not gate_ok else "vision gate failed"
                if release_dy is None:
                    reason = "dynamic release dy needs altitude and groundspeed"
                self.reset_tracking(reason)
                return

            error_x = dx - self.dx_setpoint
            error_y = dy - release_dy
            pid_x_output = self.pid_x.update(error_x)
            pid_y_output = self.pid_y.update(error_y)

            scores = (
                self.fuzzy_membership(error_x, self.dx_outer),
                self.fuzzy_membership(error_y, self.dy_outer),
                self.fuzzy_membership(pid_x_output, self.pid_x_outer),
                self.fuzzy_membership(pid_y_output, self.pid_y_outer),
            )
            readiness = min(scores)
            self.last_readiness = readiness
            self.readiness_pub.publish(Float32(data=readiness))

            crossing_ok = True
            if self.approach_direction != 0:
                crossing_ok = False
                if self.previous_dy_error is not None:
                    if self.approach_direction > 0:
                        crossing_ok = self.previous_dy_error < 0.0 <= error_y
                    else:
                        crossing_ok = self.previous_dy_error > 0.0 >= error_y
                    if crossing_ok:
                        self.release_line_crossed = True
            self.previous_dy_error = error_y

            if readiness >= self.readiness_threshold:
                self.stable_frames += 1
            else:
                self.stable_frames = 0

            rospy.loginfo_throttle(
                0.5,
                "DROP TRACK move=%s dx=%.1f dy=%.1f release_dy=%.1f "
                "pid=(%.1f,%.1f) readiness=%.2f frames=%d/%d",
                move,
                dx,
                dy,
                release_dy,
                pid_x_output,
                pid_y_output,
                readiness,
                self.stable_frames,
                self.required_stable_frames,
            )

            ready = (
                self.stable_frames >= self.required_stable_frames
                and (
                    self.approach_direction == 0
                    or self.release_line_crossed
                )
            )
            if ready:
                self.release_in_progress = True
                self.stable_frames = 0
                snapshot = (
                    dx,
                    dy,
                    release_dy,
                    confidence,
                    self.relative_altitude,
                    self.groundspeed,
                    readiness,
                )
                worker = threading.Thread(
                    target=self.release_worker, args=(snapshot,)
                )
                worker.daemon = True
                worker.start()

    def reset_tracking(self, reason):
        changed = self.stable_frames != 0 or self.last_gate_reason != reason
        self.stable_frames = 0
        self.previous_dy_error = None
        self.release_line_crossed = False
        self.last_readiness = 0.0
        self.pid_x.reset()
        self.pid_y.reset()
        self.last_gate_reason = reason
        self.readiness_pub.publish(Float32(data=0.0))
        if changed:
            rospy.loginfo_throttle(1.0, "DROP INHIBITED: %s", reason)

    def watchdog_callback(self, _event):
        with self.lock:
            if self.payload_released or self.release_in_progress:
                return
            if (
                self.last_vision_time > 0.0
                and time.monotonic() - self.last_vision_time
                > self.message_timeout
            ):
                self.reset_tracking("vision message timeout")

    def actuator_params(self, value):
        params = [float("nan")] * 7
        params[self.actuator_index - 1] = float(value)
        # param7 is the actuator index group. Zero selects the default group.
        params[6] = 0.0
        return params

    def send_actuator_value(self, value):
        if self.backend == "dry_run":
            rospy.logwarn("DRY RUN: actuator %d -> %.2f", self.actuator_index, value)
            return True, 0

        if self.backend == "ros_request":
            with self.lock:
                self.release_request_result = None
                self.release_request_waiting = True
                self.release_result_event.clear()
            self.release_request_pub.publish(Bool(data=True))
            received = self.release_result_event.wait(self.release_result_timeout)
            with self.lock:
                result = self.release_request_result
                self.release_request_waiting = False
            if not received:
                rospy.logerr(
                    "Payload controller result timeout on %s",
                    self.release_result_topic,
                )
                return False, -1
            return bool(result), 0 if result else 1

        try:
            rospy.wait_for_service(self.command_service_name, timeout=2.0)
        except rospy.ROSException as exc:
            rospy.logerr("MAVROS command service unavailable: %s", exc)
            return False, -1

        params = self.actuator_params(value)
        request = self.CommandLongRequest()
        request.broadcast = False
        request.command = MAV_CMD_DO_SET_ACTUATOR
        request.confirmation = 0
        request.param1 = params[0]
        request.param2 = params[1]
        request.param3 = params[2]
        request.param4 = params[3]
        request.param5 = params[4]
        request.param6 = params[5]
        request.param7 = params[6]
        try:
            response = self.command_client(request)
            return bool(response.success), int(response.result)
        except rospy.ServiceException as exc:
            rospy.logerr("MAVROS actuator command failed: %s", exc)
            return False, -1

    def release_worker(self, snapshot):
        success = False
        result = -1
        for attempt in range(1, self.command_retries + 1):
            success, result = self.send_actuator_value(self.release_value)
            if success:
                break
            rospy.logerr(
                "Payload release command rejected/failed: attempt=%d/%d result=%d",
                attempt,
                self.command_retries,
                result,
            )
            if attempt < self.command_retries:
                time.sleep(self.command_retry_delay)

        with self.lock:
            self.release_in_progress = False
            if not success:
                self.reset_tracking("actuator command failed")
                self.status_pub.publish(
                    String(data="payload release command failed result=%d" % result)
                )
                return
            self.payload_released = True
            self.released_pub.publish(Bool(data=True))

        dx, dy, release_dy, confidence, altitude, speed, readiness = snapshot
        text = (
            "PAYLOAD RELEASED dx=%.1f dy=%.1f release_dy=%.1f conf=%.2f "
            "alt=%.1f speed=%.1f readiness=%.2f"
            % (dx, dy, release_dy, confidence, altitude, speed, readiness)
        )
        rospy.logwarn(text)
        self.status_pub.publish(String(data=text))

        if (
            self.return_to_safe
            and self.backend != "ros_request"
            and not rospy.is_shutdown()
        ):
            time.sleep(self.release_hold_seconds)
            safe_success, safe_result = self.send_actuator_value(self.safe_value)
            if not safe_success:
                rospy.logerr(
                    "Unable to return payload actuator to safe value: result=%d",
                    safe_result,
                )


def main():
    try:
        PayloadDropNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        rospy.logfatal("Payload drop node failed: %r", exc)
        raise


if __name__ == "__main__":
    main()
