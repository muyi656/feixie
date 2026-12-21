#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Headless-safe ROS1 camera and vision publisher for Orange Pi."""

import datetime
import math
import os
import threading
import time
import traceback

import cv2
import rospy
from std_msgs.msg import Bool, Float64MultiArray

from vision_uav.msg import VisionError


TASK1_CLASS_NAMES=[
    "machine_gunner",
    "rocketeer",
    "multirotor",
    "fixed_wing",
    "truck",
    "air_defense",
    "tank",
    "helicopter",
    "fighter",
    "transport",
    "recon",
    "bomber",
]


class VisionNode:
    # Protocol v2 carries a variable number of detections from one camera frame.
    SYNC_PROTOCOL_VERSION=2.0

    def __init__(self):
        # Initialize ROS logging before importing the RKNNLite dependency
        # chain.  Some RKNNLite builds modify Python's logging state while
        # being imported, which can make rospy reject its "DEBUG" level.
        rospy.init_node("vision_node")
        from vision_detector import VisionDetector
        import logging
        logging._nameToLevel.clear()
        logging._nameToLevel.update({"CRITICAL": 50,"FATAL": 50,"ERROR": 40,"WARN": 30,"WARNING": 30,"INFO": 20,"DEBUG": 10,"NOTSET": 0,})
        logging._levelToName.clear()
        logging._levelToName.update({50: "CRITICAL",40: "ERROR",30: "WARNING",20: "INFO",10: "DEBUG",0: "NOTSET",})
        self.enable=False
        self.show_image=bool(rospy.get_param("~show_image",False))
        self.loop_rate=max(1.0,float(rospy.get_param("~loop_rate",15.0)))
        self.record_video=bool(rospy.get_param("~record_video",True))
        default_record_directory="/home/orangepi/video"
        self.record_directory=os.path.abspath(os.path.expandvars(
            os.path.expanduser(str(rospy.get_param(
                "~record_directory",default_record_directory
            )))
        ))
        self.record_codec=str(rospy.get_param(
            "~record_codec","mp4v"
        )).strip()
        if len(self.record_codec) != 4:
            rospy.logwarn(
                "Invalid record_codec=%r; falling back to mp4v",
                self.record_codec,
            )
            self.record_codec="mp4v"
        self.record_fps=max(1.0,float(rospy.get_param(
            "~record_fps",self.loop_rate
        )))
        self.record_prefix="".join(
            char if char.isalnum() or char in "-_" else "_"
            for char in str(rospy.get_param(
                "~record_prefix","vision"
            ))
        ).strip("_") or "vision"
        self.record_lock=threading.RLock()
        self.video_writer=None
        self.recording_path=None
        self.recording_size=None
        self.recording_failed=False

        self.camera_id=rospy.get_param("~camera_id",0)
        if isinstance(self.camera_id,str) and self.camera_id.isdigit():
            self.camera_id=int(self.camera_id)
        self.camera_backend=str(rospy.get_param(
            "~camera_backend","v4l2"
        )).strip().lower()
        if self.camera_backend not in ("v4l2","gstreamer"):
            rospy.logwarn(
                "Invalid camera_backend=%r; falling back to v4l2",
                self.camera_backend,
            )
            self.camera_backend="v4l2"
        self.camera_pipeline=str(rospy.get_param(
            "~camera_pipeline",""
        )).strip()
        self.camera_width=int(rospy.get_param("~camera_width",1920))
        self.camera_height=int(rospy.get_param("~camera_height",1080))
        self.camera_fps=float(rospy.get_param("~camera_fps",30.0))
        self.camera_buffer=max(1,int(rospy.get_param(
            "~camera_buffer_size",1
        )))
        self.camera_fourcc=str(rospy.get_param(
            "~camera_fourcc","MJPG"
        )).strip().upper()
        if self.camera_fourcc and len(self.camera_fourcc) != 4:
            rospy.logwarn(
                "Invalid camera_fourcc=%r; automatic capture format will "
                "be used",
                self.camera_fourcc,
            )
            self.camera_fourcc=""
        self.camera_failure_threshold=max(1,int(rospy.get_param(
            "~camera_failure_threshold",1
        )))
        self.camera_reconnect_delay=max(0.1,float(rospy.get_param(
            "~camera_reconnect_delay",1.0
        )))
        self.camera_stale_timeout=max(0.2,float(rospy.get_param(
            "~camera_stale_timeout",1.0
        )))
        # OpenCV does not expose the V4L2 hardware exposure timestamp.  The
        # capture thread therefore stamps a frame on delivery from cap.read().
        # A measured camera/driver delay can be removed with this parameter.
        self.camera_capture_latency_sec=max(0.0,float(rospy.get_param(
            "~camera_capture_latency_sec",0.0
        )))
        self.vision_sync_topic=str(rospy.get_param(
            "~vision_sync_topic","/vision/observation_sync"
        ))
        self.multi_target_min_confidence=float(rospy.get_param(
            "~multi_target_min_confidence",0.50
        ))

        # The capture thread is the only thread which reads, releases or
        # reopens VideoCapture.  The inference loop only copies the newest
        # complete frame, so a slow detector cannot make the V4L2 queue stale.
        self.cap=None
        self.camera_stop=threading.Event()
        self.camera_thread=None
        self.frame_lock=threading.Lock()
        self.latest_frame=None
        self.latest_frame_time=None
        self.latest_frame_seq=0
        self.last_processed_frame_seq=-1
        self.camera_ready_lock=threading.Lock()
        self.camera_ready=False
        self.camera_cycle_started_at=None
        self.shutdown_lock=threading.Lock()
        self.shutdown_started=False

        model_path=rospy.get_param("~model_path","task1_v4m_best.rknn")
        yolo_conf=float(rospy.get_param("~yolo_conf",0.40))
        yolo_nms=float(rospy.get_param("~yolo_nms",0.45))
        yolo_input_size=int(rospy.get_param("~yolo_input_size",640))
        yolo_preprocess_mode=rospy.get_param(
            "~yolo_preprocess_mode","stretch"
        )
        class_names=rospy.get_param(
            "~class_names",list(TASK1_CLASS_NAMES)
        )
        pentagon_min_area_pixels=float(rospy.get_param(
            "~pentagon_min_area_pixels",1000.0
        ))
        pentagon_epsilon=float(rospy.get_param(
            "~pentagon_epsilon",0.02
        ))
        pentagon_kernel=int(rospy.get_param("~pentagon_kernel",5))
        pentagon_max_candidates=int(rospy.get_param(
            "~pentagon_max_candidates",8
        ))
        target_lock_distance_px=float(rospy.get_param(
            "~target_lock_distance_px",250.0
        ))
        target_lock_lost_frames=int(rospy.get_param(
            "~target_lock_lost_frames",5
        ))
        self.vision=VisionDetector(
            model_path=model_path,
            conf=yolo_conf,
            nms=yolo_nms,
            input_size=yolo_input_size,
            preprocess_mode=yolo_preprocess_mode,
            class_names=class_names,
            pentagon_min_area_pixels=pentagon_min_area_pixels,
            pentagon_epsilon=pentagon_epsilon,
            pentagon_kernel=pentagon_kernel,
            pentagon_max_candidates=pentagon_max_candidates,
            target_lock_distance_px=target_lock_distance_px,
            target_lock_lost_frames=target_lock_lost_frames,
            multi_target_min_confidence=self.multi_target_min_confidence,
        )

        self.pub=rospy.Publisher(
            "/vision/error",VisionError,queue_size=10
        )
        # One ROS message contains the frame timestamp and every detection
        # field.  This avoids pairing a timestamp from one frame with dx/dy or
        # a class from another frame and needs no change to VisionError.msg.
        self.sync_pub=rospy.Publisher(
            self.vision_sync_topic,Float64MultiArray,queue_size=10
        )
        self.camera_ready_pub=rospy.Publisher(
            "/vision/camera_ready",Bool,queue_size=1,latch=True
        )
        rospy.Subscriber(
            "/vision/start",Bool,self.start_callback,queue_size=1
        )
        rospy.on_shutdown(self.shutdown)
        self.set_camera_ready(False,force=True)
        self.camera_thread=threading.Thread(
            target=self.camera_loop,
            name="vision-camera-capture",
        )
        self.camera_thread.daemon=True
        self.camera_thread.start()
        rospy.loginfo(
            "Vision node ready: show_image=%s preprocess=%s record_video=%s "
            "camera_capture=continuous",
            self.show_image,
            yolo_preprocess_mode,
            self.record_video,
        )

    def start_callback(self,msg):
        enabled=bool(msg.data)
        if enabled == self.enable:
            return
        self.enable=enabled
        rospy.loginfo("Vision %s", "Enabled" if enabled else "Disabled")
        if enabled:
            with self.record_lock:
                self.recording_failed=False
            self.vision.reset_mission()
            # The background thread keeps the queue current.  Process its
            # newest complete frame immediately instead of touching cap here.
            self.last_processed_frame_seq=-1
        else:
            self.stop_recording("vision disabled")
            self.vision.reset_mission()

    @staticmethod
    def fourcc_name(value):
        try:
            code=int(value)
        except (TypeError,ValueError,OverflowError):
            return "unknown"
        text="".join(chr((code >> (8 * index)) & 0xFF) for index in range(4))
        return text if all(32 <= ord(char) <= 126 for char in text) else "unknown"

    def set_camera_ready(self,ready,force=False):
        ready=bool(ready)
        with self.camera_ready_lock:
            if not force and ready == self.camera_ready:
                return
            self.camera_ready=ready
        self.camera_ready_pub.publish(Bool(data=ready))
        rospy.loginfo("Camera stream %s", "ready" if ready else "not ready")

    def clear_latest_frame(self):
        with self.frame_lock:
            self.latest_frame=None
            self.latest_frame_time=None

    def default_gstreamer_pipeline(self):
        """Build a low-latency RKISP pipeline which returns BGR frames."""
        if isinstance(self.camera_id,int):
            device="/dev/video{}".format(self.camera_id)
        else:
            device=str(self.camera_id)
        pixel_format=self.camera_fourcc or "NV12"
        return (
            "v4l2src device={} io-mode=4 ! "
            "video/x-raw,format={},width={},height={},framerate={}/1 ! "
            "videoconvert ! video/x-raw,format=BGR ! "
            "appsink drop=true max-buffers=1 sync=false"
        ).format(
            device,
            pixel_format,
            self.camera_width,
            self.camera_height,
            max(1,int(round(self.camera_fps))),
        )

    def open_camera(self):
        self.camera_cycle_started_at=time.monotonic()
        open_started=self.camera_cycle_started_at
        if self.camera_backend == "gstreamer":
            pipeline=(
                self.camera_pipeline or self.default_gstreamer_pipeline()
            )
            rospy.loginfo("Opening camera with GStreamer: %s",pipeline)
            cap=cv2.VideoCapture(pipeline,cv2.CAP_GSTREAMER)
        else:
            cap=cv2.VideoCapture(self.camera_id,cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            rospy.logerr_throttle(
                2.0,
                "Cannot open camera %s with backend %s",
                self.camera_id,
                self.camera_backend,
            )
            return None

        if self.camera_backend == "v4l2":
            if self.camera_fourcc:
                accepted=cap.set(
                    cv2.CAP_PROP_FOURCC,
                    cv2.VideoWriter_fourcc(*self.camera_fourcc),
                )
                if not accepted:
                    rospy.logwarn(
                        "Camera rejected requested capture format %s; using "
                        "driver default",
                        self.camera_fourcc,
                    )
            cap.set(cv2.CAP_PROP_FRAME_WIDTH,self.camera_width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT,self.camera_height)
            cap.set(cv2.CAP_PROP_FPS,self.camera_fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE,self.camera_buffer)

        actual_width=int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height=int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps=float(cap.get(cv2.CAP_PROP_FPS))
        actual_fourcc=self.fourcc_name(cap.get(cv2.CAP_PROP_FOURCC))
        rospy.loginfo(
            "Camera opened: id=%s backend=%s requested=%dx%d@%.1f/%s "
            "actual=%dx%d@%.1f/%s open_time=%.3fs",
            self.camera_id,
            self.camera_backend,
            self.camera_width,
            self.camera_height,
            self.camera_fps,
            self.camera_fourcc or "auto",
            actual_width,
            actual_height,
            actual_fps,
            actual_fourcc,
            time.monotonic()-open_started,
        )
        if (actual_width > 0 and actual_height > 0 and
                (actual_width != self.camera_width or
                 actual_height != self.camera_height)):
            rospy.logwarn(
                "Camera resolution mismatch: controller calibration must "
                "match the actual frame coordinates"
            )
        return cap

    def camera_loop(self):
        failures=0
        while not rospy.is_shutdown() and not self.camera_stop.is_set():
            if self.cap is None:
                self.set_camera_ready(False)
                self.clear_latest_frame()
                self.cap=self.open_camera()
                if self.cap is None:
                    self.camera_stop.wait(self.camera_reconnect_delay)
                    continue
                failures=0

            ok,frame=self.cap.read()
            if not ok or frame is None or frame.size == 0:
                failures+=1
                self.set_camera_ready(False)
                rospy.logwarn_throttle(
                    1.0,
                    "Camera read failed (%d/%d)",
                    failures,
                    self.camera_failure_threshold,
                )
                if failures >= self.camera_failure_threshold:
                    rospy.logwarn(
                        "Camera failure threshold reached; reopening device"
                    )
                    self.cap.release()
                    self.cap=None
                    self.clear_latest_frame()
                    failures=0
                    self.camera_stop.wait(self.camera_reconnect_delay)
                continue

            failures=0
            now=time.monotonic()
            capture_time=now-self.camera_capture_latency_sec
            with self.frame_lock:
                self.latest_frame=frame
                self.latest_frame_time=capture_time
                self.latest_frame_seq+=1
            if not self.camera_ready:
                first_frame_time=(
                    now-self.camera_cycle_started_at
                    if self.camera_cycle_started_at is not None else 0.0
                )
                rospy.loginfo(
                    "Camera first frame ready after %.3fs",first_frame_time
                )
                self.set_camera_ready(True)

        cap=self.cap
        self.cap=None
        if cap is not None:
            cap.release()

    def get_latest_frame(self):
        now=time.monotonic()
        with self.frame_lock:
            frame=self.latest_frame
            frame_time=self.latest_frame_time
            frame_seq=self.latest_frame_seq
            if frame is not None:
                frame=frame.copy()
        if frame is None or frame_time is None:
            return None,None,None,None
        age=now-frame_time
        if age > self.camera_stale_timeout:
            self.set_camera_ready(False)
            return None,frame_seq,age,frame_time
        return frame,frame_seq,age,frame_time

    def refresh_camera_health(self):
        with self.frame_lock:
            frame_time=self.latest_frame_time
        if (frame_time is None or
                time.monotonic()-frame_time > self.camera_stale_timeout):
            self.set_camera_ready(False)

    @staticmethod
    def record_extension(codec):
        if codec.upper() in ("MJPG","XVID"):
            return ".avi"
        return ".mp4"

    def start_recording(self,frame):
        if not self.record_video or frame is None or frame.size == 0:
            return False
        with self.record_lock:
            if self.video_writer is not None:
                return True
            if self.recording_failed or not self.enable:
                return False

            try:
                os.makedirs(self.record_directory,exist_ok=True)
            except OSError as exc:
                rospy.logerr("Cannot create vision record directory: %s",exc)
                self.recording_failed=True
                return False

            height,width=frame.shape[:2]
            timestamp=datetime.datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )
            codecs=[self.record_codec]
            if self.record_codec.upper() != "MJPG":
                # MJPG/AVI is a broadly available fallback on embedded
                # OpenCV builds which do not include an MP4 encoder.
                codecs.append("MJPG")

            for codec in codecs:
                extension=self.record_extension(codec)
                filename="%s_%s%s" % (
                    self.record_prefix,timestamp,extension
                )
                path=os.path.join(self.record_directory,filename)
                writer=cv2.VideoWriter(
                    path,
                    cv2.VideoWriter_fourcc(*codec),
                    self.record_fps,
                    (width,height),
                )
                if writer.isOpened():
                    self.video_writer=writer
                    self.recording_path=path
                    self.recording_size=(width,height)
                    rospy.loginfo(
                        "Vision recording started: %s codec=%s fps=%.1f "
                        "size=%dx%d",
                        path,
                        codec,
                        self.record_fps,
                        width,
                        height,
                    )
                    return True
                writer.release()
                rospy.logwarn(
                    "Cannot open video writer with codec=%s path=%s",
                    codec,
                    path,
                )

            rospy.logerr("Vision recording disabled for this enable cycle")
            self.recording_failed=True
            return False

    def write_record_frame(self,frame):
        if not self.record_video or frame is None or frame.size == 0:
            return
        with self.record_lock:
            if not self.enable or not self.start_recording(frame):
                return
            height,width=frame.shape[:2]
            if (width,height) != self.recording_size:
                rospy.logerr(
                    "Vision recording frame size changed from %s to %s; "
                    "stopping current recording",
                    self.recording_size,
                    (width,height),
                )
                self.stop_recording("frame size changed")
                self.recording_failed=True
                return
            try:
                self.video_writer.write(frame)
            except Exception as exc:
                rospy.logerr("Vision recording write failed: %s",exc)
                self.stop_recording("write failed")
                self.recording_failed=True

    def stop_recording(self,reason):
        with self.record_lock:
            writer=self.video_writer
            path=self.recording_path
            self.video_writer=None
            self.recording_path=None
            self.recording_size=None
            if writer is not None:
                writer.release()
                rospy.loginfo(
                    "Vision recording saved: %s (%s)",path,reason
                )

    def normalized_observations(self,result):
        """Return all valid detections, with the steering target first."""
        raw=result.get("observations")
        if raw is None:
            raw=[]
            if result.get("found",False):
                raw.append(result)
        primary_key=None
        if result.get("found",False):
            primary_key=(
                int(result.get("number",-1)),
                float(result.get("dx",0.0)),
                float(result.get("dy",0.0)),
            )
        observations=[]
        for item in raw:
            try:
                dx=float(item["dx"])
                dy=float(item["dy"])
                number=int(item["number"])
                confidence=float(item["confidence"])
                requested_move=bool(item.get("move",True))
            except (KeyError,TypeError,ValueError,OverflowError):
                continue
            if (
                not all(math.isfinite(value) for value in (dx,dy,confidence))
                or number < 0
                or confidence <= self.multi_target_min_confidence
            ):
                continue
            is_primary=(
                primary_key is not None
                and number == primary_key[0]
                and abs(dx-primary_key[1]) < 1.0e-3
                and abs(dy-primary_key[2]) < 1.0e-3
            )
            observations.append({
                "dx":dx,
                "dy":dy,
                "number":number,
                "confidence":confidence,
                # Exactly one observation may steer during survey. All other
                # observations are still published and geolocated.
                "move":requested_move and is_primary,
            })

        if primary_key is not None and observations:
            observations.sort(key=lambda item:(
                0 if (
                    item["number"] == primary_key[0]
                    and abs(item["dx"]-primary_key[1]) < 1.0e-3
                    and abs(item["dy"]-primary_key[2]) < 1.0e-3
                ) else 1,
                -item["confidence"],
            ))
        else:
            observations.sort(
                key=lambda item:item["confidence"],reverse=True
            )
        return observations

    def publish_result(self,result,capture_time,frame_seq):
        publish_time=time.monotonic()
        observations=self.normalized_observations(result)
        primary=next(
            (item for item in observations if item["move"]),None
        )
        msg=VisionError()
        msg.detected=primary is not None
        msg.dx=0.0 if primary is None else primary["dx"]
        msg.dy=0.0 if primary is None else primary["dy"]
        msg.number=-1 if primary is None else primary["number"]
        msg.confidence=0.0 if primary is None else primary["confidence"]
        msg.move=False if primary is None else primary["move"]
        self.pub.publish(msg)

        sync_msg=Float64MultiArray()
        payload=[
            self.SYNC_PROTOCOL_VERSION,
            float(capture_time),
            float(frame_seq),
            float(publish_time),
            float(len(observations)),
        ]
        for observation in observations:
            payload.extend([
                observation["dx"],
                observation["dy"],
                float(observation["number"]),
                observation["confidence"],
                1.0 if observation["move"] else 0.0,
            ])
        sync_msg.data=payload
        self.sync_pub.publish(sync_msg)
        return observations

    def publish_invalid(self,capture_time=None,frame_seq=-1):
        if capture_time is None:
            capture_time=time.monotonic()
        self.publish_result({
            "found":False,
            "dx":0.0,
            "dy":0.0,
            "number":-1,
            "confidence":0.0,
            "move":False,
        },capture_time,frame_seq)

    def run(self):
        rate=rospy.Rate(self.loop_rate)
        try:
            while not rospy.is_shutdown():
                if not self.enable:
                    # Camera capture continues in its own thread.  Inference,
                    # result publication and recording remain disabled here.
                    self.refresh_camera_health()
                    rate.sleep()
                    continue

                frame,frame_seq,frame_age,capture_time=self.get_latest_frame()
                if frame is None:
                    if frame_age is None:
                        detail="no frame received yet"
                    else:
                        detail="newest frame is %.2fs old" % frame_age
                    rospy.logwarn_throttle(
                        1.0,"Camera frame unavailable: %s",detail
                    )
                    self.publish_invalid()
                    rate.sleep()
                    continue
                if frame_seq == self.last_processed_frame_seq:
                    rate.sleep()
                    continue
                self.last_processed_frame_seq=frame_seq

                try:
                    result=self.vision.detect(frame)
                except Exception as exc:
                    rospy.logerr_throttle(1.0,"Vision inference failed: %s",exc)
                    if self.enable:
                        self.publish_invalid(capture_time,frame_seq)
                    # Preserve a continuous diagnostic record even when the
                    # detector fails on an otherwise valid camera frame.
                    self.write_record_frame(frame)
                    rate.sleep()
                    continue

                # /vision/start may have changed while inference was running.
                # Do not publish a late result outside the visual segment.
                if not self.enable:
                    rate.sleep()
                    continue
                observations=self.publish_result(
                    result,capture_time,frame_seq
                )
                record_frame=(
                    result["image"] if observations else frame
                )
                self.write_record_frame(record_frame)
                if observations:
                    rospy.loginfo_throttle(
                        0.5,
                        "MULTI frame=%d count=%d targets=%s",
                        frame_seq,
                        len(observations),
                        ", ".join(
                            "%02d@%.3f(%.1f,%.1f)" % (
                                item["number"],item["confidence"],
                                item["dx"],item["dy"]
                            ) for item in observations
                        ),
                    )

                if self.show_image:
                    cv2.imshow("Vision",record_frame)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        rospy.signal_shutdown("Vision window closed")
                        break
                rate.sleep()
        finally:
            self.shutdown()

    def shutdown(self):
        with self.shutdown_lock:
            if self.shutdown_started:
                return
            self.shutdown_started=True

        self.enable=False
        self.stop_recording("node shutdown")
        self.set_camera_ready(False)
        self.camera_stop.set()
        camera_thread=getattr(self,"camera_thread",None)
        if (camera_thread is not None and camera_thread.is_alive() and
                camera_thread is not threading.current_thread()):
            # V4L2 select() can take several seconds to return after a device
            # fault.  Allow it to unwind before releasing shared resources.
            camera_thread.join(timeout=12.0)
            if camera_thread.is_alive():
                rospy.logwarn(
                    "Camera capture thread did not stop before shutdown"
                )
        vision=getattr(self,"vision",None)
        if vision is not None:
            vision.close()
            self.vision=None
        if camera_thread is None or not camera_thread.is_alive():
            cap=getattr(self,"cap",None)
            if cap is not None:
                cap.release()
                self.cap=None
        if self.show_image:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        VisionNode().run()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        # Do not hide the original line and call stack if ROS logging itself
        # is the component that failed during initialization.
        traceback.print_exc()
        try:
            rospy.logfatal("Vision node initialization failed: %s",exc)
        except Exception:
            pass
        raise SystemExit(1)
