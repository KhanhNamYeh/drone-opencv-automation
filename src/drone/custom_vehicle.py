import time

import dronekit
from pymavlink.dialects.v10 import ardupilotmega


class Custom_DroneKit_Vehicle(dronekit.Vehicle):
    def __init__(self, *args):
        super(Custom_DroneKit_Vehicle, self).__init__(*args)

        self._ekf_predposhorizrel = False
        self._rangefinder_distance_m = None
        self._optical_flow_quality = None
        self._local_position_ned = None
        self._optical_flow_sample = None
        self._optical_flow_samples_by_type = {}

        # ---------------- EKF STATUS ----------------
        @self.on_message('EKF_STATUS_REPORT')
        def ekf_listener(self, name, m):
            self._ekf_predposhorizrel = (
                m.flags & ardupilotmega.EKF_PRED_POS_HORIZ_REL
            ) > 0

            self.notify_attribute_listeners(
                'is_armable', self.is_armable, cache=False
            )

        # ---------------- DISTANCE SENSOR ----------------
        @self.on_message('DISTANCE_SENSOR')
        def distance_sensor_listener(self, name, m):
            try:
                self._rangefinder_distance_m = m.current_distance / 100.0
            except Exception:
                self._rangefinder_distance_m = None

            self.notify_attribute_listeners(
                'is_armable', self.is_armable, cache=False
            )

        # ---------------- LOCAL POSITION ----------------
        @self.on_message('LOCAL_POSITION_NED')
        def local_position_ned_listener(self, name, m):
            self._local_position_ned = self._sample_from_message(
                "LOCAL_POSITION_NED",
                m,
                ("time_boot_ms", "x", "y", "z", "vx", "vy", "vz"),
            )

        # ---------------- OPTICAL FLOW ----------------
        @self.on_message('OPTICAL_FLOW')
        def optical_flow_listener(self, name, m):
            self._set_optical_flow_sample(
                "OPTICAL_FLOW",
                m,
                (
                    "time_usec",
                    "sensor_id",
                    "flow_x",
                    "flow_y",
                    "flow_comp_m_x",
                    "flow_comp_m_y",
                    "quality",
                    "ground_distance",
                    "flow_rate_x",
                    "flow_rate_y",
                ),
            )

        @self.on_message('OPTICAL_FLOW_RAD')
        def optical_flow_rad_listener(self, name, m):
            self._set_optical_flow_sample(
                "OPTICAL_FLOW_RAD",
                m,
                (
                    "time_usec",
                    "sensor_id",
                    "integration_time_us",
                    "integrated_x",
                    "integrated_y",
                    "integrated_xgyro",
                    "integrated_ygyro",
                    "integrated_zgyro",
                    "temperature",
                    "quality",
                    "time_delta_distance_us",
                    "distance",
                ),
            )

    def _get_range_m(self):
        """
        Preferred source:
        1. DISTANCE_SENSOR parsed by our listener
        Fallback:
        2. DroneKit's built-in rangefinder.distance
        """
        if self._rangefinder_distance_m is not None:
            return self._rangefinder_distance_m

        try:
            if self.rangefinder is not None and self.rangefinder.distance is not None:
                return float(self.rangefinder.distance)
        except Exception:
            pass

        return None

    def _set_optical_flow_quality(self, quality):
        try:
            self._optical_flow_quality = int(quality)
        except Exception:
            self._optical_flow_quality = None

    def _sample_from_message(self, message_type, message, fields):
        sample = {
            "message_type": message_type,
            "received_at_s": time.time(),
            "received_monotonic_s": time.monotonic(),
        }
        for field in fields:
            sample[field] = getattr(message, field, None)
        return sample

    def _sample_with_age(self, sample):
        if sample is None:
            return None

        result = dict(sample)
        received_monotonic_s = result.get("received_monotonic_s")
        try:
            result["age_s"] = max(0.0, time.monotonic() - float(received_monotonic_s))
        except (TypeError, ValueError):
            result["age_s"] = None
        return result

    def _set_optical_flow_sample(self, message_type, message, fields):
        sample = self._sample_from_message(message_type, message, fields)
        self._set_optical_flow_quality(sample.get("quality"))
        self._optical_flow_sample = sample
        self._optical_flow_samples_by_type[message_type] = sample

    @property
    def rangefinder_distance(self):
        """
        Expose a clean custom rangefinder property for newer Vehicle code.
        Returns the best available distance in meters.
        """
        return self._get_range_m()

    @property
    def optical_flow_quality(self):
        """Latest optical-flow quality value, or None if unavailable."""
        return self._optical_flow_quality

    @property
    def local_position_ned(self):
        """Latest LOCAL_POSITION_NED sample with receive freshness metadata."""
        return self._sample_with_age(self._local_position_ned)

    @property
    def optical_flow_sample(self):
        """Latest optical-flow sample with receive freshness metadata."""
        latest = self._sample_with_age(self._optical_flow_sample)
        if latest is None:
            return None

        by_type = {}
        for message_type, sample in self._optical_flow_samples_by_type.items():
            by_type[message_type] = self._sample_with_age(sample)
        latest["by_type"] = by_type
        return latest

    @property
    def is_armable(self):
        """
        Custom armable logic for non-GPS indoor use.
        Requires:
        - not INITIALISING
        - valid rangefinder
        - (ALTHOLD mode for safe position-hold) OR (EKF relative horizontal prediction available)
        
        ALTHOLD mode automatically activates EKF position hold, so arming there is allowed by this custom logic.
        Other modes must wait for EKF readiness.
        """
        mode_name = getattr(self.mode, 'name', str(self.mode))
        rng = self._get_range_m()
        
        
        
        althold_or_loiter_or_ekf_ready = (
            mode_name in ('ALTHOLD', 'LOITER') or
            self._ekf_predposhorizrel
        )

        return (
            mode_name != 'INITIALISING'
            and rng is not None
            and althold_or_loiter_or_ekf_ready
        )
