import Foundation

/// Decoded GET /api/state (schema 1). Every field is optional because the Pi sends
/// null for anything it does not have, and newer schemas may add or drop keys.
struct ApexState: Decodable, Equatable {
    struct Meta: Decodable, Equatable {
        var schema: Int?
        var time_unix: Double?
        var uptime_s: Double?
    }
    struct Robot: Decodable, Equatable {
        var all_homed: Bool?
        var standing: Bool?
        var walking: Bool?
        var steering_deg: Double?
        // Newer Pi only; nil on an older one.
        var manual_hold: Bool?
        var reidentifying: Bool?
        var client_age_s: Double?
    }
    struct Side: Decodable, Equatable {
        var right: Double?
        var left: Double?
    }
    struct Currents: Decodable, Equatable {
        var roll: Side?
        var pitch: Side?
        var knee: Side?
    }
    /// Roll / pitch / knee in degrees.
    struct Joints: Decodable, Equatable {
        var roll: Double?
        var pitch: Double?
        var knee: Double?
    }
    struct StateLeg: Decodable, Equatable {
        var name: String?
        var index: Int?
        var homed: Bool?
        var deactivated: Bool?
        var currents_ma: Currents?
        // Diagnostics. Missing (nil) from a Pi that predates them. Numbers are
        // decoded as Double so an integer or a float from the Pi both work.
        var link_age_ms: Double?
        var firmware: Double?
        var firmware_ok: Bool?
        var angles_deg: Joints?
        var tracking_error_deg: Joints?
        var encoder_errors: Double?
    }
    struct Subsystems: Decodable, Equatable {
        var imu: Bool?
        var gps: Bool?
        var compass: Bool?
        var power: Bool?
        var camera: Bool?
        var audio: Bool?
        var tof: Bool?
        var gamepad: Bool?
    }
    struct Health: Decodable, Equatable {
        var ok: Bool?
        var offline: [String]?
        var subsystems: Subsystems?
    }
    struct GPS: Decodable, Equatable {
        var fix: Bool?
        var satellites: Int?
        var lat: Double?
        var lon: Double?
        var heading_deg: Double?
        var compass_point: String?
        /// Horizontal dilution of precision; lower is better. Newer Pi only.
        var hdop: Double?
    }
    struct Power: Decodable, Equatable {
        var valid: Bool?
        var rail_5v_amps: Double?
        var rail_5v_volts: Double?
        var rail_5v_watts: Double?
        /// Battery pack volts from the leg Picos' VBAT readings. nil = no data.
        var pack_volts: Double?
    }
    struct Navigation: Decodable, Equatable {
        var autonomous: Bool?
        var paused: Bool?
        var waypoint_index: Int?
        var waypoint_total: Int?
        var route_complete: Bool?
        /// Meters to the waypoint being driven to. Newer Pi only.
        var distance_to_waypoint_m: Double?
    }
    struct Avoidance: Decodable, Equatable {
        var available: Bool?
        var enabled: Bool?
        var state: String?
        var steer_deg: Double?
        var stride_pct: Double?
        /// Depth model time per frame, ms. Newer Pi only.
        var inference_ms: Double?
    }
    struct Camera: Decodable, Equatable {
        var frame_age_s: Double?
        var live: Bool?
    }
    // The groups below come from a newer Pi only; an older one leaves them nil.
    struct IMU: Decodable, Equatable {
        var valid: Bool?
        var roll_deg: Double?
        var pitch_deg: Double?
    }
    struct PiHealth: Decodable, Equatable {
        var cpu_temp_c: Double?
        var throttle_flags: Double?
        var under_voltage_now: Bool?
        var freq_capped_now: Bool?
        var throttled_now: Bool?
        var soft_temp_limit_now: Bool?
        var under_voltage_since_boot: Bool?
        var throttled_since_boot: Bool?
    }
    /// One STALL / CONTACT / ABORTED report. kind is "stall", "contact" or "aborted".
    struct LogEvent: Decodable, Equatable {
        var time_unix: Double?
        var kind: String?
        var leg: String?
        var joint: String?
    }

    var meta: Meta?
    var robot: Robot?
    var legs: [StateLeg]?
    var health: Health?
    var gps: GPS?
    var power: Power?
    var navigation: Navigation?
    var avoidance: Avoidance?
    var camera: Camera?
    var imu: IMU?
    var pico_firmware_expected: Double?
    var pi: PiHealth?
    var events: [LogEvent]?
}
