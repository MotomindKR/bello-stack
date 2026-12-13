pub const MAX_MOTOR_ID: u8 = 127;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelHardware {
    pub no_load_speed_rpm: f64,
    pub rated_voltage: f64,
    pub peak_phase_current: f64,
    pub corner_speed_rpm: f64,
    pub armature_kg_m2: f64,
    pub damping_nm_s_per_rad: f64,
    pub friction_nm: f64,
    pub command_delay_seconds: f64,
}

impl ModelHardware {
    /// Zero-speed output torque on the line from the T-N corner to no-load speed.
    pub fn stall_torque(&self, peak_torque: f64) -> f64 {
        peak_torque * self.no_load_speed_rpm / (self.no_load_speed_rpm - self.corner_speed_rpm)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelLimits {
    pub position_min: f64,
    pub position_max: f64,
    pub velocity_min: f64,
    pub velocity_max: f64,
    pub torque_min: f64,
    pub torque_max: f64,
    pub kp_min: f64,
    pub kp_max: f64,
    pub kd_min: f64,
    pub kd_max: f64,
    pub hardware: Option<ModelHardware>,
}

include!(concat!(env!("OUT_DIR"), "/model_catalog.rs"));

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorParams {
    pub position_min: f64,
    pub position_max: f64,
    pub velocity_min: f64,
    pub velocity_max: f64,
    pub torque_min: f64,
    pub torque_max: f64,
    pub kp_min: f64,
    pub kp_max: f64,
    pub kd_min: f64,
    pub kd_max: f64,
    pub direction: i8,
}

impl MotorParams {
    pub fn for_model(model: &str, direction: i8) -> Option<Self> {
        if !matches!(direction, -1 | 1) {
            return None;
        }
        let limits = model_limits(model)?;
        Some(Self {
            position_min: limits.position_min,
            position_max: limits.position_max,
            velocity_min: limits.velocity_min,
            velocity_max: limits.velocity_max,
            torque_min: limits.torque_min,
            torque_max: limits.torque_max,
            kp_min: limits.kp_min,
            kp_max: limits.kp_max,
            kd_min: limits.kd_min,
            kd_max: limits.kd_max,
            direction,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generated_catalog_contains_every_supported_model() {
        assert_eq!(
            MODEL_NAMES,
            [
                "RS_00", "RS_01", "RS_02", "RS_03", "RS_04", "RS_05", "RS_06", "RS_10P",
            ]
        );
        assert_eq!(model_limits("RS_04").unwrap().torque_max, 120.0);
        assert_eq!(
            model_limits("RS_04")
                .unwrap()
                .hardware
                .unwrap()
                .peak_phase_current,
            90.0
        );
        let rs04 = model_limits("RS_04").unwrap().hardware.unwrap();
        assert!((rs04.stall_torque(120.0) - 120.0 * 200.0 / 105.0).abs() < 1e-12);
        for model in MODEL_NAMES {
            assert!(model_limits(model).unwrap().hardware.is_some());
        }
        assert!(model_limits("unknown").is_none());
        for model in MODEL_NAMES {
            let legacy = model.replace("RS_", "ROBSTRIDE_");
            assert!(model_limits(&legacy).is_none());
            let limits = model_limits(model).unwrap();
            assert_eq!(limits.kp_min, 0.0);
            assert_eq!(limits.kd_min, 0.0);
        }
    }
}
