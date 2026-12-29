//! # sensorless — `#![no_std]` sensorless bench tuning command parser
//!
//! Decodes compact single-letter ASCII tuning commands used during sensorless
//! observer bring-up so firmware runners never duplicate parsing logic inline.

use crate::parse_f32;

/// Parsed sensorless bench tuning command.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SensorlessCmd<'a> {
    /// Disarm motor (`s` / `S`).
    Stop,
    /// Set I/f q-axis current in amps (`I<amps>`).
    SetIq(f32),
    /// Set I/f d-axis current in amps (`D<amps>`).
    SetId(f32),
    /// Set open-loop ramp acceleration in elec rad/s² (`C<accel>`).
    SetAccel(f32),
    /// Set voltage limit in volts (`V<volts>`).
    SetVoltageLimit(f32),
    /// Set assumed supply bus voltage in volts (`U<volts>`).
    SetVbus(f32),
    /// Set observer effective resistance in ohms (`R<ohm>`).
    SetResistance(f32),
    /// Set Ortega observer gain gamma (`G<gamma>`).
    SetGamma(f32),
    /// Set minimum electrical velocity for PLL lock in rad/s (`L<rad_s>`).
    SetMinLock(f32),
    /// Set observer PLL proportional gain (`P<kp>`).
    SetPllKp(f32),
    /// Set observer PLL integral gain (`K<ki>`).
    SetPllKi(f32),
    /// Set q-axis inductance in microhenries (`Q<uH>`).
    SetLqMicroH(f32),
    /// Set permanent magnet flux linkage in milliwebers (`M<mWb>`).
    SetFluxLinkageMilliWb(f32),
    /// Set direction sign (`W<sign>`, `0` enables auto encoder diagnostic).
    SetDirectionSign(f32),
    /// Enable/disable BEMF crosscheck (`B<0|1>`).
    SetBemfCrosscheck(bool),
    /// Set BEMF PLL gain (`b<gain>`).
    SetBemfPllGain(f32),
    /// Enable/disable BEMF SVPWM feedforward (`Y<0|1>`).
    SetBemfSvpwm(bool),
    /// Set BEMF velocity fusion gain (`v<gain>`).
    SetBemfVelFusionGain(f32),
    /// Set dead-time compensation voltage in volts (`x<volts>`).
    SetDeadTimeV(f32),
    /// Set encoder electrical zero offset in degrees (`o<deg>`).
    SetEncZeroDeg(f32),
    /// Unrecognized or sweep/diagnostic command to be handled by caller.
    Other { code: u8, arg: &'a str },
}

/// Parse one trimmed ASCII line into a [`SensorlessCmd`], returning `None` for
/// empty lines or known tuning opcodes with invalid numeric arguments.
pub fn parse_sensorless_cmd(line: &str) -> Option<SensorlessCmd<'_>> {
    let t = line.trim();
    if t.is_empty() {
        return None;
    }
    let code = t.as_bytes()[0];
    let arg = t[1..].trim();
    match code {
        b's' | b'S' => Some(SensorlessCmd::Stop),
        b'I' => parse_f32(arg).ok().map(SensorlessCmd::SetIq),
        b'D' => parse_f32(arg).ok().map(SensorlessCmd::SetId),
        b'C' => parse_f32(arg).ok().map(SensorlessCmd::SetAccel),
        b'V' => parse_f32(arg).ok().map(SensorlessCmd::SetVoltageLimit),
        b'U' => parse_f32(arg).ok().map(SensorlessCmd::SetVbus),
        b'R' => parse_f32(arg).ok().map(SensorlessCmd::SetResistance),
        b'G' => parse_f32(arg).ok().map(SensorlessCmd::SetGamma),
        b'L' => parse_f32(arg).ok().map(SensorlessCmd::SetMinLock),
        b'P' => parse_f32(arg).ok().map(SensorlessCmd::SetPllKp),
        b'K' => parse_f32(arg).ok().map(SensorlessCmd::SetPllKi),
        b'Q' => parse_f32(arg).ok().map(SensorlessCmd::SetLqMicroH),
        b'M' => parse_f32(arg).ok().map(SensorlessCmd::SetFluxLinkageMilliWb),
        b'W' => parse_f32(arg).ok().map(SensorlessCmd::SetDirectionSign),
        b'B' => parse_f32(arg).ok().map(|v| SensorlessCmd::SetBemfCrosscheck(v > 0.5)),
        b'b' => parse_f32(arg).ok().map(SensorlessCmd::SetBemfPllGain),
        b'Y' => parse_f32(arg).ok().map(|v| SensorlessCmd::SetBemfSvpwm(v > 0.5)),
        b'v' => parse_f32(arg).ok().map(SensorlessCmd::SetBemfVelFusionGain),
        b'x' => parse_f32(arg).ok().map(SensorlessCmd::SetDeadTimeV),
        b'o' => parse_f32(arg).ok().map(SensorlessCmd::SetEncZeroDeg),
        _ => Some(SensorlessCmd::Other { code, arg }),
    }
}

/// Mutable runner parameters updated by [`apply_sensorless_cmd`].
#[cfg(feature = "barefoc")]
#[derive(Clone, Copy, Debug)]
pub struct SensorlessRunnerParams {
    pub armed: bool,
    pub voltage_limit: f32,
    pub supply_voltage: f32,
    pub dir_sign: f32,
    pub dir_sign_auto: bool,
    pub enc_zero_el: f32,
}

/// Outcome returned by [`apply_sensorless_cmd`] describing any side-effect or
/// unrecognised diagnostic opcode to be executed by the caller.
#[cfg(feature = "barefoc")]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SensorlessCmdAction<'a> {
    /// Setter was applied; caller should optionally log `(label, value)`.
    Applied { label: &'static str, value: i32 },
    /// `Stop` was requested; caller must disable the gate driver.
    Disarm,
    /// Direction auto-detection was re-enabled.
    DirAuto,
    /// Diagnostic opcode (`J`, `Z`, `H`, `F`, `T`, `A`, `E`, ...) to dispatch.
    Other { code: u8, arg: &'a str },
}

/// Apply any tuning/stop [`SensorlessCmd`] to `sensorless` and `params` with
/// identical clamping and bounds checking across all boards.
#[cfg(feature = "barefoc")]
pub fn apply_sensorless_cmd<'a>(
    cmd: SensorlessCmd<'a>,
    sensorless: &mut barefoc_core::motor::UniversalSensorless,
    params: &mut SensorlessRunnerParams,
) -> SensorlessCmdAction<'a> {
    match cmd {
        SensorlessCmd::Stop => {
            params.armed = false;
            SensorlessCmdAction::Disarm
        }
        SensorlessCmd::SetIq(v) => {
            sensorless.iq_if_amps = v.clamp(0.0, 3.5);
            SensorlessCmdAction::Applied {
                label: "iq_if_mA",
                value: (sensorless.iq_if_amps * 1000.0) as i32,
            }
        }
        SensorlessCmd::SetId(v) => {
            sensorless.id_if_amps = v.clamp(0.0, 2.5);
            SensorlessCmdAction::Applied {
                label: "id_if_mA",
                value: (sensorless.id_if_amps * 1000.0) as i32,
            }
        }
        SensorlessCmd::SetAccel(v) => {
            sensorless.ramp_accel_elec_rad_s2 = v.clamp(0.5, 500.0);
            SensorlessCmdAction::Applied {
                label: "accel_rad_s2",
                value: sensorless.ramp_accel_elec_rad_s2 as i32,
            }
        }
        SensorlessCmd::SetVoltageLimit(v) => {
            params.voltage_limit = v.clamp(0.2, 12.0);
            SensorlessCmdAction::Applied {
                label: "vlim_mV",
                value: (params.voltage_limit * 1000.0) as i32,
            }
        }
        SensorlessCmd::SetVbus(v) => {
            params.supply_voltage = v.clamp(3.0, 24.0);
            SensorlessCmdAction::Applied {
                label: "vbus_mV",
                value: (params.supply_voltage * 1000.0) as i32,
            }
        }
        SensorlessCmd::SetResistance(v) => {
            sensorless.ortega.set_r_eff(v);
            SensorlessCmdAction::Applied {
                label: "r_eff_mOhm",
                value: (sensorless.ortega.config().r_eff_ohm * 1000.0) as i32,
            }
        }
        SensorlessCmd::SetGamma(v) => {
            sensorless.ortega.config.gamma = v;
            SensorlessCmdAction::Applied {
                label: "gamma",
                value: sensorless.ortega.config().gamma as i32,
            }
        }
        SensorlessCmd::SetMinLock(v) => {
            sensorless.ortega.config.min_lock_elec_vel_rad_s = v.max(0.0);
            SensorlessCmdAction::Applied {
                label: "min_lock_rad_s",
                value: sensorless.ortega.config().min_lock_elec_vel_rad_s as i32,
            }
        }
        SensorlessCmd::SetPllKp(v) => {
            sensorless.ortega.config.pll_kp = v;
            SensorlessCmdAction::Applied {
                label: "pll_kp",
                value: sensorless.ortega.config().pll_kp as i32,
            }
        }
        SensorlessCmd::SetPllKi(v) => {
            sensorless.ortega.config.pll_ki = v;
            SensorlessCmdAction::Applied {
                label: "pll_ki",
                value: sensorless.ortega.config().pll_ki as i32,
            }
        }
        SensorlessCmd::SetLqMicroH(v) => {
            sensorless.ortega.config.l_q_h = (v * 1.0e-6).max(0.0);
            SensorlessCmdAction::Applied {
                label: "l_q_uH",
                value: (sensorless.ortega.config.l_q_h * 1.0e6) as i32,
            }
        }
        SensorlessCmd::SetFluxLinkageMilliWb(v) => {
            sensorless.ortega.config.lambda_m_wb = (v * 1.0e-3).max(1.0e-6);
            SensorlessCmdAction::Applied {
                label: "lambda_m_uWb",
                value: (sensorless.ortega.config.lambda_m_wb * 1.0e6) as i32,
            }
        }
        SensorlessCmd::SetDirectionSign(v) => {
            if v == 0.0 {
                params.dir_sign_auto = true;
                SensorlessCmdAction::DirAuto
            } else {
                params.dir_sign_auto = false;
                sensorless.set_direction_sign(v);
                params.dir_sign = sensorless.direction_sign;
                SensorlessCmdAction::Applied {
                    label: "dir_sign",
                    value: params.dir_sign as i32,
                }
            }
        }
        SensorlessCmd::SetBemfCrosscheck(en) => {
            sensorless.ortega.config.bemf_crosscheck_enabled = en;
            SensorlessCmdAction::Applied {
                label: "bemf_crosscheck",
                value: en as i32,
            }
        }
        SensorlessCmd::SetBemfPllGain(v) => {
            sensorless.ortega.config.bemf_pll_gain = v.max(0.0);
            SensorlessCmdAction::Applied {
                label: "bemf_pll_gain",
                value: sensorless.ortega.config.bemf_pll_gain as i32,
            }
        }
        SensorlessCmd::SetBemfSvpwm(en) => {
            sensorless.ortega.config.bemf_svpwm_enabled = en;
            SensorlessCmdAction::Applied {
                label: "bemf_svpwm_feed",
                value: en as i32,
            }
        }
        SensorlessCmd::SetBemfVelFusionGain(v) => {
            sensorless.ortega.config.bemf_vel_fusion_gain = v.max(0.0);
            SensorlessCmdAction::Applied {
                label: "bemf_vel_fusion_gain",
                value: sensorless.ortega.config.bemf_vel_fusion_gain as i32,
            }
        }
        SensorlessCmd::SetDeadTimeV(v) => {
            sensorless.ortega.config.v_dead_v = v.clamp(0.0, 1.0);
            SensorlessCmdAction::Applied {
                label: "v_dead_mV",
                value: (sensorless.ortega.config.v_dead_v * 1000.0) as i32,
            }
        }
        SensorlessCmd::SetEncZeroDeg(v) => {
            params.enc_zero_el = barefoc_core::math::normalize_angle(v.to_radians());
            SensorlessCmdAction::Applied {
                label: "enc_zero_el",
                value: params.enc_zero_el.to_degrees() as i32,
            }
        }
        SensorlessCmd::Other { code, arg } => SensorlessCmdAction::Other { code, arg },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_sensorless_tuning_commands() {
        assert_eq!(parse_sensorless_cmd(""), None);
        assert_eq!(parse_sensorless_cmd("  s  "), Some(SensorlessCmd::Stop));
        assert_eq!(parse_sensorless_cmd("S"), Some(SensorlessCmd::Stop));
        assert_eq!(parse_sensorless_cmd("I1.4"), Some(SensorlessCmd::SetIq(1.4)));
        assert_eq!(parse_sensorless_cmd("D 0.8"), Some(SensorlessCmd::SetId(0.8)));
        assert_eq!(parse_sensorless_cmd("C12.5"), Some(SensorlessCmd::SetAccel(12.5)));
        assert_eq!(parse_sensorless_cmd("V3.5"), Some(SensorlessCmd::SetVoltageLimit(3.5)));
        assert_eq!(parse_sensorless_cmd("U12"), Some(SensorlessCmd::SetVbus(12.0)));
        assert_eq!(parse_sensorless_cmd("R0.55"), Some(SensorlessCmd::SetResistance(0.55)));
        assert_eq!(parse_sensorless_cmd("G100"), Some(SensorlessCmd::SetGamma(100.0)));
        assert_eq!(parse_sensorless_cmd("L20"), Some(SensorlessCmd::SetMinLock(20.0)));
        assert_eq!(parse_sensorless_cmd("P15"), Some(SensorlessCmd::SetPllKp(15.0)));
        assert_eq!(parse_sensorless_cmd("K50"), Some(SensorlessCmd::SetPllKi(50.0)));
        assert_eq!(parse_sensorless_cmd("Q18"), Some(SensorlessCmd::SetLqMicroH(18.0)));
        assert_eq!(parse_sensorless_cmd("M0.4"), Some(SensorlessCmd::SetFluxLinkageMilliWb(0.4)));
        assert_eq!(parse_sensorless_cmd("W0"), Some(SensorlessCmd::SetDirectionSign(0.0)));
        assert_eq!(parse_sensorless_cmd("B1"), Some(SensorlessCmd::SetBemfCrosscheck(true)));
        assert_eq!(parse_sensorless_cmd("b2.5"), Some(SensorlessCmd::SetBemfPllGain(2.5)));
        assert_eq!(parse_sensorless_cmd("Y0"), Some(SensorlessCmd::SetBemfSvpwm(false)));
        assert_eq!(parse_sensorless_cmd("v1.2"), Some(SensorlessCmd::SetBemfVelFusionGain(1.2)));
        assert_eq!(parse_sensorless_cmd("x0.15"), Some(SensorlessCmd::SetDeadTimeV(0.15)));
        assert_eq!(parse_sensorless_cmd("o45"), Some(SensorlessCmd::SetEncZeroDeg(45.0)));
        assert_eq!(parse_sensorless_cmd("Ibad"), None);
        assert_eq!(
            parse_sensorless_cmd("E100,2"),
            Some(SensorlessCmd::Other {
                code: b'E',
                arg: "100,2"
            })
        );
    }
}
