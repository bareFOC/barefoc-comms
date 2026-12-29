//! Hardware-agnostic MultiBus staging buffer for I2C sensor proxy commands.
//!
//! Extracted from `bareFOC/src/runners/comms.rs` so register-to-request framing
//! lives in `barefoc-multibus` with host `cargo test` coverage.

use barefoc_core::{
    SensorProxyRequest, SENSOR_PROXY_BUS_I2C, SENSOR_PROXY_CMD_NONE, SENSOR_PROXY_CMD_READ,
    SENSOR_PROXY_CMD_TRANSFER, SENSOR_PROXY_CMD_WRITE, SENSOR_PROXY_MAX_LEN,
};

/// Maximum payload length exposed through the compact MultiBus `I2C_PROXY_DATA` window.
pub const I2C_PROXY_WINDOW_LEN: usize = 8;

/// Accumulates MultiBus writes to `REG_I2C_PROXY_{ADDR,LEN,REG,DATA}` and builds
/// a [`SensorProxyRequest`] when `REG_I2C_PROXY_CMD` is written.
#[derive(Clone, Copy, Debug, Default)]
pub struct I2cProxyStaging {
    /// 7-bit I2C target address.
    pub addr7: u8,
    /// Payload/read length clamped to [`I2C_PROXY_WINDOW_LEN`].
    pub len: u8,
    /// Register byte prefixed for `TRANSFER` and `WRITE` commands.
    pub reg: u8,
    /// Staged TX payload window.
    pub tx: [u8; I2C_PROXY_WINDOW_LEN],
}

impl I2cProxyStaging {
    /// Create a zeroed proxy staging buffer.
    pub const fn new() -> Self {
        Self {
            addr7: 0,
            len: 0,
            reg: 0,
            tx: [0u8; I2C_PROXY_WINDOW_LEN],
        }
    }

    /// Store the 7-bit masked target address.
    pub fn set_addr(&mut self, raw_addr: u8) -> u8 {
        self.addr7 = raw_addr & 0x7F;
        self.addr7
    }

    /// Store the transfer length clamped to [`I2C_PROXY_WINDOW_LEN`].
    pub fn set_len(&mut self, raw_len: u8) {
        self.len = raw_len.min(I2C_PROXY_WINDOW_LEN as u8);
    }

    /// Store the target register byte.
    pub fn set_reg(&mut self, reg: u8) {
        self.reg = reg;
    }

    /// Copy bytes into the TX staging window starting at `start`.
    pub fn write_data(&mut self, start: usize, bytes: &[u8]) {
        for (i, &val) in bytes.iter().enumerate() {
            if let Some(dst) = self.tx.get_mut(start + i) {
                *dst = val;
            }
        }
    }

    /// Build a [`SensorProxyRequest`] for `cmd`, returning `None` if `cmd` is
    /// [`SENSOR_PROXY_CMD_NONE`].
    pub fn build_request(&self, cmd: u8) -> Option<SensorProxyRequest> {
        if cmd == SENSOR_PROXY_CMD_NONE {
            return None;
        }
        let len = self.len.min(I2C_PROXY_WINDOW_LEN as u8);
        let mut data = [0u8; SENSOR_PROXY_MAX_LEN];
        let (tx_len, rx_len) = match cmd {
            SENSOR_PROXY_CMD_TRANSFER => {
                data[0] = self.reg;
                (1u8, len)
            }
            SENSOR_PROXY_CMD_WRITE => {
                data[0] = self.reg;
                let n = len as usize;
                data[1..1 + n].copy_from_slice(&self.tx[..n]);
                (1u8 + len, 0u8)
            }
            SENSOR_PROXY_CMD_READ => (0u8, len),
            _ => (0u8, 0u8),
        };
        Some(SensorProxyRequest {
            bus: SENSOR_PROXY_BUS_I2C,
            target: self.addr7,
            tx_len,
            rx_len,
            cmd,
            data,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_transfer_write_and_read_requests() {
        let mut p = I2cProxyStaging::new();
        assert_eq!(p.set_addr(0xB5), 0x35);
        p.set_len(20); // clamped to 8
        assert_eq!(p.len, 8);
        p.set_len(2);
        p.set_reg(0x12);
        p.write_data(0, &[0xAA, 0xBB]);

        assert!(p.build_request(SENSOR_PROXY_CMD_NONE).is_none());

        let tr = p.build_request(SENSOR_PROXY_CMD_TRANSFER).unwrap();
        assert_eq!(tr.target, 0x35);
        assert_eq!(tr.tx_len, 1);
        assert_eq!(tr.rx_len, 2);
        assert_eq!(tr.data[0], 0x12);

        let wr = p.build_request(SENSOR_PROXY_CMD_WRITE).unwrap();
        assert_eq!(wr.tx_len, 3);
        assert_eq!(wr.rx_len, 0);
        assert_eq!(&wr.data[..3], &[0x12, 0xAA, 0xBB]);

        let rd = p.build_request(SENSOR_PROXY_CMD_READ).unwrap();
        assert_eq!(rd.tx_len, 0);
        assert_eq!(rd.rx_len, 2);
    }
}
