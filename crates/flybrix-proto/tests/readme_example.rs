//! The example from README.md, kept compiling.
use flybrix_proto::{
    frame::encode_frame_resync,
    msg::{CommandBuilder, SerialRc},
    rc::aux,
    Error,
};

fn build() -> Result<usize, Error> {
    let mut payload_buf = [0u8; 32];
    let mut b = CommandBuilder::new(&mut payload_buf)?;
    b.set_serial_rc(&SerialRc {
        enabled: true,
        throttle: 0,
        pitch: 0,
        roll: 0,
        yaw: 0,
        aux_mask: aux::AUX1_LOW,
    })?;
    let payload = b.finish();
    let mut wire = [0u8; 32];
    encode_frame_resync(payload, &mut wire)
}

#[test]
fn readme_example_builds_a_19_byte_frame() {
    assert_eq!(build().unwrap(), 19);
}
