fn main() -> Result<(), Box<dyn std::error::Error>> {
    const PROTO_ROOT: &str = "../../../proto";
    tonic_prost_build::configure()
        .extern_path(".bello.camera.v1", "crate::camera")
        .compile_protos(
            &["../../../proto/bello/hardware/v1/hardware.proto"],
            &[PROTO_ROOT],
        )?;
    tonic_prost_build::configure().compile_protos(
        &["../../../proto/bello/camera/v1/camera.proto"],
        &[PROTO_ROOT],
    )?;
    println!("cargo:rerun-if-changed={PROTO_ROOT}");
    Ok(())
}
