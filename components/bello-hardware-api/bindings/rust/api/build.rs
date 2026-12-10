fn main() -> Result<(), Box<dyn std::error::Error>> {
    const PROTO_ROOT: &str = "../../../proto";
    tonic_prost_build::configure().compile_protos(
        &["../../../proto/bello/hardware/v2/hardware.proto"],
        &[PROTO_ROOT],
    )?;
    println!("cargo:rerun-if-changed={PROTO_ROOT}");
    Ok(())
}
