use bello_hardware_api::EnableGroupRequest;
use prost::Message;

#[derive(Message)]
struct LegacyEnable {
    #[prost(string, tag = "1")]
    group: String,
    #[prost(string, tag = "2")]
    lease_token: String,
}

#[test]
fn mixed_version_enable_cannot_authorize_actuation() {
    let legacy = LegacyEnable {
        group: "arm".into(),
        lease_token: "f0ffa4cc-2f2d-4b28-8d26-d6d514be0071".into(),
    };
    let ordered = EnableGroupRequest {
        group: legacy.group.clone(),
        lease_token: legacy.lease_token.clone(),
        layout_fingerprint: vec![1; 32],
    };
    let received_by_new = EnableGroupRequest::decode(legacy.encode_to_vec().as_slice()).unwrap();
    let received_by_old = LegacyEnable::decode(ordered.encode_to_vec().as_slice()).unwrap();
    assert!(received_by_new.lease_token.is_empty());
    assert!(received_by_old.lease_token.is_empty());
}
