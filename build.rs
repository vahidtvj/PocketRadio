fn main() {
    println!("cargo::rustc-check-cfg=cfg(esp_idf_bt_ctrl_lpclk_sel_ext_32k_xtal)");
    if std::env::var_os("CARGO_FEATURE_SSB_PATCH").is_some() {
        println!("cargo::rerun-if-changed=vendor/patches/ssb-full.bin");
        assert!(
            std::path::Path::new("vendor/patches/ssb-full.bin").is_file(),
            "ssb-patch requires vendor/patches/ssb-full.bin; run scripts/fetch-ssb-patch"
        );
    }
    embuild::espidf::sysenv::output();
}
