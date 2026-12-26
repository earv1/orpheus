fn main() {
    let dir = std::env::var("CARGO_MANIFEST_DIR").unwrap();
    println!("cargo:rustc-link-arg-bins=-T{dir}/ker-init-hook.ld");
    println!("cargo:rerun-if-changed={dir}/ker-init-hook.ld");
}
