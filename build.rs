// The sincos shim: Thrivima's occt-gp declares glibc's `sincos` (the
// fused sin+cos libm call); macOS libSystem lacks the symbol. Compile a
// tiny shim that answers with the platform's own sin/cos — the two
// separate libm calls.
fn main() {
    println!("cargo:rerun-if-changed=c_shim/sincos_shim.c");
    cc::Build::new()
        .file("c_shim/sincos_shim.c")
        .compile("sincos_shim");
}
