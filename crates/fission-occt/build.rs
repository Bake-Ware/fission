// Builds src/shim.cpp: our own OCCT calls (shape healing, validity checks,
// exception-safe booleans) against the OCCT that opencascade-sys bundles.
fn main() {
    let occt = occt_sys::occt_path();
    cxx_build::bridge("src/shim.rs")
        .file("src/shim.cpp")
        .file("src/step.cpp")
        .file("src/classifier.cpp")
        .include(occt.join("include"))
        .std("c++17")
        .flag_if_supported("-w")
        // What makes src/classifier.cpp come out right.
        .flag_if_supported("-fno-devirtualize")
        .compile("fission_occt_shim");
    // The document classes the colour-reading STEP reader fills in; the
    // bindings link everything else it needs.
    println!("cargo:rustc-link-search=native={}", occt.join("lib").display());
    println!("cargo:rustc-link-lib=static=TKCDF");
    println!("cargo:rerun-if-changed=src/shim.rs");
    println!("cargo:rerun-if-changed=src/shim.cpp");
    println!("cargo:rerun-if-changed=src/step.cpp");
    println!("cargo:rerun-if-changed=src/shim.hxx");
    println!("cargo:rerun-if-changed=src/classifier.cpp");
    println!("cargo:rerun-if-changed=../../vendor/occt/BRepClass3d_SClassifier.cxx");
}
