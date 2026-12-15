// SPDX-License-Identifier: Apache-2.0
use std::{env, path::PathBuf};

fn main() {
    println!("cargo:rerun-if-env-changed=TF2_SHM_PREFIX");
    let prefix =
        PathBuf::from(env::var_os("TF2_SHM_PREFIX").unwrap_or_else(|| "/usr/local".into()));
    let include = ["include", "include/tf2_shm_c"]
        .map(|p| prefix.join(p))
        .into_iter()
        .find(|p| p.join("tf2_shm_c/extended.h").is_file())
        .expect("Set TF2_SHM_PREFIX to an installation of tf2_shm_c with the extended API");
    let mut builder = bindgen::Builder::default()
        .clang_arg(format!("-I{}", include.display()))
        .allowlist_function("tf2_shm_.*")
        .allowlist_type("tf2_shm_.*")
        .allowlist_var("TF2_SHM_.*")
        .derive_default(true)
        .generate_comments(false);
    // Some minimal Linux images provide libclang without the clang driver.
    // In a native build the system compiler can locate the standard C headers.
    if env::var_os("HOST") == env::var_os("TARGET")
        && std::process::Command::new("clang")
            .arg("--version")
            .output()
            .is_err()
    {
        if let Ok(output) = std::process::Command::new("cc")
            .arg("-print-file-name=include")
            .output()
        {
            let headers = String::from_utf8_lossy(&output.stdout);
            if output.status.success()
                && std::path::Path::new(headers.trim())
                    .join("stddef.h")
                    .is_file()
            {
                builder = builder.clang_arg("-isystem").clang_arg(headers.trim());
            }
        }
    }
    for name in ["tf2_shm.h", "extended.h", "model.h"] {
        if name == "model.h" && !cfg!(feature = "model") {
            continue;
        }
        let header = include.join("tf2_shm_c").join(name);
        println!("cargo:rerun-if-changed={}", header.display());
        builder = builder.header(header.to_string_lossy());
    }
    builder
        .generate()
        .expect("Generate tf2_shm_c bindings with libclang")
        .write_to_file(PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("bindings.rs"))
        .unwrap();
    println!("cargo:rustc-link-search=native={}/lib", prefix.display());
    println!("cargo:rustc-link-lib=dylib=tf2_shm_c");
}
