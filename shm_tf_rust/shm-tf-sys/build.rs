// SPDX-License-Identifier: Apache-2.0
use std::{env, path::PathBuf};

fn main() {
    println!("cargo:rerun-if-env-changed=SHM_TF_PREFIX");
    let prefix = PathBuf::from(env::var_os("SHM_TF_PREFIX").unwrap_or_else(|| "/usr/local".into()));
    let include = ["include", "include/shm_tf_c"]
        .map(|p| prefix.join(p))
        .into_iter()
        .find(|p| p.join("shm_tf_c/extended.h").is_file())
        .expect("Set SHM_TF_PREFIX to an installation of shm_tf_c with the extended API");
    let mut builder = bindgen::Builder::default()
        .clang_arg(format!("-I{}", include.display()))
        .allowlist_function("shm_tf_.*")
        .allowlist_type("shm_tf_.*")
        .allowlist_var("SHM_TF_.*")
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
    for name in ["shm_tf.h", "extended.h", "model.h"] {
        if name == "model.h" && !cfg!(feature = "model") {
            continue;
        }
        let header = include.join("shm_tf_c").join(name);
        println!("cargo:rerun-if-changed={}", header.display());
        builder = builder.header(header.to_string_lossy());
    }
    builder
        .generate()
        .expect("Generate shm_tf_c bindings with libclang")
        .write_to_file(PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("bindings.rs"))
        .unwrap();
    println!("cargo:rustc-link-search=native={}/lib", prefix.display());
    println!("cargo:rustc-link-lib=dylib=shm_tf_c");
}
