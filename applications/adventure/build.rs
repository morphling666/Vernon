fn main() {
    println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/");
    // link library
    println!("cargo:rustc-link-lib=VCore");
}
