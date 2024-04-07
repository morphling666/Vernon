fn main() {
    let source_file = vec!["src/ui_system/ui_element.rs", "src/ui_system/application.rs", "src/geometry/common/boundbox.rs",
                        "src/render/texture.rs"];
    cxx_build::bridges(source_file)
        .include("/Users/yuanxinyu/Vernon/Vernon/binding/rust/ui_wrapper.h")
        .flag_if_supported("-std=c++17")
        .compile("ui-demo");
    // link to path
    println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/");
    println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/Vernon/binding");
    println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/Vernon/render");
    println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/Vernon/arch");
    // println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/Vernon/geometry");
    // println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/Vernon/physics_engine");
    // println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/Vernon/robotics");
    println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/Vernon/external");
    println!(r"cargo:rustc-link-search=/usr/local/Cellar/jsoncpp/1.9.5/lib");
    println!(r"cargo:rustc-link-search=/usr/local/Cellar/opencv/4.9.0_3/lib");
    println!(r"cargo:rustc-link-search=/usr/local/Cellar/tinyxml2/10.0.0/lib");
    println!(r"cargo:rustc-link-search=framework={}", "/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX14.2.sdk/System/Library/Frameworks/");
    // link library
    println!("cargo:rustc-link-lib=Vernon");
    println!("cargo:rustc-link-lib=binding");
    println!("cargo:rustc-link-lib=arch");
    // println!("cargo:rustc-link-lib=geometry");
    // println!("cargo:rustc-link-lib=physics_engine");
    // println!("cargo:rustc-link-lib=robotics");
    println!("cargo:rustc-link-lib=render");
    println!("cargo:rustc-link-lib=external");
    println!("cargo:rustc-link-lib=jsoncpp");
    println!("cargo:rustc-link-lib=tinyxml2");
    println!("cargo:rustc-link-lib=opencv_calib3d");
    println!("cargo:rustc-link-lib=opencv_core");
    println!("cargo:rustc-link-lib=opencv_features2d");
    println!("cargo:rustc-link-lib=opencv_flann");
    println!("cargo:rustc-link-lib=opencv_highgui");
    println!("cargo:rustc-link-lib=opencv_img_hash");
    println!("cargo:rustc-link-lib=opencv_imgcodecs");
    println!("cargo:rustc-link-lib=opencv_imgproc");
    println!("cargo:rustc-link-lib=opencv_ml");
    println!("cargo:rustc-link-lib=opencv_objdetect");
    println!("cargo:rustc-link-lib=opencv_photo");
    println!("cargo:rustc-link-lib=opencv_stitching");
    println!("cargo:rustc-link-lib=opencv_superres");
    println!("cargo:rustc-link-lib=opencv_video");
    println!("cargo:rustc-link-lib=opencv_videostab");
    println!("cargo:rustc-link-lib=framework=OpenGL");
    println!("cargo:rustc-link-lib=framework=Cocoa");
    println!("cargo:rustc-link-lib=framework=IOKit");
    println!("cargo:rustc-link-lib=framework=CoreVideo");
    println!("cargo:rustc-link-lib=glfw");

    println!("cargo:rerun-if-changed=/Users/yuanxinyu/Vernon/Vernon/binding/rust/ui_wrapper.h");
    println!("cargo:rerun-if-changed=/Users/yuanxinyu/Vernon/Vernon/binding/rust/ui_wrapper.cpp");
    println!("cargo:rerun-if-changed=/Users/yuanxinyu/Vernon/build/binding");
}