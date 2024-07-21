fn main() {
    let source_file = vec![
        "src/ui_system/ui_element.rs",
        "src/ui_system/application.rs",
        "src/geometry/common/boundbox.rs",
        "src/geometry/primitive.rs",
        "src/render/texture.rs",
        "src/render/camera.rs",
        "src/render/shader.rs",
        "src/scene/scene.rs",
        "src/scene/object.rs",
    ];
    let cxx_files = vec![
        "../../../Vernon/wrapper/rust/ui_wrapper.cpp",
        "../../../Vernon/wrapper/rust/texture_wrapper.cpp",
        "../../../Vernon/wrapper/rust/bound_wrapper.cpp",
        "../../../Vernon/wrapper/rust/ui_element_wrapper.cpp",
        "../../../Vernon/wrapper/rust/texture_wrapper.cpp",
        "../../../Vernon/wrapper/rust/shader_wrapper.cpp",
        "../../../Vernon/wrapper/rust/opengl_wrapper.cpp",
        "../../../Vernon/wrapper/rust/camera_wrapper.cpp",
        "../../../Vernon/wrapper/rust/scene_wrapper.cpp",
        "../../../Vernon/wrapper/rust/primitive_wrapper.cpp",
        "../../../Vernon/wrapper/rust/object_wrapper.cpp",
    ];
    cxx_build::bridges(source_file)
        .files(cxx_files)
        .include("../../../Vernon")
        .include("/usr/local/Cellar/jsoncpp/1.9.5/include")
        .include("/usr/local/Cellar/opencv/4.9.0_4/include/opencv4")
        .include("/usr/local/Cellar/tinyxml2/10.0.0/include")
        .flag_if_supported("-std=c++17")
        .compile("vernon");
    // link to path
    println!("cargo:rustc-env=LD_LIBRARY_PATH=../../../build");
    println!(r"cargo:rustc-link-search=../../../build");
    // println!(r"cargo:rustc-link-search=/Users/yuanxinyu/Vernon/build/Vernon/wrapper");
    println!(r"cargo:rustc-link-search=/usr/local/Cellar/jsoncpp/1.9.5/lib");
    println!(r"cargo:rustc-link-search=/usr/local/Cellar/opencv/4.9.0_4/lib");
    println!(r"cargo:rustc-link-search=/usr/local/Cellar/tinyxml2/10.0.0/lib");
    println!(r"cargo:rustc-link-search=framework={}", "/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX14.4.sdk/System/Library/Frameworks/");
    // link library
    println!("cargo:rustc-link-lib=VCore");
    // println!("cargo:rustc-link-lib=wrapper");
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

    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/ui_wrapper.h");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/ui_wrapper.cpp");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/ui_element_wrapper.h");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/ui_element_wrapper.cpp");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/texture_wrapper.h");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/texture_wrapper.cpp");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/bound_wrapper.h");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/bound_wrapper.cpp");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/shader_wrapper.h");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/shader_wrapper.cpp");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/camera_wrapper.h");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/camera_wrapper.cpp");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/scene_wrapper.h");
    println!("cargo:rerun-if-changed=../../../Vernon/wrapper/rust/scene_wrapper.cpp");
}
