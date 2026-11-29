SUMMARY = "Modular middleware-independent robot odometry"
HOMEPAGE = "https://github.com/ARDev1161/libodom"
LICENSE = "Apache-2.0 & MIT"
LIC_FILES_CHKSUM = "file://LICENSE;md5=f093bb7d6815960117804becfa7cba8d \
                    file://../kalman/LICENSE.txt;md5=edc763d5b30d032c24b69f50c5ad2db3"

# Pin a verified source revision containing the relocatable CMake package.
# Both inputs are BitBake fetcher-managed; CMake must never fetch from GitHub.
SRC_URI = "git://github.com/ARDev1161/libodom.git;protocol=https;branch=dev;name=libodom;destsuffix=libodom \
           git://github.com/mherb/kalman.git;protocol=https;nobranch=1;name=kalman;destsuffix=kalman"
SRCREV_libodom = "312fce494c3862cedcba211fbc70f31fc63c0261"
SRCREV_kalman = "9f40c2f7bedb08e964297a00a2b9360036590896"
SRCREV_FORMAT = "libodom_kalman"

# Yocto releases before the UNPACKDIR split use WORKDIR.
LIBODOM_UNPACK_BASE = "${@d.getVar('UNPACKDIR') or d.getVar('WORKDIR')}"
S = "${LIBODOM_UNPACK_BASE}/libodom"

inherit cmake

DEPENDS = "eigen"

# Static libraries deliberately avoid an unstable shared C++ ABI.
# Other dependency-heavy profiles are not enabled by this initial recipe.
PACKAGECONFIG ??= "ekf"
PACKAGECONFIG[ekf] = "-DLIBODOM_WITH_MHERB=ON,-DLIBODOM_WITH_MHERB=OFF"
PACKAGECONFIG[ukf] = "-DLIBODOM_WITH_MHERB_UKF=ON,-DLIBODOM_WITH_MHERB_UKF=OFF"
PACKAGECONFIG[encoder] = "-DLIBODOM_WITH_ENCODER=ON,-DLIBODOM_WITH_ENCODER=OFF"
PACKAGECONFIG[gnss] = "-DLIBODOM_WITH_GNSS=ON,-DLIBODOM_WITH_GNSS=OFF"
PACKAGECONFIG[imu-evidence] = "-DLIBODOM_WITH_IMU_EVIDENCE=ON,-DLIBODOM_WITH_IMU_EVIDENCE=OFF"
PACKAGECONFIG[lidar-evidence] = "-DLIBODOM_WITH_LIDAR_EVIDENCE=ON,-DLIBODOM_WITH_LIDAR_EVIDENCE=OFF"

EXTRA_OECMAKE = " \
    -DBUILD_SHARED_LIBS=OFF \
    -DBUILD_TESTING=OFF \
    -DLIBODOM_BUILD_EXAMPLES=OFF \
    -DLIBODOM_BUILD_BENCHMARKS=OFF \
    -DFETCHCONTENT_FULLY_DISCONNECTED=ON \
    -DLIBODOM_KALMAN_INCLUDE_DIR=${LIBODOM_UNPACK_BASE}/kalman/include \
    -DLIBODOM_WITH_MHERB_SR_EKF=OFF \
    -DLIBODOM_WITH_MHERB_SR_UKF=OFF \
    -DLIBODOM_WITH_CUBATURE_CKF=OFF \
    -DLIBODOM_WITH_IMM=OFF \
    -DLIBODOM_WITH_LINEAR_KF=OFF \
    -DLIBODOM_WITH_MRPT_EKF=OFF \
    -DLIBODOM_WITH_MRPT_IEKF=OFF \
    -DLIBODOM_WITH_MRPT_PARTICLES=OFF \
    -DLIBODOM_WITH_MRPT_MIXTURE=OFF \
    -DLIBODOM_WITH_GTSAM=OFF \
    -DLIBODOM_WITH_CERES=OFF \
"

FILES:${PN} += "${datadir}/libodom"
FILES:${PN}-dev += "${libdir}/cmake/libodom"
