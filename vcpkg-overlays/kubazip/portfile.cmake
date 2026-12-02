# Overlay of vcpkg's kubazip 0.3.6 port (an assimp dependency); only the SHA512 differs.
# Upstream rewrote its git history in 2026, which moved tag v0.3.6 from commit e630180 to 02f1934
# (see microsoft/vcpkg#55200). GitHub's tarballs contain the commit id, so the hash changed. The
# sources did not: both commits have the same tree (15788385), and archiving e630180 (still
# fetchable, signed by GitHub) reproduces the SHA512 that vcpkg pinned.
# Delete this overlay when the vcpkg submodule is updated; newer vcpkg versions have a working hash.

vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO kuba--/zip
    REF "v${VERSION}"
    SHA512 5434d90ec83d0fc99a367ccf075ac3ee454eb7a3eb9e9409e0ff49827ff17df29bfb230f79dc91518cf2445c34d38e7b2790b76b8616c4fca4220b1e8553930e
    HEAD_REF master
    PATCHES
        fix-name-conflict.diff
        disable-werror.patch
)

vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        -DCMAKE_DISABLE_TESTING=ON
)

vcpkg_cmake_install()
vcpkg_cmake_config_fixup(CONFIG_PATH "lib/cmake/zip" PACKAGE_NAME "zip-kuba--")

if(VCPKG_LIBRARY_LINKAGE STREQUAL "dynamic")
    vcpkg_replace_string("${CURRENT_PACKAGES_DIR}/include/kubazip/zip/zip.h" "#ifndef ZIP_SHARED" "#if 0")
endif()

file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include")

# legacy polyfill
file(INSTALL "${CURRENT_PORT_DIR}/kubazipConfig.cmake" "${CURRENT_PORT_DIR}/usage" DESTINATION "${CURRENT_PACKAGES_DIR}/share/${PORT}")

vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE.txt")
