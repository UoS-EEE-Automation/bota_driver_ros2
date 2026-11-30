# ============================================================
# Remote Library Fetching
#
# Based on the bota_driver_cpp demo repo's cmake/FetchBotaLibraries.cmake,
# updated for the unified package naming (bota_driver v1.1.19+):
#
#   <package>_<version>_<platform>.zip
#   └── <LIB_NAME>/  include/ lib/ LICENSE VERSION
#
# Only the <LIB_NAME>/ folder is installed, to ${LIBS_DIR}/<LIB_NAME>.
# Other folders in the archive (e.g. bota_driver_static/) are ignored.
# The VERSION file shipped with the library is used for the up-to-date check.
#
# Requires LIBS_DIR (and PLATFORM, for messages) to be set by the caller.
# ============================================================

function(get_latest_version BASE_URL OUT_VERSION)
    set(INDEX_PATH "${CMAKE_BINARY_DIR}/index_tmp.html")
    message(STATUS "[Bota Libraries] Checking latest version from ${BASE_URL}/index.html ...")
    file(DOWNLOAD "${BASE_URL}/index.html" "${INDEX_PATH}")
    file(READ "${INDEX_PATH}" INDEX_CONTENT)
    string(REGEX MATCH "Latest Release \\(v([0-9]+\\.[0-9]+\\.[0-9]+)\\)" _ "${INDEX_CONTENT}")
    if(CMAKE_MATCH_1 STREQUAL "")
        message(FATAL_ERROR "[Bota Libraries] Could not parse version from ${BASE_URL}/index.html")
    endif()
    set(${OUT_VERSION} "${CMAKE_MATCH_1}" PARENT_SCOPE)
    file(REMOVE "${INDEX_PATH}")
endfunction()

function(fetch_library LIB_NAME VERSION BASE_URL ZIP_NAME)
    set(LIB_DEST "${LIBS_DIR}/${LIB_NAME}")
    set(VERSION_FILE "${LIB_DEST}/VERSION")

    # Up-to-date check against the VERSION file shipped with the library
    if(EXISTS "${VERSION_FILE}")
        file(READ "${VERSION_FILE}" INSTALLED_VERSION)
        string(STRIP "${INSTALLED_VERSION}" INSTALLED_VERSION)
        string(REGEX REPLACE "^v" "" INSTALLED_VERSION "${INSTALLED_VERSION}")
        if(INSTALLED_VERSION STREQUAL "${VERSION}")
            message(STATUS "[Bota Libraries] ${LIB_NAME} v${VERSION} already up to date, skipping.")
            return()
        endif()
        message(STATUS "[Bota Libraries] ${LIB_NAME} version changed (${INSTALLED_VERSION} -> ${VERSION}), re-downloading...")
    endif()

    set(ZIP_PATH "${CMAKE_BINARY_DIR}/${ZIP_NAME}")
    message(STATUS "[Bota Libraries] Downloading ${LIB_NAME} v${VERSION} for ${PLATFORM} (${ZIP_NAME})...")
    file(DOWNLOAD
        "${BASE_URL}/${ZIP_NAME}"
        "${ZIP_PATH}"
        STATUS DOWNLOAD_STATUS
    )
    list(GET DOWNLOAD_STATUS 0 STATUS_CODE)
    if(NOT STATUS_CODE EQUAL 0)
        list(GET DOWNLOAD_STATUS 1 ERROR_MSG)
        file(REMOVE "${ZIP_PATH}")
        message(FATAL_ERROR "[Bota Libraries] Failed to download ${LIB_NAME}: ${ERROR_MSG}")
    endif()

    message(STATUS "[Bota Libraries] Extracting ${LIB_NAME}...")
    set(EXTRACT_TMP "${CMAKE_BINARY_DIR}/${LIB_NAME}_tmp")
    file(REMOVE_RECURSE "${EXTRACT_TMP}")
    file(ARCHIVE_EXTRACT INPUT "${ZIP_PATH}" DESTINATION "${EXTRACT_TMP}")
    file(REMOVE "${ZIP_PATH}")

    # <LIB_NAME>/ is expected at the archive root; tolerate one wrapping folder
    if(IS_DIRECTORY "${EXTRACT_TMP}/${LIB_NAME}")
        set(LIB_SRC "${EXTRACT_TMP}/${LIB_NAME}")
    else()
        file(GLOB LIB_SRC LIST_DIRECTORIES true "${EXTRACT_TMP}/*/${LIB_NAME}")
        list(LENGTH LIB_SRC LIB_SRC_COUNT)
        if(NOT LIB_SRC_COUNT EQUAL 1)
            file(REMOVE_RECURSE "${EXTRACT_TMP}")
            message(FATAL_ERROR "[Bota Libraries] ${LIB_NAME}/ not found in ${ZIP_NAME}")
        endif()
    endif()

    # Replace the old install only once the new one is extracted
    file(REMOVE_RECURSE "${LIB_DEST}")
    file(MAKE_DIRECTORY "${LIBS_DIR}")
    file(COPY "${LIB_SRC}" DESTINATION "${LIBS_DIR}")
    file(REMOVE_RECURSE "${EXTRACT_TMP}")

    if(NOT EXISTS "${VERSION_FILE}")
        message(WARNING "[Bota Libraries] ${LIB_NAME} did not ship a VERSION file; it will be re-downloaded on every configure.")
    endif()
    message(STATUS "[Bota Libraries] ${LIB_NAME} v${VERSION} ready in ${LIB_DEST}.")
endfunction()