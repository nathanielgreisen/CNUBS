#!/usr/bin/env bash
# ==============================================================================
# CNUBS Path Editor - macOS Application & DMG Packaging Script
# Solves Homebrew Qt modular plugin rpath issues during deployment.
# ==============================================================================

set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${1:-${PROJECT_DIR}/build}"
BUILD_CONFIG="${2:-Release}"
SOURCE_BUNDLE="${BUILD_DIR}/CNUBSPathEditor.app"
PACKAGE_DIR="${BUILD_DIR}/package"
APP_BUNDLE="${PACKAGE_DIR}/CNUBSPathEditor.app"
DMG_OUTPUT="${BUILD_DIR}/CNUBSPathEditor.dmg"
STAGING_DIR="${BUILD_DIR}/dmg_staging"

# 1. Locate Qt 6 tools
MACDEPLOYQT=""
QT_PLUGINS=""

for candidate in \
    "/opt/homebrew/opt/qt@6/bin/macdeployqt" \
    "/opt/homebrew/opt/qt/bin/macdeployqt" \
    "$(which macdeployqt 2>/dev/null || true)"; do
    if [[ -x "${candidate}" ]]; then
        MACDEPLOYQT="${candidate}"
        break
    fi
done

if [[ -z "${MACDEPLOYQT}" ]]; then
    echo "ERROR: Could not find 'macdeployqt'. Please ensure Qt 6 is installed via Homebrew."
    exit 1
fi

QT_BIN_DIR="$(dirname "${MACDEPLOYQT}")"
QT_PREFIX="$(cd "${QT_BIN_DIR}/.." && pwd)"

for candidate in \
    "${QT_PREFIX}/share/qt/plugins" \
    "${QT_PREFIX}/plugins" \
    "/opt/homebrew/opt/qt@6/share/qt/plugins"; do
    if [[ -d "${candidate}/platforms" ]]; then
        QT_PLUGINS="${candidate}"
        break
    fi
done

echo "==> Using macdeployqt: ${MACDEPLOYQT}"
echo "==> Using Qt plugins:   ${QT_PLUGINS}"

# 2. Build, then deploy a separate copy. macdeployqt rewrites load commands;
# leaving its plugins in the development bundle breaks subsequent relinks.
echo "==> Building fresh CNUBSPathEditor.app..."
rm -rf "${SOURCE_BUNDLE}"
cmake --build "${BUILD_DIR}" --config "${BUILD_CONFIG}" --target CNUBSPathEditor
mkdir -p "${PACKAGE_DIR}"
rm -rf "${APP_BUNDLE}"
cp -R "${SOURCE_BUNDLE}" "${APP_BUNDLE}"

if [[ ! -f "${APP_BUNDLE}/Contents/MacOS/CNUBSPathEditor" ]]; then
    echo "ERROR: Failed to build ${APP_BUNDLE}/Contents/MacOS/CNUBSPathEditor"
    exit 1
fi

# 3. Run macdeployqt with -no-plugins
# This copies QtCore, QtGui, QtWidgets, QtDBus, and Homebrew dylibs (libpng, libicu, libzstd, etc.)
# into Contents/Frameworks with zero rpath errors.
echo "==> Deploying core Qt frameworks into bundle..."
"${MACDEPLOYQT}" "${APP_BUNDLE}" -no-plugins

# Sanity check: Ensure QtWidgets.framework was actually copied
if [[ ! -f "${APP_BUNDLE}/Contents/Frameworks/QtWidgets.framework/Versions/A/QtWidgets" ]]; then
    echo "ERROR: QtWidgets.framework was not deployed into ${APP_BUNDLE}/Contents/Frameworks!"
    exit 1
fi

# 4. Copy required runtime plugins (cocoa platform & native mac style)
echo "==> Deploying cocoa platform and mac style plugins..."
mkdir -p "${APP_BUNDLE}/Contents/PlugIns/platforms"
mkdir -p "${APP_BUNDLE}/Contents/PlugIns/styles"

if [[ -f "${QT_PLUGINS}/platforms/libqcocoa.dylib" ]]; then
    cp "${QT_PLUGINS}/platforms/libqcocoa.dylib" "${APP_BUNDLE}/Contents/PlugIns/platforms/"
else
    echo "ERROR: Could not find libqcocoa.dylib in ${QT_PLUGINS}/platforms"
    exit 1
fi

if [[ -f "${QT_PLUGINS}/styles/libqmacstyle.dylib" ]]; then
    cp "${QT_PLUGINS}/styles/libqmacstyle.dylib" "${APP_BUNDLE}/Contents/PlugIns/styles/"
fi

# Optional: also deploy offscreen plugin for headless testing if present
if [[ -f "${QT_PLUGINS}/platforms/libqoffscreen.dylib" ]]; then
    cp "${QT_PLUGINS}/platforms/libqoffscreen.dylib" "${APP_BUNDLE}/Contents/PlugIns/platforms/" 2>/dev/null || true
fi

# 5. Fix plugin rpaths to locate Frameworks inside Contents/Frameworks
echo "==> Retargeting plugin rpaths to @loader_path/../../Frameworks..."
for plugin in "${APP_BUNDLE}/Contents/PlugIns/platforms/"*.dylib \
              "${APP_BUNDLE}/Contents/PlugIns/styles/"*.dylib; do
    if [[ -f "${plugin}" ]]; then
        install_name_tool -add_rpath @loader_path/../../Frameworks "${plugin}" 2>/dev/null || true
    fi
done

# 6. Ensure qt.conf exists in Resources pointing to PlugIns
echo "==> Generating qt.conf..."
mkdir -p "${APP_BUNDLE}/Contents/Resources"
cat << 'EOF' > "${APP_BUNDLE}/Contents/Resources/qt.conf"
[Paths]
Plugins = PlugIns
EOF

# 7. Ad-hoc code sign the entire bundle (deep sign all frameworks, dylibs, plugins, and binary)
echo "==> Code-signing bundle (ad-hoc)..."
codesign --force --deep --sign - "${APP_BUNDLE}"

# Verify code signature
codesign --verify --deep --strict "${APP_BUNDLE}"
echo "==> Code signature verified successfully."

# 8. Create standalone DMG disk image
echo "==> Packaging standalone DMG disk image..."
rm -rf "${STAGING_DIR}" "${DMG_OUTPUT}"
mkdir -p "${STAGING_DIR}"

cp -R "${APP_BUNDLE}" "${STAGING_DIR}/"
ln -s /Applications "${STAGING_DIR}/Applications"

hdiutil create -volname "CNUBS Path Editor" \
    -srcfolder "${STAGING_DIR}" \
    -ov -format UDZO \
    "${DMG_OUTPUT}"

rm -rf "${STAGING_DIR}"

echo ""
echo "================================================================="
echo " SUCCESS! Self-contained macOS DMG created successfully:"
echo " ${DMG_OUTPUT}"
echo " Standalone app: ${APP_BUNDLE}"
echo "================================================================="
