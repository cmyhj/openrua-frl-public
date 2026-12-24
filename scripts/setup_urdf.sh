#!/usr/bin/env bash
# Download the AgileX NERO URDF/meshes (agx_arm_urdf) and stage them inside
# nero_ethercat_ros so the package is self-contained:
#   urdf/nero_with_gripper.urdf.xacro   (xacro converted to local paths)
#   meshes/nero/...  and  meshes/agx_gripper/...
# Run as the normal user. Assets are fetched file-by-file over HTTPS from
# raw.githubusercontent.com (override AGX_ARM_URDF_BASE for another mirror). Only
# the URDF/xacro and collision STL files are downloaded; the ~121 MB visual DAE
# meshes are skipped and the URDF is rewritten to use the matching STL files.
set -eo pipefail

PKG="$HOME/nero_ros_ws/src/nero_ethercat_ros"
BASE="${AGX_ARM_URDF_BASE:-https://raw.githubusercontent.com/agilexrobotics/agx_arm_urdf/main}"

if [[ -n "${AGX_ARM_URDF_DOWNLOAD_DIR:-}" ]]; then
    SRC="$AGX_ARM_URDF_DOWNLOAD_DIR"
    CLEANUP_SRC=0
else
    SRC="$(mktemp -d "${TMPDIR:-/tmp}/agx_arm_urdf.XXXXXX")"
    CLEANUP_SRC=1
fi
cleanup() {
    if [[ "$CLEANUP_SRC" == 1 ]]; then
        rm -rf -- "$SRC"
    fi
}
trap cleanup EXIT

FILES=(
    nero/urdf/nero_description.urdf
    nero/urdf/nero_with_flange_description.xacro
    nero/urdf/nero_with_gripper_description.xacro
    agx_gripper/urdf/agx_gripper_description.urdf
    nero/meshes/base_link.stl
    nero/meshes/flange.stl
    nero/meshes/link1.stl
    nero/meshes/link2.stl
    nero/meshes/link3.stl
    nero/meshes/link4.stl
    nero/meshes/link5.stl
    nero/meshes/link6.stl
    nero/meshes/link7.stl
    agx_gripper/meshes/gripper_base.stl
    agx_gripper/meshes/gripper_link1.stl
    agx_gripper/meshes/gripper_link2.stl
)

mkdir -p "$SRC"
cd "$SRC"
for f in "${FILES[@]}"; do
    mkdir -p "$(dirname "$f")"
    [[ -s "$f" ]] && continue
    echo "fetch $f"
    curl -fsSL --max-time 300 -o "$f" "$BASE/$f"
done

mkdir -p "$PKG/meshes/nero" "$PKG/meshes/agx_gripper" "$PKG/urdf"
cp "$SRC"/nero/meshes/*.stl "$PKG/meshes/nero/"
cp "$SRC"/agx_gripper/meshes/*.stl "$PKG/meshes/agx_gripper/"

python3 - "$SRC" "$PKG" <<'PY'
import sys, pathlib
src, pkg = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])

def rewrite(text: str) -> str:
    # agx_arm_urdf references assets as package://agx_arm_description/agx_arm_urdf/...
    text = text.replace("package://agx_arm_description/agx_arm_urdf/nero/meshes",
                        "package://nero_ethercat_ros/meshes/nero")
    text = text.replace("package://agx_arm_description/agx_arm_urdf/agx_gripper/meshes",
                        "package://nero_ethercat_ros/meshes/agx_gripper")
    # visual DAE not downloaded: use the matching STL
    text = text.replace("/meshes/dae/", "/meshes/").replace('.dae"', '.stl"')
    text = text.replace("$(find agx_arm_description)/agx_arm_urdf/nero/urdf/nero_description.urdf",
                        "$(find nero_ethercat_ros)/urdf/nero_description.urdf")
    text = text.replace("$(find agx_arm_description)/agx_arm_urdf/nero/urdf/nero_with_flange_description.xacro",
                        "$(find nero_ethercat_ros)/urdf/nero_with_flange.urdf.xacro")
    return text

for rel_src, rel_dst in [
    ("nero/urdf/nero_description.urdf", "urdf/nero_description.urdf"),
    ("nero/urdf/nero_with_flange_description.xacro", "urdf/nero_with_flange.urdf.xacro"),
    ("nero/urdf/nero_with_gripper_description.xacro", "urdf/nero_with_gripper.urdf.xacro"),
    ("agx_gripper/urdf/agx_gripper_description.urdf", "urdf/agx_gripper_description.urdf"),
]:
    (pkg / rel_dst).write_text(rewrite((src / rel_src).read_text()))
print("staged urdf + meshes into", pkg)
PY

echo "✅ URDF 就绪。在仓库根目录重新编译：bash scripts/build_ros_ws.sh"
