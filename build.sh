#!/usr/bin/env bash

# exit when any command fails
set -e

global_usage() {
  cat - <<EOF
Usage:
sh build.sh <command> [target]

Commands:
  help|usage|-h|--help: Shows this message.
  list|-l: List firmwares available to build.
  build-firmware <target>: Build the firmware for the given build target.
  build-firmwares: Build all firmwares for all targets.
  build-matching-firmwares <build-match-spec>: Build all firmwares for build targets containing the string given for <build-match-spec>.
  build-companion-firmwares: Build the selected BLE companion firmwares.
  build-repeater-firmwares: Build all repeater firmwares for all build targets.
  build-room-server-firmwares: Build all chat room server firmwares for all build targets.

Examples:
Build firmware for the "RAK_4631_repeater" device target
$ sh build.sh build-firmware RAK_4631_repeater

Build all firmwares for device targets containing the string "RAK_4631"
$ sh build.sh build-matching-firmwares <build-match-spec>

Build the selected companion firmwares
$ sh build.sh build-companion-firmwares

Build all repeater firmwares
$ sh build.sh build-repeater-firmwares

Build all chat room server firmwares
$ sh build.sh build-room-server-firmwares

Build all kiss radio firmwares
$ sh build.sh build-kiss-radio-firmwares

Environment Variables:
  DISABLE_DEBUG=1: Disables all debug logging flags (MESH_DEBUG, MESH_PACKET_LOGGING, etc.)
                   If not set, debug flags from variant platformio.ini files are used.
  FIRMWARE_VERSION_STRIP: Suffix stripped from FIRMWARE_VERSION when naming the output
                          archive. Defaults to "-meshcore.spb.ru" if not set.

Examples:
Build without debug logging:
$ export FIRMWARE_VERSION=v1.0.0
$ export DISABLE_DEBUG=1
$ sh build.sh build-firmware RAK_4631_repeater

Build with debug logging (default, uses flags from variant files):
$ export FIRMWARE_VERSION=v1.0.0
$ sh build.sh build-firmware RAK_4631_repeater
EOF
}

# get a list of pio env names that start with "env:"
get_pio_envs() {
  pio project config | grep '^env:' | sed 's/env://'
}

# Catch cries for help before doing anything else.
case $1 in
  help|usage|-h|--help)
    global_usage
    exit 1
    ;;
  list|-l)
    get_pio_envs
    exit 0
    ;;
esac

# cache project config json for use in get_platform_for_env()
PIO_CONFIG_JSON=$(pio project config --json-output)

# $1 should be the string to find (case insensitive)
get_pio_envs_containing_string() {
  shopt -s nocasematch
  envs=($(get_pio_envs))
  for env in "${envs[@]}"; do
      if [[ "$env" == *${1}* ]]; then
        echo $env
      fi
  done
}

# $1 should be the string to find (case insensitive)
get_pio_envs_ending_with_string() {
  shopt -s nocasematch
  envs=($(get_pio_envs))
  for env in "${envs[@]}"; do
    if [[ "$env" == *${1} ]]; then
      echo $env
    fi
  done
}

# get platform flag for a given environment
# $1 should be the environment name
get_platform_for_env() {
  local env_name=$1
  printf '%s' "$PIO_CONFIG_JSON" | python3 -c "
import sys, json, re
data = json.load(sys.stdin)
for section, options in data:
    if section == 'env:$env_name':
        for key, value in options:
            if key == 'build_flags':
                for flag in value:
                    match = re.search(r'(ESP32_PLATFORM|NRF52_PLATFORM|STM32_PLATFORM|RP2040_PLATFORM)', flag)
                    if match:
                        print(match.group(1))
                        sys.exit(0)
"
}

# disable all debug logging flags if DISABLE_DEBUG=1 is set
disable_debug_flags() {
  if [ "$DISABLE_DEBUG" == "1" ]; then
    export PLATFORMIO_BUILD_FLAGS="${PLATFORMIO_BUILD_FLAGS} -UMESH_DEBUG -UBLE_DEBUG_LOGGING -UWIFI_DEBUG_LOGGING -UBRIDGE_DEBUG -UGPS_NMEA_DEBUG -UCORE_DEBUG_LEVEL -UESPNOW_DEBUG_LOGGING -UDEBUG_RP2040_WIRE -UDEBUG_RP2040_SPI -UDEBUG_RP2040_CORE -UDEBUG_RP2040_PORT -URADIOLIB_DEBUG_SPI -UCFG_DEBUG -URADIOLIB_DEBUG_BASIC -URADIOLIB_DEBUG_PROTOCOL"
  fi
}

# pack all files produced for the current firmware into a single short-named zip, then remove originals
package_firmware_archive() {
  # $1 = archive base name (without .zip); uses FIRMWARE_FILENAME for the produced files
  local archive_base=$1
  if compgen -G "out/${FIRMWARE_FILENAME}*" > /dev/null; then
    ( cd out && zip -j -q "${archive_base}.zip" ${FIRMWARE_FILENAME}* && rm -f ${FIRMWARE_FILENAME}* )
  fi
}

# build firmware for the provided pio env in $1
build_firmware() {
  # get env platform for post build actions
  ENV_PLATFORM=($(get_platform_for_env $1))

  # get git commit sha
  if [ -z "$COMMIT_HASH" ]; then
    COMMIT_HASH=$(git rev-parse --short HEAD)
  fi

  # set firmware build date
  FIRMWARE_BUILD_DATE=$(date '+%d-%m-%Y')

  # get FIRMWARE_VERSION, which should be provided by the environment
  if [ -z "$FIRMWARE_VERSION" ]; then
    echo "FIRMWARE_VERSION must be set in environment"
    exit 1
  fi

  # set firmware version string
  # e.g: v1.0.0-abcdef
  FIRMWARE_VERSION_STRING="${FIRMWARE_VERSION}-${COMMIT_HASH}"

  # craft filename
  # e.g: RAK_4631_Repeater-v1.0.0-SHA
  FIRMWARE_FILENAME="$1-${FIRMWARE_VERSION_STRING}"

  # short version for the archive name, e.g. v1.16+cad-meshcore.spb.ru -> v1.16+cad
  ARCHIVE_VERSION="${FIRMWARE_VERSION%${FIRMWARE_VERSION_STRIP:--meshcore.spb.ru}}"
  ARCHIVE_FILENAME="$1-${ARCHIVE_VERSION}"

  # add firmware version info to end of existing platformio build flags in environment vars
  export PLATFORMIO_BUILD_FLAGS="${PLATFORMIO_BUILD_FLAGS} -DFIRMWARE_BUILD_DATE='\"${FIRMWARE_BUILD_DATE}\"' -DFIRMWARE_VERSION='\"${FIRMWARE_VERSION_STRING}\"'"

  # disable debug flags if requested
  disable_debug_flags

  # build firmware target
  pio run -e $1

  # build merge-bin for esp32 fresh install, copy .bins to out folder (e.g: Heltec_v3_room_server-v1.0.0-SHA.bin)
  if [ "$ENV_PLATFORM" == "ESP32_PLATFORM" ]; then
    pio run -t mergebin -e $1
    cp .pio/build/$1/firmware.bin out/${FIRMWARE_FILENAME}-upgrade.bin 2>/dev/null || true
    cp .pio/build/$1/firmware-merged.bin out/${FIRMWARE_FILENAME}-freshInstall-merged.bin 2>/dev/null || true
  fi

  # build .uf2 for nrf52 boards, copy .uf2 and .zip to out folder (e.g: RAK_4631_Repeater-v1.0.0-SHA.uf2)
  if [ "$ENV_PLATFORM" == "NRF52_PLATFORM" ]; then
    python3 bin/uf2conv/uf2conv.py .pio/build/$1/firmware.hex -c -o .pio/build/$1/firmware.uf2 -f 0xADA52840
    cp .pio/build/$1/firmware.uf2 out/${FIRMWARE_FILENAME}.uf2 2>/dev/null || true
    cp .pio/build/$1/firmware.zip out/${FIRMWARE_FILENAME}.zip 2>/dev/null || true
  fi

  # for stm32, copy .bin and .hex to out folder
  if [ "$ENV_PLATFORM" == "STM32_PLATFORM" ]; then
    cp .pio/build/$1/firmware.bin out/${FIRMWARE_FILENAME}.bin 2>/dev/null || true
    cp .pio/build/$1/firmware.hex out/${FIRMWARE_FILENAME}.hex 2>/dev/null || true
  fi

  # for rp2040, copy .bin and .uf2 to out folder
  if [ "$ENV_PLATFORM" == "RP2040_PLATFORM" ]; then
    cp .pio/build/$1/firmware.bin out/${FIRMWARE_FILENAME}.bin 2>/dev/null || true
    cp .pio/build/$1/firmware.uf2 out/${FIRMWARE_FILENAME}.uf2 2>/dev/null || true
  fi

  # package the produced files into a single archive, keeping only the zip
  package_firmware_archive "$ARCHIVE_FILENAME"

}

# firmwares containing $1 will be built
build_all_firmwares_matching() {
  envs=($(get_pio_envs_containing_string "$1"))
  for env in "${envs[@]}"; do
      build_firmware $env
  done
}

# firmwares ending with $1 will be built
build_all_firmwares_by_suffix() {
  envs=($(get_pio_envs_ending_with_string "$1"))
  for env in "${envs[@]}"; do
    build_firmware $env
  done
}

build_repeater_firmwares() {

#  # build specific repeater firmwares
#  build_firmware "Heltec_v2_repeater"
  build_firmware "Heltec_v3_repeater"
  build_firmware "heltec_v4_repeater"
  build_firmware "Heltec_t096_repeater"
  build_firmware "Heltec_t114_repeater"
  build_firmware "GAT562_30S_Mesh_Kit_repeater"
  build_firmware "ProMicro_repeater"
  build_firmware "Generic_ESP32S3_Zero_SX1262_repeater"
  build_firmware "Generic_ESP32S3_Zero_SX1268_repeater"
  build_firmware "MTL_1_repeater"
  build_firmware "MTL_1_SX1268_repeater"
  build_firmware "MTL_2_sx1262_sh1106_repeater"
  build_firmware "MTL_2_sx1262_ssd1306_repeater"
  build_firmware "MTL_2_sx1268_sh1106_repeater"
  build_firmware "MTL_2_sx1268_ssd1306_repeater"
  build_firmware "Tbeam_SX1276_repeater"
  build_firmware "Tbeam_SX1262_repeater"
  build_firmware "LilyGo_TBeam_1W_repeater"

  build_firmware "heltec_v4_repeater_bridge_espnow"
  build_firmware "MTL_1_repeater_bridge_espnow"
  build_firmware "MTL_1_SX1268_repeater_bridge_espnow"
  build_firmware "Heltec_v3_repeater_bridge_espnow"
  build_firmware "Heltec_v3_repeater_bridge_rs232"
  build_firmware "MTL_1_repeater_bridge_rs232"
  build_firmware "MTL_1_SX1268_repeater_bridge_rs232"
  build_firmware "heltec_v4_repeater_bridge_rs232"

#  build_firmware "Xiao_C3_Repeater_sx1262"
#  build_firmware "Xiao_S3_WIO_Repeater"
#  build_firmware "LilyGo_T3S3_sx1262_Repeater"
#  build_firmware "RAK_4631_Repeater"

  # build all repeater firmwares
  # build_all_firmwares_by_suffix "_repeater"

}

build_companion_firmwares() {

  # Seeed Studio Wio Tracker L1 Pro
  build_firmware "WioTrackerL1_companion_radio_ble"

  # Elecrow ThinkNode M1
  build_firmware "ThinkNode_M1_companion_radio_ble"

  # Elecrow ThinkNode M5
  build_firmware "ThinkNode_M5_companion_radio_ble"

  # GAT-IoT GAT562 Tracker
  build_firmware "GAT562_Mesh_Tracker_Pro_companion_radio_ble"

  # GAT562 30s Kit
  build_firmware "GAT562_30S_Mesh_Kit_companion_radio_ble"

  # Heltec MeshPocket
  build_firmware "Mesh_pocket_companion_radio_ble"

  # LilyGo T-Echo
  build_firmware "LilyGo_T-Echo_companion_radio_ble"

  # LilyGo T-Echo Lite
  build_firmware "LilyGo_T-Echo-Lite_companion_radio_ble"

  # RAK WisMesh Tag
  build_firmware "RAK_WisMesh_Tag_companion_radio_ble"

  # Seeed Studio SenseCAP T1000-E
  build_firmware "t1000e_companion_radio_ble"

  # Heltec Wireless Paper
  build_firmware "Heltec_Wireless_Paper_companion_radio_ble"

  # Heltec T114
  build_firmware "Heltec_t114_companion_radio_ble"

  # Heltec v3
  build_firmware "Heltec_v3_companion_radio_ble"

  # Heltec v4 (FEM on is the default build)
  build_firmware "heltec_v4_companion_radio_ble"

  # Heltec Mesh Node T096 (FEM on is the default build)
  build_firmware "Heltec_t096_companion_radio_ble"

  # Heltec Vision Master E213
  build_firmware "Heltec_E213_companion_radio_ble"

  # Heltec Vision Master E290
  build_firmware "Heltec_E290_companion_ble"

  # ProMicro nRF52 (fakeTec)
  build_firmware "ProMicro_companion_radio_ble"

  # RAK WisBlock 4631
  build_firmware "RAK_4631_companion_radio_ble"

  # Seeed Studio Xiao nRF52 WIO
  build_firmware "Xiao_nrf52_companion_radio_ble"

  # LilyGo T-Beam 1W
  build_firmware "LilyGo_TBeam_1W_companion_radio_ble"

  # LilyGo T-Beam SX1262 / T-Beam 1.2 SX1276
  build_firmware "Tbeam_SX1262_companion_radio_ble"
  build_firmware "Tbeam_SX1276_companion_radio_ble"

  # MTL-1 / MTL-2
  build_firmware "MTL_1_companion_radio_ble"
  build_firmware "MTL_1_SX1268_companion_radio_ble"

  build_firmware "MTL_2_sx1262_sh1106_companion_radio_ble"
  build_firmware "MTL_2_sx1262_ssd1306_companion_radio_ble"
  build_firmware "MTL_2_sx1268_sh1106_companion_radio_ble"
  build_firmware "MTL_2_sx1268_ssd1306_companion_radio_ble"

}

build_room_server_firmwares() {

#  # build specific room server firmwares
#  build_firmware "Heltec_v3_room_server"
#  build_firmware "RAK_4631_room_server"

  # build all room server firmwares
  build_all_firmwares_by_suffix "_room_server"

}

build_kiss_modem_firmwares() {

#  # build specific kiss radio firmwares
#  build_firmware "Heltec_v3_kiss_modem"
#  build_firmware "RAK_4631_kiss_modem"

  # build all room server firmwares
  build_all_firmwares_by_suffix "_kiss_modem"

}

build_firmwares() {
  build_companion_firmwares
  build_repeater_firmwares
  build_room_server_firmwares
}

# clean build dir
rm -rf out
mkdir -p out

# handle script args
if [[ $1 == "build-firmware" ]]; then
  TARGETS=${@:2}
  if [ "$TARGETS" ]; then
    for env in $TARGETS; do
      build_firmware $env
    done
  else
    echo "usage: $0 build-firmware <target>"
    exit 1
  fi
elif [[ $1 == "build-matching-firmwares" ]]; then
  if [ "$2" ]; then
     build_all_firmwares_matching $2
  else
     echo "usage: $0 build-matching-firmwares <build-match-spec>"
    exit 1
  fi
elif [[ $1 == "build-firmwares" ]]; then
  build_firmwares
elif [[ $1 == "build-companion-firmwares" ]]; then
  build_companion_firmwares
elif [[ $1 == "build-repeater-firmwares" ]]; then
  build_repeater_firmwares
elif [[ $1 == "build-room-server-firmwares" ]]; then
  build_room_server_firmwares
elif [[ $1 == "build-kiss-radio-firmwares" ]]; then
  build_kiss_modem_firmwares
elif [[ $1 == "get-companion-firmwares-to-build" ]]; then
  get_pio_envs_ending_with_string "_companion_radio_usb"
  get_pio_envs_ending_with_string "_companion_usb"
  get_pio_envs_ending_with_string "_companion_radio_ble"
  get_pio_envs_ending_with_string "_companion_ble"
elif [[ $1 == "get-repeater-firmwares-to-build" ]]; then
  get_pio_envs_ending_with_string "_repeater"
elif [[ $1 == "get-room-server-firmwares-to-build" ]]; then
  get_pio_envs_ending_with_string "_room_server"
fi
