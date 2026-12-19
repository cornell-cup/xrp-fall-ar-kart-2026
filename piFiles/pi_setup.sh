#!/bin/bash
# ============================================================
# pi_setup.sh — XRP kart Pi: joins the AR-Kart router + stable camera stream
#
#   bash pi_setup.sh          install everything (needs internet once)
#   bash pi_setup.sh network  only (re)set WiFi to AR-Kart client mode (offline OK)
#   bash pi_setup.sh wififix  only the WiFi-chip hang fix (offline OK)
#   bash pi_setup.sh check    quick status
#
# The first two ask for the AR-Kart password, unless it's given as
#   KART_PW='...' bash pi_setup.sh
#
# NETWORK: the Pi is a WiFi CLIENT of the AR-Kart router and joins it
# automatically at every boot. The open "XRP-Robot" hotspot is kept as a
# fallback profile (switch with: wifi-mode hotspot / wifi-mode kart).
#
# CAMERA ARCHITECTURE (why it's built this way)
#   MediaMTX's built-in "rpiCamera" source is known to die on the
#   Pi Zero 2 W after 5-20 minutes ("reader is too slow", then the
#   encoder wedges with VIDIOC_QBUF and never recovers). See
#   github.com/bluenviron/mediamtx/issues/5093, closed without a fix.
#
#   So the camera is split into two processes:
#     rpicam-vid  -> camera + hardware H.264 encoder, the official
#                    Raspberry Pi tool (ran 5 min flawlessly on this Pi)
#     MediaMTX    -> only serves the stream (RTSP + WebRTC)
#   They talk over UDP on localhost. UDP never blocks, so a slow WiFi
#   client can no longer stall the encoder: MediaMTX drops frames for
#   that one client and everyone else keeps streaming. If rpicam-vid
#   ever exits, MediaMTX restarts it (runOnInitRestart).
#
# To change resolution / fps / bitrate: edit /usr/local/bin/xrp-camera
# then run: camera-mode restart
# ============================================================

# The kart router (2.4 GHz). The Pi joins this at every boot.
KART_SSID="AR-Kart"
# Its password isn't kept in the repo: give it as KART_PW='...' bash pi_setup.sh,
# or type it when asked
KART_PW="${KART_PW:-}"

# Fallback hotspot, off unless you run: wifi-mode hotspot
SSID="XRP-Robot"
IP="10.42.0.1"
MTX_VER="v1.21.1"

# armv7 = 32-bit Pi OS, arm64 = 64-bit. ("arm64v8" is not a real asset name.)
case "$(uname -m)" in
    aarch64) ARCH=arm64 ;;
    armv6l)  ARCH=armv6 ;;
    *)       ARCH=armv7 ;;
esac

need_kart_pw() {
    [ -n "$KART_PW" ] && return
    read -r -s -p "Password for WiFi '$KART_SSID': " KART_PW; echo
    [ -n "$KART_PW" ] || { echo "No password given."; exit 1; }
}

# ------------------------------------------------------------
check() {
    echo "power:    $(vcgencmd get_throttled 2>/dev/null)   (want throttled=0x0)"
    echo "temp:     $(vcgencmd measure_temp 2>/dev/null)"
    echo "wlan0:    $(ip link show wlan0 >/dev/null 2>&1 && echo present || echo MISSING)"
    echo "network:  $(nmcli -t -f NAME,TYPE connection show --active 2>/dev/null | awk -F: '$2=="802-11-wireless"{print $1}' | head -1)   (want $KART_SSID)"
    echo "ip:       $(hostname -I)"
    echo "mediamtx: $(systemctl is-active mediamtx 2>/dev/null)"
    echo "encoder:  $(pgrep -x rpicam-vid >/dev/null && echo "rpicam-vid running" || echo "not running")"
    echo "restarts: $(journalctl -u mediamtx --since "1 hour ago" 2>/dev/null | grep -c "runOnInit command exited") encoder restart(s) in the last hour"
    echo "watchdog: $(systemctl is-active wifi-watchdog 2>/dev/null), $(awk '/- reconnecting/{n++} END{print n+0}' /var/log/wifi-watchdog.log 2>/dev/null || echo 0) reconnect(s), $(awk '/reloading WiFi driver/{n++} END{print n+0}' /var/log/wifi-watchdog.log 2>/dev/null || echo 0) driver reload(s) so far"
    for a in $(hostname -I); do
        case "$a" in *:*) continue ;; esac   # skip IPv6
        echo "stream:   rtsp://$a:8554/cam"
        echo "browser:  http://$a:8889/cam"
    done
}

# ------------------------------------------------------------
# WiFi chip hang fix. Needs no internet, so it can run on its own:
#   bash pi_setup.sh wififix
#
# The Zero 2 W's WiFi chip talks to the CPU over an SDIO bus. Under
# sustained traffic (video streaming) its firmware can hang: the kernel
# log fills with "brcmf_... err=-110" (timeouts), NetworkManager still
# says "connected", but nothing gets through until reboot. This is a known,
# unfixed Raspberry Pi kernel issue (raspberrypi/linux #5770), and it
# happens on ANY network - hotspot or client - so it is not a network
# problem. Two defences:
#   1. Run the SDIO bus at 25 MHz instead of 50. Far more than the ~1
#      Mbit/s stream needs, and gives the link timing margin.
#   2. A watchdog (see /usr/local/bin/wifi-watchdog) that keeps the
#      connection alive: it reloads the WiFi driver when the chip hangs,
#      reconnects when the network drops or the router stops answering,
#      and reboots only if repeated driver reloads don't help.
wifi_fix() {
    echo "== wifi hang fix =="
    for f in /boot/firmware/config.txt /boot/config.txt; do
        [ -f "$f" ] || continue
        sudo sed -i '/^dtparam=sdio_overclock=/d' "$f"
        echo "dtparam=sdio_overclock=25" | sudo tee -a "$f" >/dev/null
        # Bluetooth shares the WiFi chip and its radio. The kart doesn't use
        # the Pi's Bluetooth (the controller talks to the laptop), so turn it
        # off: less work for the chip, no WiFi/BT airtime sharing.
        grep -q "^dtoverlay=disable-bt" "$f" ||
            echo "dtoverlay=disable-bt" | sudo tee -a "$f" >/dev/null
        break
    done
    sudo systemctl disable --now hciuart >/dev/null 2>&1

    sudo tee /usr/local/bin/wifi-watchdog >/dev/null <<'EOF'
#!/bin/bash
# Keeps the Pi on its WiFi network. Every 5 s it checks:
#   1. WiFi chip firmware hung (kernel "brcmf ... -110")  -> reload driver
#   2. Not on the chosen network, or the router stops answering
#      for ~30 s                                          -> reconnect
#   3. Router is in range but still no connection after
#      ~2 min of reconnecting                             -> reload driver
#      (at most once per 10 min; never reboots for this, so e.g. a
#      changed router password can't cause a reboot loop)
#   3 reloads in 10 min for a FIRMWARE HANG didn't help   -> reboot
# The "chosen network" is whichever WiFi profile is set to start at boot
# (AR-Kart normally; the hotspot after "wifi-mode hotspot"). If the
# router is simply switched off or out of range, it keeps retrying
# quietly instead of reloading or rebooting.
# Log:  cat /var/log/wifi-watchdog.log
LOG=/var/log/wifi-watchdog.log
log() { echo "$(date '+%F %T') $*" >>"$LOG"; }

hung() { journalctl -k -q --since "-12s" 2>/dev/null | grep -qE 'brcmf.*(-110|htclk)'; }

chosen() {   # the WiFi profile set to autoconnect
    nmcli -t -f NAME,TYPE,AUTOCONNECT connection show 2>/dev/null |
        awk -F: '$2=="802-11-wireless" && $3=="yes" {print $1; exit}'
}
active() {   # the WiFi profile currently up
    nmcli -t -f NAME,TYPE connection show --active 2>/dev/null |
        awk -F: '$2=="802-11-wireless" {print $1; exit}'
}
router_ok() {   # can we reach the router? (no default route = just need an IP)
    local gw
    gw=$(ip route show default dev wlan0 2>/dev/null | awk '{print $3; exit}')
    if [ -z "$gw" ]; then
        ip -4 addr show wlan0 2>/dev/null | grep -q 'inet '
        return
    fi
    ping -c1 -W2 "$gw" >/dev/null 2>&1 && return 0
    # Some routers ignore ping. The ping still made the Pi ask for the
    # router's hardware address (ARP); if the router answered that, the
    # link works.
    ip neigh show "$gw" dev wlan0 2>/dev/null | grep -qE 'REACHABLE|DELAY|PROBE'
}
in_range() {   # is the chosen network visible right now?
    nmcli -t -f SSID device wifi list --rescan no 2>/dev/null | grep -qxF "$1"
}

recent=()   # times of recent firmware-hang driver reloads
reload_driver() {   # $1 = reason, $2 = "hang" if the firmware hung
    local now keep t
    now=$(date +%s)
    keep=(); for t in "${recent[@]}"; do [ $((now - t)) -lt 600 ] && keep+=("$t"); done
    recent=("${keep[@]}")
    if [ "$2" = hang ] && [ "${#recent[@]}" -ge 3 ]; then
        log "3 driver reloads in 10 min did not help - rebooting"
        systemctl reboot; exit 0
    fi
    log "$1 - reloading WiFi driver"
    timeout 20 rmmod brcmfmac_wcc 2>/dev/null
    if timeout 20 rmmod brcmfmac && sleep 2 && timeout 20 modprobe brcmfmac; then
        log "driver reloaded"
        [ "$2" = hang ] && recent+=("$now")
        sleep 30                # let NetworkManager reconnect
    else
        log "driver reload failed - rebooting"
        systemctl reboot; exit 0
    fi
}

sleep 60    # let boot finish
log "watchdog started"
bad=0          # consecutive failed checks (~5 s each)
last_down_log=0
last_reset=0   # last driver reload for "unreachable" (max 1 per 10 min)
while sleep 5; do
    # 1. firmware hang (must persist across two checks, not a single blip)
    if hung; then
        sleep 6
        if hung; then reload_driver "WiFi firmware hung" hang; bad=0; continue; fi
    fi

    want=$(chosen)
    [ -z "$want" ] && continue          # nothing set to autoconnect
    have=$(active)
    if [ "$want" = Hotspot ]; then
        [ "$have" = Hotspot ] && ok=1 || ok=0
    else
        [ "$have" = "$want" ] && router_ok && ok=1 || ok=0
    fi

    if [ "$ok" = 1 ]; then
        [ "$last_down_log" -gt 0 ] && log "'$want' connection OK again"
        bad=0; last_down_log=0
        continue
    fi
    bad=$((bad + 1))

    # 2. reconnect after ~30 s down, then again every ~30 s.
    #    Logged the first time, then at most every 10 min (an out-of-range
    #    router would otherwise fill the log).
    if [ $((bad % 6)) -eq 0 ]; then
        now=$(date +%s)
        if [ $((now - last_down_log)) -ge 600 ]; then
            log "'$want' down (on: '${have:-nothing}') - reconnecting"
            last_down_log=$now
        fi
        if timeout 40 nmcli connection up "$want" >/dev/null 2>&1; then
            log "reconnected to '$want'"
        fi
    fi

    # 3. ~2 min of failed reconnects while the router IS in range:
    #    the chip is probably stuck, so reset it (max once per 10 min)
    if [ "$bad" -ge 24 ]; then
        now=$(date +%s)
        if { [ "$want" = Hotspot ] || in_range "$want"; } &&
           [ $((now - last_reset)) -ge 600 ]; then
            reload_driver "'$want' in range but unreachable for ~2 min"
            last_reset=$(date +%s)
        fi
        bad=0
    fi
done
EOF
    sudo chmod +x /usr/local/bin/wifi-watchdog

    sudo tee /etc/systemd/system/wifi-watchdog.service >/dev/null <<'EOF'
[Unit]
Description=Recover hung WiFi firmware

[Service]
ExecStart=/usr/local/bin/wifi-watchdog
Restart=always
RestartSec=10

[Install]
WantedBy=multi-user.target
EOF
    sudo systemctl daemon-reload
    sudo systemctl enable wifi-watchdog >/dev/null 2>&1
    sudo systemctl restart wifi-watchdog
    echo "watchdog installed (log: /var/log/wifi-watchdog.log). Reboot to apply the SDIO clock."
}

# ------------------------------------------------------------
# AR-Kart client mode. Needs no internet:  bash pi_setup.sh network
# Saves the AR-Kart profile (works even when the router is out of range)
# and makes it the only WiFi network joined automatically at boot.
kart_network() {
    need_kart_pw
    echo "== AR-Kart client mode =="
    if ! nmcli -t -f NAME connection show | grep -qx "$KART_SSID"; then
        sudo nmcli connection add type wifi ifname wlan0 \
            con-name "$KART_SSID" ssid "$KART_SSID" >/dev/null
    fi
    # Modified in place, so re-running never loses the connection.
    #   autoconnect-retries 0 / auth-retries 0 = never give up: the Pi
    #     joins as soon as the router is up, whichever boots first, and a
    #     router reboot or a brief drop just means it reconnects.
    #   powersave 2       = radio never dozes (dozing causes dropouts)
    #   cloned-mac permanent = same MAC every time, so the router keeps
    #     giving the Pi the same IP address
    #   ipv6 disabled     = cornellcup2.local always resolves to IPv4
    #     (laptop_fusion / FFmpeg can't use the IPv6 link-local address)
    # The wifi-watchdog service (wififix) adds active monitoring on top.
    sudo nmcli connection modify "$KART_SSID" \
        802-11-wireless.mode infrastructure \
        802-11-wireless.ssid "$KART_SSID" \
        802-11-wireless.powersave 2 \
        wifi-sec.key-mgmt wpa-psk \
        wifi-sec.psk "$KART_PW" \
        ipv4.method auto \
        connection.autoconnect yes \
        connection.autoconnect-priority 300 \
        connection.autoconnect-retries 0 \
        connection.auth-retries 0 \
        802-11-wireless.cloned-mac-address permanent \
        ipv6.method disabled
    # Only AR-Kart starts at boot: every other saved WiFi profile
    # (hotspot, CornellCup-Web, phone...) stays saved but off.
    for c in $(nmcli -t -f NAME,TYPE connection show |
               awk -F: '$2=="802-11-wireless" {print $1}'); do
        [ "$c" = "$KART_SSID" ] && continue
        sudo nmcli connection modify "$c" connection.autoconnect no
    done
    echo "Saved '$KART_SSID' as the only boot network."
    # Switching networks drops an SSH session that came in over another
    # network, so only switch right now when run from the Pi's own keyboard.
    if [ -z "$SSH_CONNECTION" ]; then
        sudo nmcli device wifi rescan >/dev/null 2>&1; sleep 3
        sudo nmcli connection up "$KART_SSID" ||
            echo "'$KART_SSID' not reachable right now - it will join automatically when it is."
    else
        echo "(Over SSH: not switching now. It joins '$KART_SSID' after: sudo reboot)"
    fi
}

# ------------------------------------------------------------
setup() {
    need_kart_pw   # asked now, not after the long install
    if ! ip link show wlan0 >/dev/null 2>&1; then
        echo "wlan0 missing. Try:"
        echo "  sudo rfkill unblock all"
        echo "  sudo raspi-config nonint do_wifi_country US"
        echo "  sudo reboot"
        exit 1
    fi

    # The hotspot has no internet. If an earlier run left it active,
    # apt and the download below would fail with confusing errors.
    if ! ping -c 1 -W 3 github.com >/dev/null 2>&1; then
        echo "No internet. Setup needs it once, for packages + MediaMTX."
        echo "The AR-Kart router only has internet if its WAN port is plugged in."
        echo "Run setup once on a network that has internet. If the Pi is on"
        echo "its own hotspot, switch to a real network:"
        echo "  sudo nmcli connection modify Hotspot connection.autoconnect no"
        echo "  sudo nmcli connection down Hotspot"
        echo "  sudo nmcli device wifi connect \"PhoneHotspot\" password \"pw\""
        echo "then re-run: bash pi_setup.sh"
        exit 1
    fi

    echo "== packages =="
    sudo apt-get update -qq
    sudo apt-get install -y -qq network-manager rpicam-apps wget
    sudo systemctl enable --now NetworkManager

    echo "== wifi stability =="
    # Without a country code the radio can come up rfkill-blocked, which
    # is one way wlan0 "disappears".
    command -v raspi-config >/dev/null && sudo raspi-config nonint do_wifi_country US
    # WiFi power-save makes the radio doze between packets: it causes
    # random client dropouts and latency spikes. Off for every connection,
    # hotspot and client mode alike.
    # The filename MUST sort after "default-wifi-powersave-on.conf", which
    # the network-manager package ships with power-save ON. conf.d files
    # load alphabetically and later ones win, so "10-..." or "99-..." get
    # silently overridden. Only a "zz-" name actually takes effect.
    sudo rm -f /etc/NetworkManager/conf.d/10-no-powersave.conf \
               /etc/NetworkManager/conf.d/10-xrp-no-powersave.conf
    printf '[connection]\nwifi.powersave = 2\n' |
        sudo tee /etc/NetworkManager/conf.d/zz-xrp-no-powersave.conf >/dev/null

    echo "== camera enable =="
    for f in /boot/firmware/config.txt /boot/config.txt; do
        [ -f "$f" ] || continue
        grep -q "^camera_auto_detect=1" "$f" ||
            echo "camera_auto_detect=1" | sudo tee -a "$f" >/dev/null
        break
    done

    echo "== mediamtx =="
    TAR="mediamtx_${MTX_VER}_linux_${ARCH}.tar.gz"
    mkdir -p /var/tmp/mtx
    # --continue resumes a partial download; --timeout stops it hanging.
    wget --continue --timeout=30 --tries=5 -q --show-progress \
         -O "/var/tmp/mtx/$TAR" \
         "https://github.com/bluenviron/mediamtx/releases/download/${MTX_VER}/${TAR}" \
      || { echo "download failed - re-run to resume"; exit 1; }
    tar -xzf "/var/tmp/mtx/$TAR" -C /var/tmp/mtx mediamtx \
      || { echo "bad archive - delete /var/tmp/mtx and re-run"; exit 1; }
    sudo systemctl stop mediamtx 2>/dev/null
    sudo install -m 0755 /var/tmp/mtx/mediamtx /usr/local/bin/mediamtx

    echo "== camera test =="
    # Proves the camera, hardware encoder and libav MPEG-TS output all work
    # BEFORE anything depends on them. libav is a build-time option in
    # rpicam-apps; if it's missing we want to know now, not in 5 minutes.
    rm -f /tmp/xrp-camtest.ts
    # Same camera settings as the real encoder below, so an option this
    # rpicam-apps version doesn't support is caught here, not at runtime.
    timeout 15 rpicam-vid -t 3000 -n \
        --mode 2304:1296:10:P \
        --width 1280 --height 720 --framerate 30 \
        --autofocus-mode manual --lens-position 2.0 \
        --shutter 8000 --denoise cdn_off \
        --bitrate 2000000 --intra 15 --inline --flush \
        --profile baseline --level 4.2 --low-latency \
        --codec libav --libav-format mpegts -o /tmp/xrp-camtest.ts >/tmp/xrp-camtest.log 2>&1
    SIZE=$(stat -c%s /tmp/xrp-camtest.ts 2>/dev/null || echo 0)
    SYNC=$(head -c1 /tmp/xrp-camtest.ts 2>/dev/null | od -An -tx1 | tr -d ' ')
    if [ "$SIZE" -gt 20000 ] && [ "$SYNC" = "47" ]; then
        echo "camera OK ($SIZE bytes of MPEG-TS in 3s)"
    else
        echo "CAMERA TEST FAILED. rpicam-vid said:"
        tail -5 /tmp/xrp-camtest.log
        echo
        echo "  'Unrecognised codec libav' -> sudo apt install --reinstall rpicam-apps"
        echo "  'no cameras available'      -> reseat the ribbon, then reboot"
        echo "  'unrecognised option' (--low-latency etc.) -> sudo apt update && sudo apt full-upgrade"
        exit 1
    fi

    echo "== camera encoder =="
    sudo tee /usr/local/bin/xrp-camera >/dev/null <<'EOF'
#!/bin/bash
# Camera encoder, launched and supervised by MediaMTX.
# Tune here, then: camera-mode restart
# For the Camera Module 3 Wide (imx708_wide). The laptop's camera calibration
# (fusion_config.py, ar_camera.gd) is for exactly this view: after changing
# --mode, the size, focus or rotation, calibrate again (calibrate_camera.py).
#   --mode 2304:1296 = the full wide view, scaled to 1280x720. 1536:864 is a
#                      centre crop with the same output size: no error, but
#                      the calibration is wrong
#   --lens-position 2.0 = focus fixed at 0.5 m, so it doesn't hunt while driving
#   --shutter 8000   = 8 ms, less motion blur. Raise it if the picture is too dark
#   --intra 15       = keyframe every 0.5 s, so glitches clear quickly
#   --profile baseline --low-latency --flush = no frame buffering in the encoder
#   bitrate          = lower it if viewers see stutter over WiFi
# The camera is mounted upside down; the game corrects for it, so no --rotation.
# Stay at 30 fps: the laptop uses at most 30, and more adds heat and WiFi load.
exec rpicam-vid -t 0 -n \
    --mode 2304:1296:10:P \
    --width 1280 --height 720 --framerate 30 \
    --autofocus-mode manual --lens-position 2.0 \
    --shutter 8000 --denoise cdn_off \
    --bitrate 2000000 --intra 15 --inline --flush \
    --profile baseline --level 4.2 --low-latency \
    --codec libav --libav-format mpegts \
    -o "udp://127.0.0.1:9000?pkt_size=1316"
EOF
    sudo chmod +x /usr/local/bin/xrp-camera

    sudo mkdir -p /etc/mediamtx
    sudo tee /etc/mediamtx/mediamtx.yml >/dev/null <<'EOF'
logLevel: info

# Only the two protocols we use. The rest (including MoQ, which makes
# TLS certificates at startup) are off to save RAM on the Zero 2 W.
rtsp: true
rtspAddress: :8554
webrtc: true
webrtcAddress: :8889
hls: false
rtmp: false
srt: false
moq: false

paths:
  cam:
    # Receive MPEG-TS from rpicam-vid on localhost...
    source: udp+mpegts://127.0.0.1:9000
    # ...which MediaMTX launches, and relaunches if it ever exits.
    runOnInit: /usr/local/bin/xrp-camera
    runOnInitRestart: yes
EOF

    sudo tee /etc/systemd/system/mediamtx.service >/dev/null <<'EOF'
[Unit]
Description=MediaMTX
After=network-online.target

[Service]
ExecStart=/usr/local/bin/mediamtx /etc/mediamtx/mediamtx.yml
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
    sudo systemctl daemon-reload
    sudo systemctl disable --now mediamtx >/dev/null 2>&1

    wifi_fix

    echo "== fallback hotspot =="
    # Saved but NOT started at boot (AR-Kart is the boot network).
    # Modified in place, never deleted. Turn it on with: wifi-mode hotspot
    nmcli -t -f NAME connection show | grep -qx Hotspot ||
        sudo nmcli connection add type wifi ifname wlan0 con-name Hotspot ssid "$SSID" >/dev/null
    sudo nmcli connection modify Hotspot \
        802-11-wireless.mode ap \
        802-11-wireless.band bg \
        802-11-wireless.channel 6 \
        802-11-wireless.powersave 2 \
        802-11-wireless.ssid "$SSID" \
        ipv4.method shared \
        ipv4.addresses "$IP/24" \
        connection.autoconnect no \
        connection.autoconnect-priority 100 \
        connection.autoconnect-retries 0
    # autoconnect-retries 0 = retry forever. The default gives up after
    # 4 failed attempts, so if WiFi firmware is slow at boot the hotspot
    # simply never appears. That's the "sometimes it doesn't come up".
    sudo nmcli connection modify Hotspot remove 802-11-wireless-security 2>/dev/null

    echo "== helpers =="
    sudo tee /usr/local/bin/wifi-mode >/dev/null <<'EOF'
#!/bin/bash
# Which network the Pi joins. NetworkManager restores the choice at boot.
#   wifi-mode                       show current network + IP
#   wifi-mode kart                  join AR-Kart (the normal setting)
#   wifi-mode client SSID [pw]      join another network instead
#   wifi-mode hotspot               become the open XRP-Robot hotspot
only_autoconnect() {   # let exactly one WiFi profile start at boot
    for c in $(nmcli -t -f NAME,TYPE connection show |
               awk -F: '$2=="802-11-wireless" {print $1}'); do
        if [ "$c" = "$1" ]; then
            sudo nmcli connection modify "$c" connection.autoconnect yes \
                connection.autoconnect-retries 0
        else
            sudo nmcli connection modify "$c" connection.autoconnect no
        fi
    done
}
case "$1" in
  hotspot)
    only_autoconnect Hotspot
    sudo nmcli connection up Hotspot
    ;;
  kart|client)
    ssid="$2"; [ "$1" = kart ] && ssid="AR-Kart"
    [ -z "$ssid" ] && { echo "usage: wifi-mode client <SSID> [password]"; exit 1; }
    sudo nmcli device wifi rescan >/dev/null 2>&1; sleep 3
    sudo nmcli connection down Hotspot 2>/dev/null
    if nmcli -t -f NAME connection show | grep -qx "$ssid" && [ -z "$3" ]; then
        # saved profile (pi_setup.sh saves AR-Kart): reuse it
        only_autoconnect "$ssid"
        sudo nmcli connection up "$ssid"
    else
        if [ -n "$3" ]; then sudo nmcli device wifi connect "$ssid" password "$3"
        else sudo nmcli device wifi connect "$ssid"; fi
        only_autoconnect "$ssid"
    fi
    ;;
  *) nmcli connection show --active; echo "IP: $(hostname -I)"; exit 0 ;;
esac
echo "IP: $(hostname -I)"
EOF
    sudo chmod +x /usr/local/bin/wifi-mode

    sudo tee /usr/local/bin/camera-mode >/dev/null <<'EOF'
#!/bin/bash
urls() {
    for a in $(hostname -I); do
        case "$a" in *:*) continue ;; esac
        echo "  rtsp://$a:8554/cam"
        echo "  http://$a:8889/cam   (browser)"
    done
}
case "$1" in
  on)      sudo systemctl enable --now mediamtx; sleep 3; urls ;;
  off)     sudo systemctl disable --now mediamtx; echo off ;;
  restart) sudo systemctl restart mediamtx; sleep 3; urls ;;
  logs)    sudo journalctl -u mediamtx -f ;;
  *)       systemctl status mediamtx --no-pager ;;
esac
EOF
    sudo chmod +x /usr/local/bin/camera-mode

    kart_network

    echo
    echo "Done. The Pi joins WiFi '$KART_SSID' at every boot. Next:"
    echo "  sudo reboot"
    echo "  (put the laptop on '$KART_SSID' too)"
    echo "  ssh $(whoami)@$(hostname).local"
    echo "  camera-mode on"
}

case "$1" in
    check)   check ;;
    wififix) wifi_fix ;;
    network) kart_network ;;
    "")      setup ;;
    *)       echo "usage: bash pi_setup.sh [check|network|wififix]"; exit 1 ;;
esac
