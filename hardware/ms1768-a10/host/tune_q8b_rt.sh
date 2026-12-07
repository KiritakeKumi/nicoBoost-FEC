#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-only
# Qualcomm SC8280XP (Radxa Dragon Q8B) PREEMPT_RT tuning for OCUDU gNB + USRP B210 + MS1768 A10
# CPU 0-3: 2.44 GHz | CPU 4-7: 3.00 GHz big cores
set -u

# 1. Performance governor + disable DRM KMS polling + 32 MiB socket buffers
for f in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
  echo performance > "$f" 2>/dev/null || true
done
echo N > /sys/module/drm_kms_helper/parameters/poll 2>/dev/null || true
sysctl -q -w net.core.wmem_max=33554432 net.core.rmem_max=33554432 \
             net.core.wmem_default=33554432 net.core.rmem_default=33554432 2>/dev/null || true

# 2. Pin B210 USB3 xhci-hcd:usb3 IRQ to dedicated CPU 2 at RTPRIO 99 (above lower_phy_tx=98)
XHCI_IRQ=$(awk '/xhci-hcd:usb3/{sub(/:$/,"",$1); print $1; exit}' /proc/interrupts)
if [ -n "${XHCI_IRQ:-}" ]; then
  echo 2 > "/proc/irq/${XHCI_IRQ}/smp_affinity_list" 2>/dev/null || true
  for pid in $(pgrep -f "irq/${XHCI_IRQ}-"); do
    taskset -cp 2 "$pid" >/dev/null 2>&1 || true
    chrt -f -p 99 "$pid" >/dev/null 2>&1 || true
  done
  echo "Pinned xhci-hcd:usb3 IRQ ${XHCI_IRQ} -> CPU 2 (SCHED_FIFO 99)"
fi

# 3. Pin eth0 IRQs to dedicated CPU 1 at RTPRIO 70
for irq in $(awk '/eth0:/{sub(/:$/,"",$1); print $1}' /proc/interrupts); do
  echo 1 > "/proc/irq/${irq}/smp_affinity_list" 2>/dev/null || true
  for pid in $(pgrep -f "irq/${irq}-"); do
    taskset -cp 1 "$pid" >/dev/null 2>&1 || true
    chrt -f -p 70 "$pid" >/dev/null 2>&1 || true
  done
done
echo "Pinned eth0 IRQs -> CPU 1 (SCHED_FIFO 70)"

# 4. Pin live gNB threads (if PID provided or running)
GNB_PID="${1:-$(pgrep -x gnb | head -n 1)}"
if [ -n "${GNB_PID:-}" ] && kill -0 "$GNB_PID" 2>/dev/null; then
  ps -L -o tid=,cls=,rtprio=,comm= -p "$GNB_PID" | while read -r tid cls rtprio comm; do
    case "$comm" in
      lower_phy_tx*)
        taskset -cp 4 "$tid" >/dev/null 2>&1 || true
        chrt -f -p 98 "$tid" >/dev/null 2>&1 || true
        ;;
      lower_phy_rx*)
        taskset -cp 5 "$tid" >/dev/null 2>&1 || true
        chrt -f -p 96 "$tid" >/dev/null 2>&1 || true
        ;;
      lower_phy_ul*)
        taskset -cp 5 "$tid" >/dev/null 2>&1 || true
        chrt -f -p 97 "$tid" >/dev/null 2>&1 || true
        ;;
      libusb_event)
        taskset -cp 6 "$tid" >/dev/null 2>&1 || true
        chrt -f -p 96 "$tid" >/dev/null 2>&1 || true
        ;;
      radio)
        taskset -cp 6 "$tid" >/dev/null 2>&1 || true
        chrt -f -p 95 "$tid" >/dev/null 2>&1 || true
        ;;
      main_pool*)
        taskset -cp 3,7 "$tid" >/dev/null 2>&1 || true
        chrt -f -p 96 "$tid" >/dev/null 2>&1 || true
        ;;
      uhd_log|io_broker*)
        taskset -cp 0 "$tid" >/dev/null 2>&1 || true
        ;;
      gnb)
        if [ "$cls" = "RR" ] || [ "$rtprio" = "95" ] || [ "$cls" = "FF" ]; then
          # UHD async USB3 TX/RX polling & worker threads (SCHED_RR or RTPRIO 95 SCHED_FIFO)
          taskset -cp 6 "$tid" >/dev/null 2>&1 || true
          chrt -f -p 95 "$tid" >/dev/null 2>&1 || true
        else
          taskset -cp 0 "$tid" >/dev/null 2>&1 || true
        fi
        ;;
    esac
  done
  echo "Pinned gNB PID ${GNB_PID} threads cleanly across 8 cores:"
  ps -L -o tid,psr,rtprio,cls,pcpu,comm -p "$GNB_PID"
fi
