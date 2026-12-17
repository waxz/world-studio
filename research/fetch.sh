#!/bin/bash
# download the listed arXiv papers, one at a time, politely
cd "$(dirname "$0")/papers"
while read id name; do
  [ -f "$name.pdf" ] && continue
  curl -sSL -A "research-reader/1.0" --max-time 120 -o "$name.pdf" "https://arxiv.org/pdf/$id" || echo "FAILED $id"
  head -c 5 "$name.pdf" | grep -q "%PDF" || { echo "not a pdf: $id"; mv "$name.pdf" "$name.bad"; }
  sleep 4
done <<'LIST'
1901.08652 hwangbo2019_actuator_net
2509.06342 bjelonic2025_pace
2502.10894 fey2025_unsupervised_actuator_net
2505.14266 sobanbabu2025_spi_active
2607.02205 yamamori2026_actuator_reality_shaping
2410.08650 duclusaud2024_extended_friction_servo
2201.08434 tiboni2022_dropo
1906.01728 ramos2019_bayessim
2409.18939 super_nominal_payload_2024
2610.17534 sim4rad_2026
2606.22062 transfer_budget_2026
2510.20808 reality_gap_survey_2025
2503.01255 friction_aware_dr_2025
2510.01708 anymal_isaaclab_to_mujoco_2025
LIST
echo done
