#!/usr/bin/env bash
# Download only the Group14 bags that contain IMU topics (see docs/DATA_NOTES.md). Resumable (curl -C -).
# Usage: SHARE_TOKEN=<token> bash scripts/download_group14.sh   (token = last part of the share URL)
set -u
cd "$(dirname "$0")/../data/raw"
B=https://surfdrive.surf.nl/public.php/webdav
for f in "Group%2014/_202611301638.46.bag" "2026ppdgroup14/_202611301428.10.bag" "2026ppdgroup14/_202611301431.19.bag" "2026ppdgroup14/_202611301433.36.bag"; do
  d=$(echo "${f%%/*}" | sed 's/%20/_/g'); mkdir -p "$d"
  until curl -s -f -C - -u "$SHARE_TOKEN:" -o "$d/${f##*/}" "$B/$f"; do echo "retry $f"; sleep 10; done
  echo "done $f"
done
