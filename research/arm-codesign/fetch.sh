#!/bin/bash
# downloads the papers of papers.txt into ./papers, one at a time
cd "$(dirname "$0")" && mkdir -p papers
while read -r name url; do
  [ -s "papers/$name" ] && continue
  curl -sSL -A "research-reader/1.0" --max-time 90 -o "papers/$name" "$url"
  head -c 5 "papers/$name" | grep -q "%PDF" || { echo "not a pdf: $url"; rm -f "papers/$name"; }
  sleep 3
done < papers.txt
