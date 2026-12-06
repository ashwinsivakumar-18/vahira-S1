#!/usr/bin/env bash
# One-shot rename: amr100 / AMR100 -> vahira / Vahira-S1 across the whole workspace.
# Keeps git history (git mv). Run from anywhere:  bash tools/rename_to_vahira.sh
set -euo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
cd "$WS"

mvf() { mkdir -p "$(dirname "$2")"; git mv -k "$1" "$2" 2>/dev/null; [ -e "$1" ] && mv "$1" "$2"; return 0; }

echo "== remove superseded launch files"
for f in amr100_description/launch/display.launch.py amr100_bringup/launch/robot.launch.py \
         amr100_simport/launch/hwsim.launch.py; do
  [ -e "$f" ] && { git rm -q --cached "$f" 2>/dev/null || true; rm -f "$f"; }
done
rmdir amr100_description/launch amr100_simport/launch 2>/dev/null || true

echo "== rename files (deepest first), then package folders"
find . -path ./.git -prune -o -path ./build -prune -o -path ./install -prune -o -path ./log -prune \
     -o -depth \( -name '*amr100*' -o -name '*AMR100*' \) -print |
while read -r p; do
  d=$(dirname "$p"); b=$(basename "$p")
  nb=$(echo "$b" | sed -e 's/AMR100_Kitting/Vahira_S1_Kitting/g' -e 's/amr100/vahira/g' -e 's/AMR100/Vahira_S1/g')
  [ "$b" != "$nb" ] && mvf "$p" "$d/$nb" && echo "  $p -> $d/$nb"
done

echo "== rewrite text"
grep -rIl --exclude-dir={.git,build,install,log,src_ext} -e amr100 -e AMR100 -e Amr100 . |
grep -v 'tools/rename_to_vahira.sh' |
while read -r f; do
  perl -CSD -pi -e '
    s/vahira-S1 \x{2014} AMR100 kitting AMR/vahira-S1 \x{2014} kitting AMR/g;
    s/AMR100 \(vahira-S1\)/Vahira-S1/g;
    s/AMR100_Kitting/Vahira_S1_Kitting/g;
    s/Amr100/Vahira/g;
    s/AMR100/Vahira-S1/g;
    s/amr100/vahira/g;
  ' "$f"
  echo "  $f"
done

echo "== drop old build artefacts"
rm -rf build/amr100_* install/amr100_*

echo "== leftovers (should be empty):"
grep -rIn --exclude-dir={.git,build,install,log,src_ext} -e amr100 -e AMR100 -e Amr100 . | grep -v rename_to_vahira.sh || true
chmod +x vahira_bringup/scripts/setup_can.sh vahira_hardware/scripts/fake_cia402_drive.py \
         vahira_simport/scripts/vahira_drive_sim.py tools/*.sh
echo "done. Next: colcon build --symlink-install && bash tools/check_all.sh 1 2 3 4 5"
