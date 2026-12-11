#!/usr/bin/env bash
# Copy the Raybotics team's TeamCode into virtual_robot so it can run on the "Raybot (Raybotics)" bot.
# Usage: ./sync_raybotics.sh [path-to-team-repo]   (default: ../raybotics-FtcRobotController)
# The copy is git-ignored; re-run this whenever the team pushes new code.
set -euo pipefail
cd "$(dirname "$0")"

TEAM_REPO="${1:-../raybotics-FtcRobotController}"
SRC="$TEAM_REPO/TeamCode/src/main/java/org/firstinspires/ftc/teamcode"
DEST="TeamCode/src/org/firstinspires/ftc/teamcode/raybotics"

[ -d "$SRC" ] || { echo "Team code not found at $SRC"; exit 1; }

rm -rf "$DEST" && mkdir -p "$DEST"
# Skip Pedro auto-tuning (needs com.pedropathing.tuning.autotune, which virtual_robot doesn't bundle)
rsync -a --exclude 'pedro/procedures/' --exclude 'pedro/Tuning.java' --exclude '*.md' "$SRC/" "$DEST/"

# Files built into the robot app (e.g. autos/AutoSeraph.pp.json path files). The simulator's
# AssetManager reads them from TeamCode/assets, the way the robot reads them from the app.
ASSETS="$TEAM_REPO/TeamCode/src/main/assets"
rm -rf TeamCode/assets
if [ -d "$ASSETS" ]; then
  mkdir -p TeamCode/assets && rsync -a --exclude .DS_Store "$ASSETS/" TeamCode/assets/
fi

# Simulator-only replacements (e.g. Pedro tuning for the simulated robot instead of the real one)
rsync -a raybotics_sim_overrides/ "$DEST/"

echo "Synced from $(git -C "$TEAM_REPO" rev-parse --abbrev-ref HEAD)@$(git -C "$TEAM_REPO" rev-parse --short HEAD):"
find "$DEST" \( -name '*.java' -o -name '*.kt' \) | sed "s|$DEST/|  |" | sort
if [ -d TeamCode/assets ]; then
  find TeamCode/assets -type f | sed "s|TeamCode/assets/|  assets/|" | sort
fi
