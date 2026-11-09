#!/usr/bin/env bash
# Publish the repository and the PX4 branch (run by hand: these pushes need the GitHub
# account; the automation that produced the repo was not allowed to push).
#
#   bash scripts/publish.sh
#
# 1. push the PX4 branch to the gfloresc/PX4-Autopilot repository,
# 2. register PX4-Autopilot as a submodule of this repo pointing at that branch,
# 3. create the private GitHub repository and push main.
set -euo pipefail
cd "$(dirname "$0")/.."

echo "== 1. PX4 branch -> gfloresc/PX4-Autopilot (feature/quat-lipschitz-att)"
git -C PX4-Autopilot push -u gfloresc feature/quat-lipschitz-att

echo "== 2. PX4-Autopilot as a submodule (existing checkout is adopted as is)"
if ! git config --file .gitmodules --get submodule.PX4-Autopilot.url >/dev/null 2>&1; then
  git submodule add -b feature/quat-lipschitz-att https://github.com/gfloresc/PX4-Autopilot.git PX4-Autopilot
  git commit -m "PX4-Autopilot as a submodule (gfloresc fork, branch feature/quat-lipschitz-att)"
fi

echo "== 3. private repository gfloresc/quaternion-attitude-sitl"
if ! git remote get-url origin >/dev/null 2>&1; then
  gh repo create gfloresc/quaternion-attitude-sitl --private \
    --description "PX4 SITL validation of a Lipschitz quaternion attitude controller (x500, Gazebo Harmonic)" \
    --source=. --remote=origin
fi
git push -u origin main
echo "done: $(git remote get-url origin) @ $(git rev-parse --short HEAD)"
