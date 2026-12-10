#!/usr/bin/env bash
set -euo pipefail
OUT="${1:-git_push_history.txt}"
{
  echo "Repository: $(git remote get-url origin 2>/dev/null || echo 'origin not configured')"
  echo "Recorded: $(date -Is)"
  echo
  echo '--- Local commit history ---'
  git --no-pager log --date=iso-strict --pretty=format:'%h | %ad | %an | %s' 2>/dev/null || true
  echo
  echo '--- Push destinations ---'
  git remote -v 2>/dev/null || true
} > "$OUT"
echo "Wrote $OUT"
