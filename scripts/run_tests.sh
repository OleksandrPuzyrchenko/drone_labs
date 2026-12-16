#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
PKG_DIR="$PROJECT_ROOT/src/fpv_course_project"

export PYTHONPATH="$PKG_DIR:${PYTHONPATH:-}"

cd "$PKG_DIR"
python3 -m pytest \
  -v \
  --cov=fpv_course_project \
  --cov-report=term-missing \
  --cov-config=.coveragerc \
  test/

