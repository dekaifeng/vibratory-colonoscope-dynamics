#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [[ -f .venv/bin/activate ]]; then
    . .venv/bin/activate
fi
ruff check .
pytest -q
vibro-colonoscope-study --output-dir /tmp/vibratory-colonoscope-results
vibro-colonoscope-course-study --output-dir /tmp/vibratory-colonoscope-course-results --trials 2
vibro-colonoscope-geometry-study \
    --output-dir /tmp/vibratory-colonoscope-geometry-results \
    --training-trials 1 \
    --validation-trials 1
