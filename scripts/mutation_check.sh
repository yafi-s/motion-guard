#!/usr/bin/env bash
# Breaks one line of the headers at a time and requires the tests to notice.
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
CXX=${CXX:-c++}
survived=0
# file | test | description | original text | replacement
while IFS='|' read -r file test name from to; do
    [ -n "$file" ] || continue
    rm -rf "$work/include"
    cp -r include "$work/include"
    FROM="$from" TO="$to" python3 - "$work/include/motion_guard/$file" <<'PY'
import os, sys
path = sys.argv[1]
text = open(path, encoding='utf8').read()
assert text.count(os.environ['FROM']) == 1, 'mutation target is not unique: ' + os.environ['FROM']
open(path, 'w', encoding='utf8').write(text.replace(os.environ['FROM'], os.environ['TO']))
PY
    "$CXX" -std=c++20 -O2 -I"$work/include" "tests/$test.cpp" -o "$work/mutant"
    if reason=$(timeout 60 "$work/mutant" 2000 2>&1 >/dev/null); then
        echo "SURVIVED  $name"
        survived=1
    else
        echo "caught    $name -> ${reason:-timeout}"
    fi
done <<'MUTANTS'
rect.hpp|rect_test|motion bound ignores rotation| + spin;|;
rect.hpp|rect_test|rotation bound uses half-length, not half-diagonal|std::abs(turn_a) * reach_a + std::abs(turn_b) * reach_b|std::abs(turn_a) * a.half_length + std::abs(turn_b) * b.half_length
rect.hpp|rect_test|rotation bound 5% too small|std::abs(turn_a) * reach_a + std::abs(turn_b) * reach_b|.95 * (std::abs(turn_a) * reach_a + std::abs(turn_b) * reach_b)
rect.hpp|rect_test|closing speed 2% too small|std::max(0., -dot(gap.axis, travel))|.98 * std::max(0., -dot(gap.axis, travel))
rect.hpp|rect_test|bounding discs 1% too small|reach_a + reach_b + threshold|.99 * (reach_a + reach_b) + threshold
rect.hpp|rect_test|step ignores the margin|value - query.margin - rounding_guard|value - rounding_guard
rect.hpp|rect_test|contact reported at twice the tolerance|value <= threshold|value <= threshold + query.tolerance
rect.hpp|rect_test|closest-feature axis skipped|best.value <= 0|best.value <= 1e9
rect.hpp|rect_test|swept box ignores rotation|first.extent(n) + last.extent(n) + sweep|first.extent(n) + last.extent(n)
rect.hpp|rect_test|heading not wrapped|std::remainder(b.heading - a.heading, 2 * std::numbers::pi)|b.heading - a.heading
geometry.hpp|test|textbook discriminant|aa * radius * radius - cross * cross|bb * bb - aa * (px * px + py * py - radius * radius)
geometry.hpp|test|no broad-phase pad|32 * std::numeric_limits<double>::epsilon() * scale|0 * scale
MUTANTS
exit $survived
