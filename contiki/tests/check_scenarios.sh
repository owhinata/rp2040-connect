# SPDX-License-Identifier: Apache-2.0
# Sourced by the run.sh of the differential tests: the transcripts' count of
# scenarios and their ends.  Both sides stopping at the same place would
# give the same transcript; these checks fail then.
#
#   check_count FILE REGEX WANT
#
# FILE has WANT lines that match REGEX (an extended regular expression).
#
#   check_scenarios FILE WANT [END]
#
# FILE has WANT scenarios (lines that start with "scenario "); with END (an
# extended regular expression), each scenario's last line matches END: the
# side ran it to its end.

check_count() {
    local file=$1 regex=$2 want=$3 got
    got=$(grep -Ec -- "$regex" "$file" || true)
    if (( got != want )); then
        printf 'FAIL: %s has %s lines matching "%s", not %s\n' "$file" "$got" "$regex" \
            "$want" >&2
        exit 1
    fi
}

check_scenarios() {
    local file=$1 want=$2 end=${3:-} bad
    check_count "$file" '^scenario ' "$want"
    [[ -z $end ]] && return 0
    bad=$(awk -v end="$end" '
        /^scenario / { if (name != "" && last !~ end) print name; name = $0; last = ""; next }
        { last = $0 }
        END { if (name != "" && last !~ end) print name }' "$file")
    if [[ -n $bad ]]; then
        printf 'FAIL: %s: scenarios without their end:\n%s\n' "$file" "$bad" >&2
        exit 1
    fi
}
