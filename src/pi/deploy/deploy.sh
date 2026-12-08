#!/usr/bin/env bash
# Copy the Pi code at the current commit to the suit Pi's ~/embedded_2026.
#
# Usage: src/pi/deploy/deploy.sh [--dry-run] [--local DIR] [HOST]
#
#   HOST         ssh destination: user@address or a ~/.ssh/config alias.
#                Defaults to $PI_HOST.
#   --dry-run    show what would change; change nothing
#   --local DIR  deploy into DIR on this machine instead of a Pi (to test)
#
# Copies src/pi/ and apis/can/python/ from HEAD, never from the working tree,
# and writes DEPLOYED_COMMIT. Never deletes on the Pi, so logs, bench captures
# and other Pi-only files stay. PI_DIR overrides the target folder
# (default embedded_2026, relative to the Pi user's home).
set -euo pipefail

# What gets copied, and the file whose md5 is checked before and after
PATHS="src/pi apis/can/python"
LOOP=src/pi/pi_inference_loop.py

# Defaults from the environment
HOST="${PI_HOST:-}"
PI_DIR="${PI_DIR:-embedded_2026}"
DRY_RUN=0
LOCAL_DIR=""

die() {
    echo "deploy: $*" >&2
    exit 1
}

md5_of() {
    if command -v md5sum > /dev/null 2>&1; then
        md5sum < "$1" | cut -d' ' -f1
    else
        md5 -q < "$1"
    fi
}

# md5 of the loop on the target, or "missing"
target_md5() {
    if [ -n "$LOCAL_DIR" ]; then
        if [ -f "$LOCAL_DIR/$LOOP" ]; then
            md5_of "$LOCAL_DIR/$LOOP"
        else
            echo missing
        fi
    else
        local path
        path=$(printf %q "$PI_DIR/$LOOP")
        # shellcheck disable=SC2029  # path is quoted here on purpose
        ssh "$HOST" "if [ -f $path ]; then md5sum < $path | cut -d' ' -f1; else echo missing; fi"
    fi
}

# Replace DEPLOYED_COMMIT on the target with the text on stdin
write_record() {
    cat > "$STAGE/record/DEPLOYED_COMMIT"
    rsync -rlpc "$STAGE/record/" "$DEST"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --dry-run) DRY_RUN=1 ;;
        --local)
            [ $# -ge 2 ] || die "--local needs a folder"
            LOCAL_DIR="$2"
            shift
            ;;
        -h | --help)
            sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        -*) die "unknown option $1 (see --help)" ;;
        *) HOST="$1" ;;
    esac
    shift
done

if [ -n "$LOCAL_DIR" ]; then
    [ -d "$LOCAL_DIR" ] || die "$LOCAL_DIR is not a folder"
    DEST="$LOCAL_DIR/"
else
    [ -n "$HOST" ] || die "no host: pass HOST or set PI_HOST (see --help)"
    DEST="$HOST:$PI_DIR/"
fi

cd "$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"

# Refuse uncommitted changes in the copied folders: they would not be copied.
# Changes anywhere else don't matter.
git update-index -q --refresh || true
# shellcheck disable=SC2086
if ! git diff-index --quiet HEAD -- $PATHS; then
    git status --short --untracked-files=no -- $PATHS >&2
    die "uncommitted changes in the copied folders; commit or stash them first"
fi

# Untracked files are never copied; list the ones in the copied folders
# shellcheck disable=SC2086
untracked=$(git ls-files --others --exclude-standard -- $PATHS \
    | grep -v -e '__pycache__/' -e '\.pyc$' || true)
if [ -n "$untracked" ]; then
    echo "Not copied (untracked):"
    printf '%s\n' "$untracked" | sed 's/^/  /'
fi

# Export the commit to a staging folder. DEPLOYED_COMMIT is staged on its own,
# so it can be written after the files.
STAGE=$(mktemp -d)
trap 'rm -rf "$STAGE"' EXIT
mkdir "$STAGE/files" "$STAGE/record"
chmod 755 "$STAGE/files" "$STAGE/record"
# shellcheck disable=SC2086
git archive HEAD $PATHS | tar -x -C "$STAGE/files"
expected=$(md5_of "$STAGE/files/$LOOP")

echo "Deploying $(git rev-parse --short HEAD) ($(git log -1 --format=%s)) to $DEST"
echo "pi_inference_loop.py md5 before:   $(target_md5)"
echo "pi_inference_loop.py md5 expected: $expected"

# -c compares by content; no --delete, so Pi-only files stay. Lines starting
# with "." are files whose content is unchanged, so they are not shown.
RSYNC_OPTS=(-rlpc --itemize-changes --exclude=__pycache__)
if [ "$DRY_RUN" -eq 1 ]; then
    RSYNC_OPTS+=(--dry-run)
fi

# Until the copy is checked, DEPLOYED_COMMIT says it's incomplete, so an
# interrupted deploy never names a commit the Pi doesn't fully have.
if [ "$DRY_RUN" -eq 0 ]; then
    echo "commit=incomplete, was deploying $(git rev-parse HEAD)" | write_record
fi

echo "Changed files:"
rsync "${RSYNC_OPTS[@]}" "$STAGE/files/" "$DEST" | { grep -v '^\.' || true; }

# Pi-only scripts in the copied folders, such as hand-copied loops
extra=$(rsync -rlpc --dry-run --itemize-changes --exclude=__pycache__ --delete "$STAGE/files/" "$DEST" \
    | sed -n 's/^\*deleting  *//p' | grep -E '^(src/pi|apis/can/python)/.*\.py$' | sort || true)
if [ -n "$extra" ]; then
    echo "Kept on the target, not in this commit:"
    printf '%s\n' "$extra" | sed 's/^/  /'
fi

if [ "$DRY_RUN" -eq 1 ]; then
    echo "Dry run: nothing changed."
    exit 0
fi

after=$(target_md5)
echo "pi_inference_loop.py md5 after:    $after"
[ "$after" = "$expected" ] || die "md5 after the copy does not match the commit"

{
    echo "commit=$(git rev-parse HEAD)"
    echo "subject=$(git log -1 --format=%s)"
    echo "branch=$(git rev-parse --abbrev-ref HEAD)"
    echo "committed=$(git log -1 --format=%cI)"
    echo "deployed=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    echo "pi_inference_loop_md5=$expected"
} | write_record
echo "Done. DEPLOYED_COMMIT is in ${DEST%/}/"
