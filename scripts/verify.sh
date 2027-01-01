#!/usr/bin/env bash
# Verification entry points for the gnss-parser workspace.
#
# Every stage prints what it checks and exits non-zero when a prerequisite is
# absent. A missing prerequisite is a failure, never a silent skip.
set -euo pipefail

cd "$(dirname "$0")/.."

PINNED_RUST_VERSION="1.101.0"

usage() {
    cat <<'USAGE'
usage: scripts/verify.sh [stage]

stages:
  format      cargo fmt --all --check
  lint        cargo clippy --workspace --all-targets -- -D warnings
  test        cargo test --workspace --all-targets and rustdoc examples
  deps        reject third-party runtime dependencies
  no_std      host compile-level no_std check for both crates (target-level when available)
  fuzz        run the fuzz targets (requires cargo-fuzz and nightly)
  miri        run the workspace tests under Miri (requires nightly and miri)
  all         toolchain pin, format, lint, test, deps, and no_std
USAGE
}

fail() {
    printf 'verify: %s\n' "$1" >&2
    exit 2
}

check_toolchain() {
    local actual
    [ -f rust-toolchain.toml ] || fail "rust-toolchain.toml is missing"
    command -v rustc >/dev/null 2>&1 ||
        fail "rustc is required for the toolchain pin check"
    actual=$(rustc --version | awk '{print $2}')
    [ "$actual" = "$PINNED_RUST_VERSION" ] ||
        fail "rustc $actual does not match the pinned version $PINNED_RUST_VERSION"
    printf 'verify: toolchain rustc %s\n' "$actual"
}

stage_format() {
    printf '==> format: cargo fmt --all --check\n'
    cargo fmt --all --check
}

stage_lint() {
    printf '==> lint: cargo clippy --workspace --all-targets -- -D warnings\n'
    cargo clippy --workspace --all-targets -- -D warnings
}

stage_test() {
    printf '==> test: cargo test --workspace --all-targets\n'
    cargo test --workspace --all-targets
    printf '==> test: cargo test --workspace --doc\n'
    cargo test --workspace --doc
}

stage_deps() {
    printf '==> deps: third-party runtime dependencies\n'
    # The product workspace currently has two first-party crates. Any package
    # outside this list is an unreviewed runtime dependency.
    local foreign
    foreign=$(cargo tree --workspace --edges normal --prefix none |
        awk 'NF { print $1 }' | sort -u | grep -Ev '^(gnss-parser|gnss-state)$' || true)
    if [ -n "$foreign" ]; then
        printf 'verify: unreviewed runtime dependency:\n%s\n' "$foreign" >&2
        exit 2
    fi
    printf 'verify: no third-party runtime dependencies\n'
}

stage_no_std() {
    printf '==> no_std: cargo check -p gnss-parser --no-default-features\n'
    cargo check -p gnss-parser --no-default-features
    printf '==> no_std: cargo check -p gnss-state\n'
    cargo check -p gnss-state
    printf 'verify: host compile-level no_std check passed\n'
    if command -v rustup >/dev/null 2>&1 &&
        rustup target list --installed 2>/dev/null | grep -q '^thumbv7em-none-eabi$'; then
        printf '==> no_std: cargo check -p gnss-parser --no-default-features --target thumbv7em-none-eabi\n'
        cargo check -p gnss-parser --no-default-features --target thumbv7em-none-eabi
        printf '==> no_std: cargo check -p gnss-state --target thumbv7em-none-eabi\n'
        cargo check -p gnss-state --target thumbv7em-none-eabi
        printf 'verify: target-level no_std check passed\n'
    else
        printf 'verify: environment-blocked: target-level no_std check requires a bare-metal target such as thumbv7em-none-eabi\n'
    fi
}

stage_fuzz() {
    printf '==> fuzz: checksum and framing-adjacent targets\n'
    command -v cargo-fuzz >/dev/null 2>&1 ||
        fail "cargo-fuzz is required for the fuzz stage; install it with cargo install cargo-fuzz --locked"
    command -v rustup >/dev/null 2>&1 ||
        fail "rustup is required to select the nightly toolchain that libFuzzer needs"
    rustup toolchain list | grep -q '^nightly' ||
        fail "no nightly toolchain is installed; run rustup toolchain install nightly"

    local seconds="${FUZZ_SECONDS:-30}"
    local path target
    for path in fuzz/fuzz_targets/*.rs; do
        target=$(basename "$path" .rs)
        printf '==> fuzz: %s for %ss\n' "$target" "$seconds"
        (cd fuzz && cargo +nightly fuzz run "$target" -- -max_total_time="$seconds") ||
            fail "fuzz target $target reported a finding"
    done
}

stage_miri() {
    printf '==> miri: cargo +nightly miri test --workspace\n'
    command -v rustup >/dev/null 2>&1 ||
        fail "rustup is required to select the nightly toolchain that Miri needs"
    rustup toolchain list | grep -q '^nightly' ||
        fail "no nightly toolchain is installed; run rustup toolchain install nightly"
    cargo +nightly miri --version >/dev/null 2>&1 ||
        fail "Miri is not installed; run rustup component add --toolchain nightly miri"
    cargo +nightly miri test --workspace
}

case "${1:-all}" in
format) stage_format ;;
lint) stage_lint ;;
test) stage_test ;;
deps) stage_deps ;;
no_std) stage_no_std ;;
fuzz) stage_fuzz ;;
miri) stage_miri ;;
all)
    check_toolchain
    stage_format
    stage_lint
    stage_test
    stage_deps
    stage_no_std
    printf 'verify: all requested stages passed\n'
    ;;
help | -h | --help) usage ;;
*)
    usage >&2
    exit 64
    ;;
esac
