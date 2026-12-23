#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Sign a program ad hoc with the hypervisor entitlement, then run it. As a
# cargo runner, so that the tests that create a VM can:
#
#   cargo --config "target.aarch64-apple-darwin.runner=['$PWD/crates/virt-worker/sign-run.sh']" \
#       test --release -p virt-worker -- --include-ignored
set -eu
codesign --force --sign - --entitlements "$(dirname "$0")/entitlements.plist" "$1" 2>/dev/null
exec "$@"
