#!/bin/sh
# Regenerate docs/error_codes.json (the registry of every kernel error code with its cause and action templates)
# from crates/ck-model/src/messages_table.rs. The test `error_messages` fails when the file is out of date.
set -e
cd "$(dirname "$0")/.."
UPDATE_ERROR_CODES=1 cargo-queue test -p ck-model --profile fast --test error_messages registry_file_is_current
