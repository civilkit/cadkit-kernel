# Error and warning messages

Every error and warning on the wire is `["F3", {"code": "...", "params": {...}}]`. Besides the code-specific
params (`maxSize`, `faces`, ...), `params` carries these additive fields:

| field | meaning |
|---|---|
| `cause` | one plain sentence (at most 110 characters): what is wrong, in the user's words |
| `action` | one imperative sentence (at most 100 characters) fitted to this case; absent when no honest action exists (warnings and info only) |
| `values` | `{name: {v, unit}}`: the numbers the sentences use (`max` is the largest size that builds), for a "Use 4.2 mm" button |
| `severity` | `error`, `warning` or `info` |
| `where` | entity ids for the viewport highlight (never printed) |
| `fields` | editor fields to focus |

`detail` and `hint` are unchanged and stay developer and agent text (ids, JSON keys, algorithm words). Show people
`cause` and `action`; show `detail` only in a collapsed details block.

## Where the text comes from

`crates/ck-model/src/messages_table.rs` is the one registry. A code has one or more rows; the first row whose
`when` (a substring of `detail`) and `needs` (a number the params must hold: `max`, `min`, or a param name) apply
wins, so a sub-case gets its own cause and an action that fits it (`blendUnsupported` has one row per sub-case).
A call site may set any field itself with the `FeatureError` builder (`.cause()`, `.action()`, `.severity()`,
`.at()`, `.fields()`, `.value()`); what it sets wins over the registry. The fields are added in one place,
`FeatureError::wire_params`, used by `RegenError::to_json` and the combine reply.

`docs/error_codes.json` is generated from the table: run `tools/gen_error_codes.sh`.

## The quality test

`cargo test -p ck-model --test error_messages` applies the rules of `tools/msg-rules.json` (forbidden words,
ids, camelCase words, lengths, imperative action, no alarm words, glossary, number format) to every row, checks
that `docs/error_codes.json` is current, and that every code in the sources has a row. Known violations are
listed in `tools/ci/msg-baseline-kernel.txt`; the test fails on a new violation and on an entry that no longer
applies, so the file only shrinks (`UPDATE_MSG_BASELINE=1` rewrites it; a reviewer approves a growing file).

## Writing a message

Cause: what is wrong, in words the field labels use (face, edge, sketch, outline, radius, depth, wall). Action:
what to do, with a number when the kernel has one (`{max}`). The action must fit the case: do not offer a
chamfer where the chamfer fails too. If no honest action exists for an error, leave it out and the test lists it.
