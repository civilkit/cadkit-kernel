# Parasolid XT

The `importXt` request reads a bare Parasolid part file, text (`.x_t`) or neutral binary (`.x_b`). The encoding is told apart by the content, not the name. There is no export.

```json
{"type":"importXt","tag":"x","name":"part","data":"<base64 of the file>"}
```

The reply has the shape of `importStep`: `body` (the solids, a lump each), `surfaces` (sheet bodies, and any body that is not a valid solid, as `import.P<k>`), `errors`, `warnings` (`importStepParts` when there are surface bodies) and `import`:

| Key | Content |
|---|---|
| `format`, `encoding` | `xt`; `text` or `binary` |
| `schema`, `versions` | the schema name in the file and the Parasolid version it gives |
| `solids`, `sheets`, `faces`, `nodes` | counts |
| `unitScale` | 1000: the file's lengths are taken as metres, the unit Parasolid applications write |
| `parts` | as `importStep`; the label is the body's name (`SDL/TYSA_NAME`) when it has one |
| `notes`, `approximations` | what was skipped (wire and general bodies) and any curve or surface that was fitted |
| `faceAttributes`, `bodyAttributes` | face colours, body names and densities, as `importSldprt` |

A part that was imported is saved as an `importBody` feature of format `xt`, whose blob is the file as base64. It gives the same solids and surface bodies.

## What is refused

A refused file answers `body: null`, leaves the tag as it was and gives a message that can be shown to the user (`errors[0][1].params.message`).

* Assemblies: the parts of an assembly are in their own coordinates, and the instance transforms are not applied yet.
* Partition (`.p_t`, `.p_b`) and deltas files.
* Typed and bare (machine dependent) binary.
* A schema that is neither SCH_13006 itself (Parasolid 13 and before) nor embeds its differences from SCH_13006 (14 and later). Some programs that write XT without Parasolid use `SCH_1200000_12006`; those files are refused.
* A newer schema that removes or retypes a field this reader takes.

## The reader

`crates/ck-sldprt` (`xtfile.rs`, `xt.rs`) reads the same node stream that a SolidWorks part holds (see [SolidWorks](sldprt.md) for the geometry that is supported). The text preamble, the text encoding and the node layouts follow Siemens' published Parasolid XT Format Reference; no Parasolid library or code is used.

The tests use files made by the test writer (`xt/synth.rs`) and the transmits inside the sample SolidWorks parts, written again as bare files. Files exported by real CAD programs have not been tried yet.
