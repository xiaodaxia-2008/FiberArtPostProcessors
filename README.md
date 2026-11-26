# FiberArtPostProcessors

This repository distributes the post-processors bundled with FiberArt.

`catalog.json` lists the available versions, their supported FiberArt versions,
and their download paths. Each path is relative to the repository root at the
entry's `commit`. The `sha256` field covers the exact bytes of the script.

Each version has a `postprocessor.json` file next to its script. The
`fiberart.min` bound is inclusive; the optional `fiberart.max_exclusive` bound
is exclusive.
The initial versions were smoke-tested with FiberArt 0.25.2's trajectory
exporter.

When changing a published script, add a new version directory. Commit the
script and its metadata before updating the catalog so the catalog can point
to a fixed commit.
