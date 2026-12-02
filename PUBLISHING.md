# Contents of this snapshot

Published 2026-12-02 from the private development repository (CollectionKit, commit `4988c06c9c`), as a snapshot
without its history. Work in progress lands on `next`; `main` follows at the milestones.

- `docs/bundle-format.md`
- `sensors/sensor-service` (71 files)
- `src/CollectionKit.Core` (9 files)
- `src/CollectionKit.Core.Tests` (3 files)
- `src/CollectionKit.Embeddings` (3 files)
- `src/CollectionKit.Embeddings.Tests` (2 files)
- `src/CollectionKit.Explorer` (13 files)
- `src/CollectionKit.Explorer.Tests` (15 files)
- `src/CollectionKit.Journey` (2 files)
- `src/CollectionKit.Lidar` (19 files)
- `src/CollectionKit.Lidar.Tests` (15 files)
- `src/CollectionKit.Processing` (15 files)
- `src/CollectionKit.Processing.Tests` (3 files)
- `src/CollectionKit.Rendering` (11 files)
- `tools/kiosk` (3 files)
- `tools/monitor` (4 files)
- `vendor/UMAP` (17 files)

## Build

```
dotnet build collection-experience-core.slnx -c Release
dotnet test collection-experience-core.slnx -c Release
```

The sensor service is Python 3.11 (`sensors/sensor-service`, `requirements.txt`, tests with `python -m pytest`).
The monitor uploader needs only the Python 3 standard library (`tools/monitor`, tests with
`python -m unittest tools/monitor/test_uploader.py`).

## What is not here

Collection content (bundles, covers, newspaper pages, music data), sensor recordings and camera images are not
published: the installations fetch content from its source, and recordings may show people. The private plug-ins
(CollectionProviders) are optional and no project result; the installation profiles do not use them.
