# Vendored: umap-sharp (UMAP)

Upstream: https://github.com/curiosity-ai/umap-csharp (MIT, © Curiosity GmbH — LICENSE alongside).
Vendored from the CollectionWall fork (`CollectionWall/umap-sharp`), July 2026.

Local modifications relative to upstream:

1. **`Tree.cs`** — recursion-depth cap (`q > 2048`) in `EuclideanRandomProjectionSplit` to prevent
   infinite recursion when the dataset contains (near-)duplicate points.
2. **`Umap.cs`** — `minDist` / `spread` constructor parameters backed by a dependency-free
   least-squares curve fit (`FitABParams`); upstream only supported the hard-coded default (1, 0.1).
   Larger `minDist` (0.3–0.8) keeps cluster members individually visible on installation walls.
3. **`Umap.cs`** — optional `initialEmbedding` argument on `InitializeFit` (e.g. top PCA components)
   as a substitute for the spectral initialization this port lacks; without it the random init
   fragments clusters and shuffles the global arrangement between runs.

Why vendored instead of a package reference: the patches are not upstream, and the NuGet package
does not include them. Treat this directory as read-only except when syncing with the fork.
