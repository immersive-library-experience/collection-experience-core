// Shared with the CollectionWall OpenStack-2.0 pipeline (CollectionMapperLib, MIT) - keep in sync when tuning.
namespace CollectionKit.Processing
{
    /// <summary>
    /// Minimal principal component analysis via orthogonal (subspace) iteration — no external
    /// linear-algebra dependency.
    ///
    /// Why this exists (2026-07 layout-quality work, "strings of books" issue):
    ///
    /// 1. Anisotropy fix. Sentence-embedding spaces are anisotropic: all vectors point into a narrow
    ///    cone around a shared mean direction, so raw cosine similarities are uniformly high and poorly
    ///    discriminating — UMAP then sees a nearly featureless neighbour structure. Centering the data
    ///    (subtracting the corpus mean, which <see cref="Reduce"/> does implicitly) removes the shared
    ///    component; projecting onto the top principal components keeps the informative directions and
    ///    drops noise dimensions. Re-normalising the reduced rows (<see cref="NormalizeRows"/>) makes
    ///    cosine distance behave well again on the centered data.
    ///
    /// 2. UMAP initialization. Our umap-sharp fork does not implement spectral initialization and
    ///    historically used uniform random init, which fragments clusters and makes the global layout
    ///    arbitrary. The first 2/3 principal components (<see cref="TakeColumns"/> of the reduced data)
    ///    are the standard substitute: a deterministic, globally structured starting layout.
    /// </summary>
    public static class Pca
    {
        /// <summary>
        /// Centers <paramref name="data"/> (subtracts the per-dimension mean) and projects it onto its top
        /// <paramref name="componentCount"/> principal axes. Returns one row per input row, each with
        /// <paramref name="componentCount"/> values, ordered by decreasing explained variance — so column 0
        /// is the most informative direction, making the leading columns directly usable as a UMAP init.
        /// Deterministic for a given <paramref name="seed"/>.
        /// </summary>
        public static float[][] Reduce(float[][] data, int componentCount, int seed = 42)
        {
            var n = data.Length;
            if (n == 0)
                return [];
            var d = data[0].Length;
            var k = Math.Min(componentCount, Math.Min(n, d));

            // Center: subtract the per-dimension mean (this is also the anisotropy fix — see class docs)
            var mean = new double[d];
            foreach (var row in data)
                for (var j = 0; j < d; j++)
                    mean[j] += row[j];
            for (var j = 0; j < d; j++)
                mean[j] /= n;

            var centered = new double[n][];
            for (var i = 0; i < n; i++)
            {
                centered[i] = new double[d];
                for (var j = 0; j < d; j++)
                    centered[i][j] = data[i][j] - mean[j];
            }

            // Covariance matrix (d×d, symmetric)
            var cov = new double[d][];
            for (var j = 0; j < d; j++)
                cov[j] = new double[d];
            foreach (var row in centered)
            {
                for (var j = 0; j < d; j++)
                {
                    if (row[j] == 0) continue;
                    for (var l = j; l < d; l++)
                        cov[j][l] += row[j] * row[l];
                }
            }
            var scale = 1.0 / Math.Max(1, n - 1);
            for (var j = 0; j < d; j++)
            for (var l = j; l < d; l++)
            {
                cov[j][l] *= scale;
                cov[l][j] = cov[j][l];
            }

            // Orthogonal (subspace) iteration: repeatedly multiply an orthonormal basis by the covariance
            // matrix and re-orthonormalise. Converges to the dominant eigenvectors; 60 iterations is far
            // more than needed for visualization purposes (convergence is geometric in the eigengap).
            var rng = new Random(seed);
            var q = new double[k][];
            for (var c = 0; c < k; c++)
            {
                q[c] = new double[d];
                for (var j = 0; j < d; j++)
                    q[c][j] = rng.NextDouble() - 0.5;
            }
            Orthonormalize(q, rng);

            const int iterations = 60;
            for (var it = 0; it < iterations; it++)
            {
                var z = new double[k][];
                for (var c = 0; c < k; c++)
                    z[c] = MultiplySymmetric(cov, q[c]);
                q = z;
                Orthonormalize(q, rng);
            }

            // Order components by decreasing eigenvalue (Rayleigh quotient qᵀCq); orthogonal iteration
            // tends to produce this order already, but make it explicit
            var eigenvalues = new double[k];
            for (var c = 0; c < k; c++)
            {
                var cq = MultiplySymmetric(cov, q[c]);
                for (var j = 0; j < d; j++)
                    eigenvalues[c] += q[c][j] * cq[j];
            }
            var order = Enumerable.Range(0, k).OrderByDescending(c => eigenvalues[c]).ToArray();

            // Project the centered data onto the ordered components
            var result = new float[n][];
            for (var i = 0; i < n; i++)
            {
                result[i] = new float[k];
                for (var c = 0; c < k; c++)
                {
                    var component = q[order[c]];
                    var dot = 0.0;
                    for (var j = 0; j < d; j++)
                        dot += centered[i][j] * component[j];
                    result[i][c] = (float)dot;
                }
            }
            return result;
        }

        /// <summary>
        /// L2-normalises each row (returns new arrays; input is untouched). Use on PCA-reduced vectors before
        /// feeding them to UMAP with cosine distance: after centering, vector magnitudes vary a lot (books close
        /// to the corpus mean have short vectors) and normalising puts all points on the unit sphere so cosine
        /// compares directions only. Rows with near-zero magnitude are returned as-is.
        /// </summary>
        public static float[][] NormalizeRows(float[][] data)
        {
            var result = new float[data.Length][];
            for (var i = 0; i < data.Length; i++)
            {
                var row = (float[])data[i].Clone();
                var norm = MathF.Sqrt(row.Sum(v => v * v));
                if (norm > 1e-8f)
                    for (var j = 0; j < row.Length; j++)
                        row[j] /= norm;
                result[i] = row;
            }
            return result;
        }

        /// <summary>
        /// Returns the first <paramref name="columnCount"/> columns of each row as new arrays.
        /// On PCA-reduced data this extracts the top principal components, e.g. for use as a 2D/3D UMAP init.
        /// </summary>
        public static float[][] TakeColumns(float[][] data, int columnCount)
        {
            var result = new float[data.Length][];
            for (var i = 0; i < data.Length; i++)
                result[i] = data[i][..columnCount];
            return result;
        }

        /// <summary>Modified Gram-Schmidt, in place. Degenerate columns are re-randomised so the basis stays full rank.</summary>
        private static void Orthonormalize(double[][] vectors, Random rng)
        {
            var d = vectors[0].Length;
            for (var c = 0; c < vectors.Length; c++)
            {
                for (var prev = 0; prev < c; prev++)
                {
                    var dot = 0.0;
                    for (var j = 0; j < d; j++)
                        dot += vectors[c][j] * vectors[prev][j];
                    for (var j = 0; j < d; j++)
                        vectors[c][j] -= dot * vectors[prev][j];
                }
                var norm = Math.Sqrt(vectors[c].Sum(v => v * v));
                if (norm < 1e-12)
                {
                    // Column collapsed (e.g. k exceeds the effective rank) — replace with a fresh random
                    // direction and redo the projection for this column
                    for (var j = 0; j < d; j++)
                        vectors[c][j] = rng.NextDouble() - 0.5;
                    c--;
                    continue;
                }
                for (var j = 0; j < d; j++)
                    vectors[c][j] /= norm;
            }
        }

        private static double[] MultiplySymmetric(double[][] matrix, double[] vector)
        {
            var d = vector.Length;
            var result = new double[d];
            for (var j = 0; j < d; j++)
            {
                var row = matrix[j];
                var sum = 0.0;
                for (var l = 0; l < d; l++)
                    sum += row[l] * vector[l];
                result[j] = sum;
            }
            return result;
        }
    }
}
