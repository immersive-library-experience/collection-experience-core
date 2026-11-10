using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading.Tasks;
using static UMAP.NNDescent;
using static UMAP.Tree;

namespace UMAP
{
    public sealed class Umap
    {
        private const float SMOOTH_K_TOLERANCE = 1e-5f;
        private const float MIN_K_DIST_SCALE = 1e-3f;

        private readonly float _learningRate = 1f;
        private readonly float _localConnectivity = 1f;
        private readonly float _minDist;
        private readonly int _negativeSampleRate = 5;
        private readonly float _repulsionStrength = 1;
        private readonly float _setOpMixRatio = 1;
        private readonly float _spread;

        private readonly DistanceCalculation _distanceFn;
        private readonly IProvideRandomValues _random;
        private readonly int _nNeighbors;
        private readonly int? _customNumberOfEpochs;
        private readonly ProgressReporter _progressReporter;

        // KNN state (can be precomputed and supplied via initializeFit)
        private int[][] _knnIndices = null;
        private float[][] _knnDistances = null;

        // Internal graph connectivity representation
        private SparseMatrix _graph = null;
        private float[][] _x = null;
        private bool _isInitialized = false;
        private FlatTree[] _rpForest = new FlatTree[0];

        // Projected embedding
        private float[] _embedding;
        private float[][] _initialEmbedding;
        private readonly OptimizationState _optimizationState;

        /// <summary>
        /// The progress will be a value from 0 to 1 that indicates approximately how much of the processing has been completed
        /// </summary>
        public delegate void ProgressReporter(float progress);

        /// <param name="numberOfNeighbors">Size of the k-nearest-neighbour graph that UMAP lays out. This is the main
        /// local-vs-global trade-off: small values (&lt;5) degenerate the graph into chains which embed as long thin
        /// filaments ("strings" of points); larger values emphasise global structure at the cost of local detail.
        /// The useful range is roughly 5-50; 15 (the default, matching the reference Python implementation) is a
        /// good starting point for a few hundred to a few thousand points.</param>
        /// <param name="minDist">Minimum spacing between points in the low-dimensional layout (default 0.1, matching
        /// the reference implementation). Larger values (0.3-0.8) spread cluster members apart, which is useful when
        /// every point must remain individually visible/selectable. Together with <paramref name="spread"/> this
        /// determines the (a, b) parameters of the differentiable membership curve - see <see cref="FindABParams"/>.</param>
        /// <param name="spread">Scale of the embedded points relative to <paramref name="minDist"/> (default 1).
        /// Effectively a zoom factor for cluster size; rarely needs changing.</param>
        public Umap(
            DistanceCalculation distance = null,
            IProvideRandomValues random = null,
            int dimensions = 2,
            int numberOfNeighbors = 15,
            int? customNumberOfEpochs = null,
            ProgressReporter progressReporter = null,
            float minDist = 0.1f,
            float spread = 1f)
        {
            if ((customNumberOfEpochs != null) && (customNumberOfEpochs <= 0))
            {
                throw new ArgumentOutOfRangeException(nameof(customNumberOfEpochs), "if non-null then must be a positive value");
            }
            if (minDist <= 0)
            {
                throw new ArgumentOutOfRangeException(nameof(minDist), "must be a positive value");
            }
            if (spread <= 0)
            {
                throw new ArgumentOutOfRangeException(nameof(spread), "must be a positive value");
            }
            if (minDist > spread)
            {
                throw new ArgumentOutOfRangeException(nameof(minDist), "must not be greater than spread");
            }

            _distanceFn = distance ?? DistanceFunctions.Cosine;
            _random = random ?? DefaultRandomGenerator.Instance;
            _nNeighbors = numberOfNeighbors;
            _optimizationState = new OptimizationState { Dim = dimensions };
            _customNumberOfEpochs = customNumberOfEpochs;
            _progressReporter = progressReporter;
            _minDist = minDist;
            _spread = spread;
        }

        /// <summary>
        /// Initializes fit by computing KNN and a fuzzy simplicial set, as well as initializing the projected embeddings. Sets the optimization state ahead of optimization steps.
        /// Returns the number of epochs to be used for the SGD optimization.
        /// </summary>
        /// <param name="x">The high-dimensional input vectors, one row per point.</param>
        /// <param name="initialEmbedding">Optional starting positions for the low-dimensional layout, one row per input
        /// point with <c>dimensions</c> values per row (e.g. the first 2/3 PCA components of <paramref name="x"/>).
        /// The reference Python implementation defaults to spectral initialization of the fuzzy graph; this port does
        /// not implement that and historically fell back to uniform random init, which lets clusters get torn into
        /// fragments that never rejoin and makes the global arrangement arbitrary and unstable between runs. Supplying
        /// a PCA-based init restores a globally sensible, deterministic starting layout. Values are rescaled so the
        /// largest coordinate magnitude is 10 (the same range the random init uses) with a tiny jitter added to break
        /// exact ties between duplicate points (mirroring the noise the Python implementation adds to PCA init).
        /// When null, the historical uniform random initialization is used.</param>
        public int InitializeFit(float[][] x, float[][] initialEmbedding = null)
        {
            if (initialEmbedding != null)
            {
                if (initialEmbedding.Length != x.Length)
                {
                    throw new ArgumentException($"must have the same number of rows as {nameof(x)} ({x.Length}), but has {initialEmbedding.Length}", nameof(initialEmbedding));
                }
                if ((initialEmbedding.Length > 0) && (initialEmbedding[0].Length != _optimizationState.Dim))
                {
                    throw new ArgumentException($"rows must have {_optimizationState.Dim} values (the configured number of dimensions), but have {initialEmbedding[0].Length}", nameof(initialEmbedding));
                }
            }
            _initialEmbedding = initialEmbedding;

            // We don't need to reinitialize if we've already initialized for this data
            if ((_x == x) && _isInitialized)
            {
                return GetNEpochs();
            }

            // For large quantities of data (which is where the progress estimating is more useful), InitializeFit takes at least 80% of the total time (the calls to Step are
            // completed much more quickly AND they naturally lend themselves to granular progress updates; one per loop compared to the recommended number of epochs)
            ProgressReporter initializeFitProgressReporter = (_progressReporter is null) ? (progress => { }) : ScaleProgressReporter(_progressReporter, 0, 0.8f);

            _x = x;
            if ((_knnIndices is null) && (_knnDistances is null))
            {
                // This part of the process very roughly accounts for 1/3 of the work
                (_knnIndices, _knnDistances) = NearestNeighbors(x, ScaleProgressReporter(initializeFitProgressReporter, 0, 0.3f));
            }

            // This part of the process very roughly accounts for 2/3 of the work (the reamining work is in the Step calls)
            _graph = FuzzySimplicialSet(x, _nNeighbors, _setOpMixRatio, ScaleProgressReporter(initializeFitProgressReporter, 0.3f, 1));

            var (head, tail, epochsPerSample) = InitializeSimplicialSetEmbedding();

            // Set the optimization routine state
            _optimizationState.Head = head;
            _optimizationState.Tail = tail;
            _optimizationState.EpochsPerSample = epochsPerSample;

            // Now, initialize the optimization steps
            InitializeOptimization();
            PrepareForOptimizationLoop();
            _isInitialized = true;

            return GetNEpochs();
        }

        public float[][] GetEmbedding()
        {
            var final = new float[_optimizationState.NVertices][];
            Span<float> span = _embedding.AsSpan();
            for (int i = 0; i < _optimizationState.NVertices; i++)
            {
                final[i] = span.Slice(i * _optimizationState.Dim, _optimizationState.Dim).ToArray();
            }
            return final;
        }

        /// <summary>
        /// Gets the number of epochs for optimizing the projection - NOTE: This heuristic differs from the python version
        /// </summary>
        private int GetNEpochs()
        {
            if (_customNumberOfEpochs != null)
            {
                return _customNumberOfEpochs.Value;
            }

            var length = _graph.Dims.rows;
            if (length <= 2500)
            {
                return 500;
            }
            else if (length <= 5000)
            {
                return 400;
            }
            else if (length <= 7500)
            {
                return 300;
            }
            else
            {
                return 200;
            }
        }

        /// <summary>
        /// Compute the ``nNeighbors`` nearest points for each data point in ``X`` - this may be exact, but more likely is approximated via nearest neighbor descent.
        /// </summary>
        internal (int[][] knnIndices, float[][] knnDistances) NearestNeighbors(float[][] x, ProgressReporter progressReporter)
        {
            var metricNNDescent = MakeNNDescent(_distanceFn, _random);
            progressReporter(0.05f);
            var nTrees = 5 + Round(Math.Sqrt(x.Length) / 20);
            var nIters = Math.Max(5, (int)Math.Floor(Math.Round(Math.Log(x.Length, 2))));
            progressReporter(0.1f);
            var leafSize = Math.Max(10, _nNeighbors);
            var forestProgressReporter = ScaleProgressReporter(progressReporter, 0.1f, 0.4f);
            _rpForest = Enumerable.Range(0, nTrees)
                .Select(i =>
                {
                    forestProgressReporter((float)i / nTrees);
                    return FlattenTree(MakeTree(x, leafSize, i, _random), leafSize);
                })
                .ToArray();
            var leafArray = MakeLeafArray(_rpForest);
            progressReporter(0.45f);
            var nnDescendProgressReporter = ScaleProgressReporter(progressReporter, 0.5f, 1);
            return metricNNDescent(x, leafArray, _nNeighbors, nIters, startingIteration: (i, max) => nnDescendProgressReporter((float)i / max));

            // Handle python3 rounding down from 0.5 discrpancy
            int Round(double n) => (n == 0.5) ? 0 : (int)Math.Floor(Math.Round(n));
        }

        /// <summary>
        /// Given a set of data X, a neighborhood size, and a measure of distance compute the fuzzy simplicial set(here represented as a fuzzy graph in the form of a sparse matrix) associated
        /// to the data. This is done by locally approximating geodesic distance at each point, creating a fuzzy simplicial set for each such point, and then combining all the local fuzzy
        /// simplicial sets into a global one via a fuzzy union.
        /// </summary>
        private SparseMatrix FuzzySimplicialSet(float[][] x, int nNeighbors, float setOpMixRatio, ProgressReporter progressReporter)
        {
            var knnIndices = _knnIndices ?? new int[0][];
            var knnDistances = _knnDistances ?? new float[0][];
            progressReporter(0.1f);
            var (sigmas, rhos) = SmoothKNNDistance(knnDistances, nNeighbors, _localConnectivity);
            progressReporter(0.2f);
            var (rows, cols, vals) = ComputeMembershipStrengths(knnIndices, knnDistances, sigmas, rhos);
            progressReporter(0.3f);
            var sparseMatrix = new SparseMatrix(rows, cols, vals, (x.Length, x.Length));
            var transpose = sparseMatrix.Transpose();
            var prodMatrix = sparseMatrix.PairwiseMultiply(transpose);
            progressReporter(0.4f);
            var a = sparseMatrix.Add(transpose).Subtract(prodMatrix);
            progressReporter(0.5f);
            var b = a.MultiplyScalar(setOpMixRatio);
            progressReporter(0.6f);
            var c = prodMatrix.MultiplyScalar(1 - setOpMixRatio);
            progressReporter(0.7f);
            var result = b.Add(c);
            progressReporter(0.8f);
            return result;
        }

        private static (float[] sigmas, float[] rhos) SmoothKNNDistance(float[][] distances, int k, float localConnectivity = 1, int nIter = 64, float bandwidth = 1)
        {
            var target = Math.Log(k, 2) * bandwidth; // TODO: Use Math.Log2 (when update framework to a version that supports it) or consider a pre-computed table
            var rho = new float[distances.Length];
            var result = new float[distances.Length];
            for (var i = 0; i < distances.Length; i++)
            {
                var lo = 0f;
                var hi = float.MaxValue;
                var mid = 1f;

                // TODO[umap-js]: This is very inefficient, but will do for now. FIXME
                var ithDistances = distances[i];
                var nonZeroDists = ithDistances.Where(d => d > 0).ToArray();
                if (nonZeroDists.Length >= localConnectivity)
                {
                    var index = (int)Math.Floor(localConnectivity);
                    var interpolation = localConnectivity - index;
                    if (index > 0)
                    {
                        rho[i] = nonZeroDists[index - 1];
                        if (interpolation > SMOOTH_K_TOLERANCE)
                        {
                            rho[i] += interpolation * (nonZeroDists[index] - nonZeroDists[index - 1]);
                        }
                    }
                    else
                    {
                        rho[i] = interpolation * nonZeroDists[0];
                    }
                }
                else if (nonZeroDists.Length > 0)
                {
                    rho[i] = Utils.Max(nonZeroDists);
                }

                for (var n = 0; n < nIter; n++)
                {
                    var psum = 0.0;
                    for (var j = 1; j < distances[i].Length; j++)
                    {
                        var d = distances[i][j] - rho[i];
                        if (d > 0)
                        {
                            psum += Math.Exp(-(d / mid));
                        }
                        else
                        {
                            psum += 1.0;
                        }
                    }
                    if (Math.Abs(psum - target) < SMOOTH_K_TOLERANCE)
                    {
                        break;
                    }

                    if (psum > target)
                    {
                        hi = mid;
                        mid = (lo + hi) / 2;
                    }
                    else
                    {
                        lo = mid;
                        if (hi == float.MaxValue)
                        {
                            mid *= 2;
                        }
                        else
                        {
                            mid = (lo + hi) / 2;
                        }
                    }
                }

                result[i] = mid;

                // TODO[umap-js]: This is very inefficient, but will do for now. FIXME
                if (rho[i] > 0)
                {
                    var meanIthDistances = Utils.Mean(ithDistances);
                    if (result[i] < MIN_K_DIST_SCALE * meanIthDistances)
                    {
                        result[i] = MIN_K_DIST_SCALE * meanIthDistances;
                    }
                }
                else
                {
                    var meanDistances = Utils.Mean(distances.Select(Utils.Mean).ToArray());
                    if (result[i] < MIN_K_DIST_SCALE * meanDistances)
                    {
                        result[i] = MIN_K_DIST_SCALE * meanDistances;
                    }
                }
            }
            return (result, rho);
        }

        private static (int[] rows, int[] cols, float[] vals) ComputeMembershipStrengths(int[][] knnIndices, float[][] knnDistances, float[] sigmas, float[] rhos)
        {
            var nSamples = knnIndices.Length;
            var nNeighbors = knnIndices[0].Length;

            var rows = new int[nSamples * nNeighbors];
            var cols = new int[nSamples * nNeighbors];
            var vals = new float[nSamples * nNeighbors];
            for (var i = 0; i < nSamples; i++)
            {
                for (var j = 0; j < nNeighbors; j++)
                {
                    if (knnIndices[i][j] == -1)
                    {
                        continue; // We didn't get the full knn for i
                    }

                    float val;
                    if (knnIndices[i][j] == i)
                    {
                        val = 0;
                    }
                    else if (knnDistances[i][j] - rhos[i] <= 0.0)
                    {
                        val = 1;
                    }
                    else
                    {
                        val = (float)Math.Exp(-((knnDistances[i][j] - rhos[i]) / sigmas[i]));
                    }

                    rows[i * nNeighbors + j] = i;
                    cols[i * nNeighbors + j] = knnIndices[i][j];
                    vals[i * nNeighbors + j] = val;
                }
            }
            return (rows, cols, vals);
        }

        /// <summary>
        /// Initialize a fuzzy simplicial set embedding, using a specified initialisation method and then minimizing the fuzzy set cross entropy between the 1-skeletons of the high and low
        /// dimensional fuzzy simplicial sets.
        /// </summary>
        private (int[] head, int[] tail, float[] epochsPerSample) InitializeSimplicialSetEmbedding()
        {
            var nEpochs = GetNEpochs();
            var graphMax = 0f;
            foreach (var value in _graph.GetValues())
            {
                if (graphMax < value)
                {
                    graphMax = value;
                }
            }

            var graph = _graph.Map(value => (value < graphMax / nEpochs) ? 0 : value);

            // We're not computing the spectral initialization in this implementation until we determine a better eigenvalue/eigenvector computation approach.
            // A caller-supplied initial embedding (see InitializeFit) is the recommended substitute: without it, the
            // uniform random init below gives fragmented, unstable layouts compared to the Python reference.

            _embedding = new float[graph.Dims.rows * _optimizationState.Dim];
            if (_initialEmbedding != null)
            {
                // Rescale so the largest coordinate magnitude is 10, matching the range of the random init below
                // (the optimizer's gradient clipping and learning rate are tuned for that scale)
                var maxAbsolute = 0f;
                foreach (var row in _initialEmbedding)
                {
                    foreach (var value in row)
                    {
                        var absolute = Math.Abs(value);
                        if (absolute > maxAbsolute)
                        {
                            maxAbsolute = absolute;
                        }
                    }
                }
                var expansion = (maxAbsolute > 0) ? (10f / maxAbsolute) : 1f;
                for (var i = 0; i < _initialEmbedding.Length; i++)
                {
                    for (var d = 0; d < _optimizationState.Dim; d++)
                    {
                        // Tiny jitter breaks exact ties between duplicate points so that the repulsion gradient
                        // (which is zero at distance zero) can separate them
                        _embedding[(i * _optimizationState.Dim) + d] = (_initialEmbedding[i][d] * expansion) + ((_random.NextFloat() - 0.5f) * 0.002f);
                    }
                }
            }
            else
            {
                SIMDint.Uniform(ref _embedding, 10, _random);
            }

            // Get graph data in ordered way...
            var weights = new List<float>();
            var head = new List<int>();
            var tail = new List<int>();
            foreach (var (row, col, value) in graph.GetAll())
            {
                if (value != 0)
                {
                    weights.Add(value);
                    tail.Add(row);
                    head.Add(col);
                }
            }
            ShuffleTogether(head, tail, weights);
            return (head.ToArray(), tail.ToArray(), MakeEpochsPerSample(weights.ToArray(), nEpochs));
        }

        private void ShuffleTogether<T, T2, T3>(List<T> list, List<T2> other, List<T3> weights)
        {
            int n = list.Count;
            if (other.Count != n) { throw new Exception(); }
            while (n > 1)
            {
                n--;
                int k = _random.Next(0, n + 1);
                T value = list[k];
                list[k] = list[n];
                list[n] = value;

                T2 otherValue = other[k];
                other[k] = other[n];
                other[n] = otherValue;

                T3 weightsValue = weights[k];
                weights[k] = weights[n];
                weights[n] = weightsValue;
            }
        }

        private static float[] MakeEpochsPerSample(float[] weights, int nEpochs)
        {
            var result = Utils.Filled(weights.Length, -1);
            var max = Utils.Max(weights);
            foreach (var (n, i) in weights.Select((w, i) => ((w / max) * nEpochs, i)))
            {
                if (n > 0)
                {
                    result[i] = nEpochs / n;
                }
            }
            return result;
        }

        private void InitializeOptimization()
        {
            // Initialized in initializeSimplicialSetEmbedding()
            var head = _optimizationState.Head;
            var tail = _optimizationState.Tail;
            var epochsPerSample = _optimizationState.EpochsPerSample;

            var nEpochs = GetNEpochs();
            var nVertices = _graph.Dims.cols;

            var (a, b) = FindABParams(_spread, _minDist);

            _optimizationState.Head = head;
            _optimizationState.Tail = tail;
            _optimizationState.EpochsPerSample = epochsPerSample;
            _optimizationState.A = a;
            _optimizationState.B = b;
            _optimizationState.NEpochs = nEpochs;
            _optimizationState.NVertices = nVertices;
        }

        /// <summary>
        /// Computes the (a, b) parameters of UMAP's differentiable low-dimensional membership curve
        /// f(x) = 1 / (1 + a*x^(2b)) so that it approximates the desired target curve
        /// y(x) = 1 for x &lt; minDist, exp(-(x - minDist) / spread) otherwise.
        /// This mirrors find_ab_params in the reference Python implementation (which uses scipy's
        /// Levenberg-Marquardt curve_fit over 300 samples of x in [0, 3*spread]).
        /// 2019-06-21 DWR originally hard-coded the values for the default configuration only;
        /// 2026-07 we added a dependency-free least-squares fit (coarse grid + shrinking pattern search,
        /// see FitABParams) so that other minDist/spread values - e.g. minDist 0.5 to give points breathing
        /// room on the collection wall - are supported. The default configuration still returns the exact
        /// historical constants so existing results remain bit-identical.
        /// </summary>
        internal static (float a, float b) FindABParams(float spread, float minDist)
        {
            if ((spread == 1) && (minDist == 0.1f))
            {
                return (1.5694704762346365f, 0.8941996053733949f);
            }

            return FitABParams(spread, minDist);
        }

        /// <summary>
        /// Least-squares fit behind <see cref="FindABParams"/>. The error surface of this two-parameter fit is
        /// smooth and unimodal in the region of interest, so a coarse grid search followed by a shrinking
        /// pattern search converges reliably without needing a Levenberg-Marquardt implementation. For the
        /// default configuration (spread 1, minDist 0.1) this reproduces the reference values a=1.577, b=0.895
        /// to well within 0.01 (verified by unit test).
        /// </summary>
        internal static (float a, float b) FitABParams(float spread, float minDist)
        {
            // Sample the target curve exactly like the Python implementation: 300 points over [0, 3*spread]
            const int sampleCount = 300;
            var xs = new double[sampleCount];
            var ys = new double[sampleCount];
            for (var i = 0; i < sampleCount; i++)
            {
                xs[i] = (3d * spread * i) / (sampleCount - 1);
                ys[i] = (xs[i] < minDist) ? 1d : Math.Exp(-(xs[i] - minDist) / spread);
            }

            double SumOfSquaredErrors(double a, double b)
            {
                var sum = 0d;
                for (var i = 0; i < sampleCount; i++)
                {
                    var error = (1d / (1d + (a * Math.Pow(xs[i], 2d * b)))) - ys[i];
                    sum += error * error;
                }
                return sum;
            }

            // Coarse grid over the range that covers all practical minDist/spread combinations
            // (e.g. minDist 0 -> a~1.93, b~0.79; minDist 0.5 -> a~0.58, b~1.33)
            double bestA = 1, bestB = 1, bestError = double.MaxValue;
            for (var a = 0.01d; a <= 20d; a *= 1.1d)
            {
                for (var b = 0.2d; b <= 2.5d; b += 0.05d)
                {
                    var error = SumOfSquaredErrors(a, b);
                    if (error < bestError)
                    {
                        bestError = error;
                        bestA = a;
                        bestB = b;
                    }
                }
            }

            // Pattern search: try steps in each parameter, halve the step size when no direction improves.
            // The iteration cap is a hard safety net against non-termination; in practice convergence takes
            // well under a thousand iterations.
            var stepA = bestA * 0.1d;
            var stepB = 0.05d;
            for (var iteration = 0; (iteration < 10_000) && ((stepA > 1e-8) || (stepB > 1e-8)); iteration++)
            {
                var improved = false;
                foreach (var (deltaA, deltaB) in new[] { (stepA, 0d), (-stepA, 0d), (0d, stepB), (0d, -stepB) })
                {
                    var a = bestA + deltaA;
                    var b = bestB + deltaB;
                    if ((a <= 0) || (b <= 0))
                    {
                        continue;
                    }
                    var error = SumOfSquaredErrors(a, b);
                    if (error < bestError)
                    {
                        bestError = error;
                        bestA = a;
                        bestB = b;
                        improved = true;
                    }
                }
                if (!improved)
                {
                    stepA /= 2;
                    stepB /= 2;
                }
            }

            return ((float)bestA, (float)bestB);
        }

        private void PrepareForOptimizationLoop()
        {
            // Hyperparameters
            var repulsionStrength = _repulsionStrength;
            var learningRate = _learningRate;
            var negativeSampleRate = _negativeSampleRate;

            var epochsPerSample = _optimizationState.EpochsPerSample;

            var dim = _optimizationState.Dim;

            var epochsPerNegativeSample = epochsPerSample.Select(e => e / negativeSampleRate).ToArray();
            var epochOfNextNegativeSample = epochsPerNegativeSample.ToArray();
            var epochOfNextSample = epochsPerSample.ToArray();

            _optimizationState.EpochOfNextSample = epochOfNextSample;
            _optimizationState.EpochOfNextNegativeSample = epochOfNextNegativeSample;
            _optimizationState.EpochsPerNegativeSample = epochsPerNegativeSample;

            _optimizationState.MoveOther = true;
            _optimizationState.InitialAlpha = learningRate;
            _optimizationState.Alpha = learningRate;
            _optimizationState.Gamma = repulsionStrength;
            _optimizationState.Dim = dim;
        }

        /// <summary>
        /// Manually step through the optimization process one epoch at a time
        /// </summary>
        public int Step()
        {
            var currentEpoch = _optimizationState.CurrentEpoch;
            var numberOfEpochsToComplete = GetNEpochs();
            if (currentEpoch < numberOfEpochsToComplete)
            {
                OptimizeLayoutStep(currentEpoch);
                if (_progressReporter is object)
                {
                    // InitializeFit roughly approximately takes 80% of the processing time for large quantities of data, leaving 20% for the Step iterations - the progress reporter
                    // calls made here are based on the assumption that Step will be called the recommended number of times (the number-of-epochs value returned from InitializeFit)
                    ScaleProgressReporter(_progressReporter, 0.8f, 1)((float)currentEpoch / numberOfEpochsToComplete);
                }
            }
            return _optimizationState.CurrentEpoch;
        }

        /// <summary>
        /// Improve an embedding using stochastic gradient descent to minimize the fuzzy set cross entropy between the 1-skeletons of the high dimensional and low dimensional fuzzy simplicial sets.
        /// In practice this is done by sampling edges based on their membership strength(with the (1-p) terms coming from negative sampling similar to word2vec).
        /// </summary>
        private void OptimizeLayoutStep(int n)
        {
            if (_random.IsThreadSafe)
            {
                Parallel.For(0, _optimizationState.EpochsPerSample.Length, Iterate);
            }
            else
            {
                for (var i = 0; i < _optimizationState.EpochsPerSample.Length; i++)
                {
                    Iterate(i);
                }
            }

            _optimizationState.Alpha = _optimizationState.InitialAlpha * (1f - ((float)n / _optimizationState.NEpochs));
            _optimizationState.CurrentEpoch += 1;

            void Iterate(int i)
            {
                if (_optimizationState.EpochOfNextSample[i] >= n)
                {
                    return;
                }

                Span<float> embeddingSpan = _embedding.AsSpan();

                int j = _optimizationState.Head[i];
                int k = _optimizationState.Tail[i];

                var current = embeddingSpan.Slice(j * _optimizationState.Dim, _optimizationState.Dim);
                var other = embeddingSpan.Slice(k * _optimizationState.Dim, _optimizationState.Dim);

                var distSquared = RDist(current, other);
                var gradCoeff = 0f;

                if (distSquared > 0)
                {
                    gradCoeff = -2 * _optimizationState.A * _optimizationState.B * (float)Math.Pow(distSquared, _optimizationState.B - 1);
                    gradCoeff /= _optimizationState.A * (float)Math.Pow(distSquared, _optimizationState.B) + 1;
                }

                const float clipValue = 4f;
                for (var d = 0; d < _optimizationState.Dim; d++)
                {
                    var gradD = Clip(gradCoeff * (current[d] - other[d]), clipValue);
                    current[d] += gradD * _optimizationState.Alpha;
                    if (_optimizationState.MoveOther)
                    {
                        other[d] += -gradD * _optimizationState.Alpha;
                    }
                }

                _optimizationState.EpochOfNextSample[i] += _optimizationState.EpochsPerSample[i];

                var nNegSamples = (int)Math.Floor((double)(n - _optimizationState.EpochOfNextNegativeSample[i]) / _optimizationState.EpochsPerNegativeSample[i]);

                for (var p = 0; p < nNegSamples; p++)
                {
                    k = _random.Next(0, _optimizationState.NVertices);
                    other = embeddingSpan.Slice(k * _optimizationState.Dim, _optimizationState.Dim);
                    distSquared = RDist(current, other);
                    gradCoeff = 0f;
                    if (distSquared > 0)
                    {
                        gradCoeff = 2 * _optimizationState.Gamma * _optimizationState.B;
                        gradCoeff *= _optimizationState.GetDistanceFactor(distSquared); //Preparation for future work for interpolating the table before optimizing
                    }
                    else if (j == k)
                    {
                        continue;
                    }

                    for (var d = 0; d < _optimizationState.Dim; d++)
                    {
                        var gradD = 4f;
                        if (gradCoeff > 0)
                        {
                            gradD = Clip(gradCoeff * (current[d] - other[d]), clipValue);
                        }

                        current[d] += gradD * _optimizationState.Alpha;
                    }
                }

                _optimizationState.EpochOfNextNegativeSample[i] += nNegSamples * _optimizationState.EpochsPerNegativeSample[i];
            }
        }

        /// <summary>
        /// Reduced Euclidean distance
        /// </summary>
        private static float RDist(Span<float> x, Span<float> y)
        {
            //return Mosaik.Core.SIMD.Euclidean(ref x, ref y);
            var distSquared = 0f;
            for (var i = 0; i < x.Length; i++)
            {
                var d = x[i] - y[i];
                distSquared += d * d;
            }
            return distSquared;
        }

        /// <summary>
        /// Standard clamping of a value into a fixed range
        /// </summary>
        private static float Clip(float x, float clipValue)
        {
            if (x > clipValue)
            {
                return clipValue;
            }
            else if (x < -clipValue)
            {
                return -clipValue;
            }
            else
            {
                return x;
            }
        }

        private static ProgressReporter ScaleProgressReporter(ProgressReporter progressReporter, float start, float end)
        {
            var range = end - start;
            return progress => progressReporter((range * progress) + start);
        }

        public static class DistanceFunctions
        {
            public static float Cosine(float[] lhs, float[] rhs)
            {
                return 1 - (SIMD.DotProduct(ref lhs, ref rhs) / (SIMD.Magnitude(ref lhs) * SIMD.Magnitude(ref rhs)));
            }

            public static float CosineForNormalizedVectors(float[] lhs, float[] rhs)
            {
                return 1 - SIMD.DotProduct(ref lhs, ref rhs);
            }

            public static float Euclidean(float[] lhs, float[] rhs)
            {
                return (float)Math.Sqrt(SIMD.Euclidean(ref lhs, ref rhs)); // TODO: Replace with netcore3 MathF class when the framework is available
            }
        }

        private sealed class OptimizationState
        {
            public int CurrentEpoch                 =  0;
            public int[] Head                       =  new int[0];
            public int[] Tail                       =  new int[0];
            public float[] EpochsPerSample          =  new float[0];
            public float[] EpochOfNextSample        =  new float[0];
            public float[] EpochOfNextNegativeSample=  new float[0];
            public float[] EpochsPerNegativeSample  =  new float[0];
            public bool MoveOther                   =  true;
            public float InitialAlpha               =  1;
            public float Alpha                      =  1;
            public float Gamma                      =  1;
            public float A                          =  1.5769434603113077f;
            public float B                          =  0.8950608779109733f;
            public int Dim                          =  2;
            public int NEpochs                      =  500;
            public int NVertices                    =  0;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public float GetDistanceFactor(float distSquared) => 1f / ((0.001f + distSquared) * (float)(A * Math.Pow(distSquared, B) + 1));
        }
    }
}
