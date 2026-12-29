using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading.Tasks;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Planning;

public enum RouteSegmentKind
{
    Walk,
    Jump,
    DropOff,
    Updraft,
    SpeedBoost
}

public sealed class RouteSegment
{
    public RouteSegmentKind Kind { get; init; }
    public List<Vector3> Waypoints { get; init; } = [];
    public JumpEdge? Maneuver { get; init; }
    public float EstimatedSeconds { get; init; }
}

public sealed record TrophyReachabilityDiagnostic(
    int TrophyIndex,
    string Label,
    Vector3 Position,
    bool HasFloorAnchor,
    bool ReachableFromStart,
    bool CanReachGoal,
    string Reason);

public sealed class PlannedRoute
{
    public bool GoalReachable { get; init; }
    public List<int> TrophyOrder { get; init; } = [];
    public List<int> ReachableTrophyIndices { get; init; } = [];
    public List<TrophyReachabilityDiagnostic> Diagnostics { get; init; } = [];
    public List<RouteSegment> Segments { get; init; } = [];
    public float TotalEstimatedSeconds { get; init; }
}

/// <summary>
/// Solves the optimal multi-trophy + Goal tour on the combined Walk + Jump + Updraft graph
/// while forbidding premature Goal traversal.
/// </summary>
public static class RouteSolver
{
    private readonly record struct GraphStep(int FromState, int ToState, JumpEdge? JumpUsed, float Cost);

    internal sealed class DijkstraResult
    {
        public int NodeCount { get; init; }
        public required float[] Dist { get; init; }
        public required int[] PrevNode { get; init; }
        public required JumpEdge?[] PrevJump { get; init; }
    }

    public static void EnsureAnyAngleVisibilityChords(
        CourseScene scene,
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        MovementProfile profile = MovementProfile.Jog)
    {
        if (graph.VisibilityChordsBuilt)
            return;

        lock (graph.VisibilitySync)
        {
            if (graph.VisibilityChordsBuilt)
                return;

            BuildAnyAngleVisibilityChordsLocked(scene, graph, jumpAdj, profile);
            graph.VisibilityChordsBuilt = true;
        }
    }

    private static void BuildAnyAngleVisibilityChordsLocked(
        CourseScene scene,
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        MovementProfile profile)
    {
        int nodeCount = graph.Nodes.Count;
        if (nodeCount == 0 || graph.VisibilityAdjacency.Count != nodeCount)
            return;

        float baseSpeed = MathF.Max(1.0f, CharacterPhysicsSimulator.GetBaseCruiseSpeed(profile));
        var isGoal = new bool[nodeCount];
        for (int i = 0; i < nodeCount; i++)
            isGoal[i] = graph.Nodes[i].IsGoalZone || scene.Goal.ContainsPoint(graph.Nodes[i].Position, extraRadius: 0.25f);

        var platformPortals = new Dictionary<int, HashSet<int>>();
        var platformJumpGoals = new Dictionary<int, HashSet<int>>();

        void RegisterNode(int id)
        {
            if (id < 0 || id >= nodeCount)
                return;
            int pid = graph.Nodes[id].PlatformId;
            if (pid < 0)
                return;
            if (isGoal[id])
            {
                if (!platformJumpGoals.TryGetValue(pid, out var gSet))
                {
                    gSet = [];
                    platformJumpGoals[pid] = gSet;
                }
                gSet.Add(id);
                return;
            }
            if (!platformPortals.TryGetValue(pid, out var pSet))
            {
                pSet = [];
                platformPortals[pid] = pSet;
            }
            pSet.Add(id);
        }

        // a) Start, trophies, updrafts, speed boosts
        RegisterNode(FindBestStartNode(graph, jumpAdj, scene.StartPosition, null, scene.Collision));
        for (int t = 0; t < scene.Trophies.Count; t++)
        {
            var tr = scene.Trophies[t];
            RegisterNode(graph.FindNearestNode(tr.Position, maxRadiusXZ: tr.RadiusXZ + 1.25f, maxDeltaY: tr.HalfHeightY + 2.0f, excludeGoal: true));
        }
        for (int u = 0; u < scene.Updrafts.Count; u++)
        {
            var up = scene.Updrafts[u];
            RegisterNode(graph.FindNearestNode(up.TriggerPosition, maxRadiusXZ: 2.5f, maxDeltaY: 3.5f));
            RegisterNode(graph.FindNearestNode(up.DestinationPosition, maxRadiusXZ: 2.5f, maxDeltaY: 3.5f));
        }
        for (int s = 0; s < scene.SpeedBoosts.Count; s++)
        {
            var sb = scene.SpeedBoosts[s];
            RegisterNode(graph.FindNearestNode(sb.TriggerPosition, maxRadiusXZ: 2.5f, maxDeltaY: 3.5f));
        }

        // b) Every node with outgoing jump edges and every jump target
        int jumpCount = Math.Min(nodeCount, jumpAdj.Count);
        for (int u = 0; u < jumpCount; u++)
        {
            var edges = jumpAdj[u];
            if (edges.Count == 0)
                continue;
            RegisterNode(u);
            for (int e = 0; e < edges.Count; e++)
                RegisterNode(edges[e].ToNodeId);
        }

        const float cornerSpacingSq = 2.1f * 2.1f;
        const int maxCornerHubsPerPlatform = 48;
        const float goalSpacingSq = 1.0f * 1.0f;
        const int maxGoalTargetsPerPlatform = 8;

        var workItems = new List<(int[] Hubs, HashSet<int>? PortalSet, int[] GoalTargets)>();
        foreach (var (pid, pNodes) in graph.PlatformNodes)
        {
            if (pNodes.Count < 6)
                continue;

            var hubSet = new HashSet<int>();
            var hubs = new List<int>();
            HashSet<int>? portalSet = null;
            if (platformPortals.TryGetValue(pid, out var pPortals) && pPortals.Count > 0)
            {
                portalSet = pPortals;
                var sortedPortals = new List<int>(pPortals);
                sortedPortals.Sort();
                for (int i = 0; i < sortedPortals.Count; i++)
                {
                    int nid = sortedPortals[i];
                    if (hubSet.Add(nid))
                        hubs.Add(nid);
                }
            }

            // c) Thinned intra-platform reflex/boundary/ridge corner hubs (prioritize deg 4..6, then boundary, then interior)
            int addedCorners = 0;
            for (int pass = 0; pass < 3 && addedCorners < maxCornerHubsPerPlatform; pass++)
            {
                for (int i = 0; i < pNodes.Count && addedCorners < maxCornerHubsPerPlatform; i++)
                {
                    int nid = pNodes[i];
                    if (isGoal[nid] || hubSet.Contains(nid))
                        continue;

                    var node = graph.Nodes[nid];
                    int deg = graph.WalkAdjacency[nid].Count;
                    bool acceptPass = pass switch
                    {
                        0 => deg is >= 4 and <= 6,
                        1 => node.IsBoundary,
                        _ => true
                    };
                    if (!acceptPass)
                        continue;

                    Vector3 pos = node.Position;
                    bool tooClose = false;
                    for (int h = 0; h < hubs.Count; h++)
                    {
                        Vector3 hp = graph.Nodes[hubs[h]].Position;
                        float dx = pos.X - hp.X;
                        float dz = pos.Z - hp.Z;
                        if (dx * dx + dz * dz < cornerSpacingSq && MathF.Abs(pos.Y - hp.Y) <= 1.2f)
                        {
                            tooClose = true;
                            break;
                        }
                    }
                    if (tooClose)
                        continue;

                    hubSet.Add(nid);
                    hubs.Add(nid);
                    addedCorners++;
                }
            }

            // d) Representative Goal targets for one-way portal -> goalNode chords
            var goalTargets = new List<int>();
            var goalTargetSet = new HashSet<int>();
            if (portalSet != null)
            {
                if (platformJumpGoals.TryGetValue(pid, out var jGoals))
                {
                    var sortedJGoals = new List<int>(jGoals);
                    sortedJGoals.Sort();
                    for (int i = 0; i < sortedJGoals.Count && goalTargets.Count < maxGoalTargetsPerPlatform; i++)
                    {
                        if (goalTargetSet.Add(sortedJGoals[i]))
                            goalTargets.Add(sortedJGoals[i]);
                    }
                }

                int nearestGoal = -1;
                float bestGoalDistSq = float.MaxValue;
                for (int i = 0; i < pNodes.Count; i++)
                {
                    int nid = pNodes[i];
                    if (!isGoal[nid])
                        continue;
                    float dSq = Vector3.DistanceSquared(graph.Nodes[nid].Position, scene.Goal.Position);
                    if (dSq < bestGoalDistSq)
                    {
                        bestGoalDistSq = dSq;
                        nearestGoal = nid;
                    }
                }
                if (nearestGoal >= 0 && goalTargetSet.Add(nearestGoal))
                    goalTargets.Add(nearestGoal);

                for (int i = 0; i < pNodes.Count && goalTargets.Count < maxGoalTargetsPerPlatform; i++)
                {
                    int nid = pNodes[i];
                    if (!isGoal[nid] || goalTargetSet.Contains(nid))
                        continue;

                    Vector3 pos = graph.Nodes[nid].Position;
                    bool tooClose = false;
                    for (int g = 0; g < goalTargets.Count; g++)
                    {
                        Vector3 gp = graph.Nodes[goalTargets[g]].Position;
                        float dx = pos.X - gp.X;
                        float dz = pos.Z - gp.Z;
                        if (dx * dx + dz * dz < goalSpacingSq && MathF.Abs(pos.Y - gp.Y) <= 1.2f)
                        {
                            tooClose = true;
                            break;
                        }
                    }
                    if (!tooClose && goalTargetSet.Add(nid))
                        goalTargets.Add(nid);
                }
            }

            if (hubs.Count >= 2 || (portalSet != null && goalTargets.Count > 0))
                workItems.Add(([.. hubs], portalSet, [.. goalTargets]));
        }

        if (workItems.Count == 0)
            return;

        var results = new List<(int From, int To, float Cost)>[workItems.Count];
        Parallel.For(0, workItems.Count, wi =>
        {
            var (hubs, portalSet, goalTargets) = workItems[wi];
            var localEdges = new List<(int From, int To, float Cost)>();
            var checkedPairs = new HashSet<long>();
            var candidates = new List<(int NodeId, float DistXZ)>(hubs.Length);
            var goalCandidates = new List<(int NodeId, float DistXZ)>(goalTargets.Length);

            for (int hi = 0; hi < hubs.Length; hi++)
            {
                int u = hubs[hi];
                Vector3 posU = graph.Nodes[u].Position;

                candidates.Clear();
                for (int hj = 0; hj < hubs.Length; hj++)
                {
                    if (hj == hi)
                        continue;
                    int v = hubs[hj];
                    Vector3 posV = graph.Nodes[v].Position;
                    float dy = MathF.Abs(posU.Y - posV.Y);
                    if (dy > 6.5f)
                        continue;
                    float dXZ = HorizontalDist(posU, posV);
                    if (dXZ < 0.85f || dXZ > 22.0f)
                        continue;
                    candidates.Add((v, dXZ));
                }

                candidates.Sort((a, b) =>
                {
                    int cmp = a.DistXZ.CompareTo(b.DistXZ);
                    return cmp != 0 ? cmp : a.NodeId.CompareTo(b.NodeId);
                });

                int candLimit = Math.Min(18, candidates.Count);
                for (int ci = 0; ci < candLimit; ci++)
                {
                    var (v, dXZ) = candidates[ci];
                    int minId = u < v ? u : v;
                    int maxId = u < v ? v : u;
                    long pairKey = ((long)minId << 32) | (uint)maxId;
                    if (!checkedPairs.Add(pairKey))
                        continue;

                    Vector3 posV = graph.Nodes[v].Position;
                    if (!CanWalkStraightSafe(posU, posV, scene.Collision, graph, avoidGoal: scene.Goal))
                        continue;

                    float cost = (dXZ / baseSpeed) * 1.002f;
                    localEdges.Add((u, v, cost));
                    if (MathF.Abs(posU.Y - posV.Y) <= 0.35f ||
                        CanWalkStraightSafe(posV, posU, scene.Collision, graph, avoidGoal: scene.Goal))
                    {
                        localEdges.Add((v, u, cost));
                    }
                }

                if (goalTargets.Length > 0 && portalSet != null && portalSet.Contains(u))
                {
                    goalCandidates.Clear();
                    for (int gi = 0; gi < goalTargets.Length; gi++)
                    {
                        int g = goalTargets[gi];
                        Vector3 posG = graph.Nodes[g].Position;
                        if (MathF.Abs(posU.Y - posG.Y) > 6.5f)
                            continue;
                        float dXZ = HorizontalDist(posU, posG);
                        if (dXZ < 0.85f || dXZ > 22.0f)
                            continue;
                        goalCandidates.Add((g, dXZ));
                    }

                    goalCandidates.Sort((a, b) =>
                    {
                        int cmp = a.DistXZ.CompareTo(b.DistXZ);
                        return cmp != 0 ? cmp : a.NodeId.CompareTo(b.NodeId);
                    });

                    int goalLimit = Math.Min(4, goalCandidates.Count);
                    for (int ci = 0; ci < goalLimit; ci++)
                    {
                        var (g, dXZ) = goalCandidates[ci];
                        if (CanWalkStraightSafe(posU, graph.Nodes[g].Position, scene.Collision, graph, avoidGoal: null))
                            localEdges.Add((u, g, (dXZ / baseSpeed) * 1.002f));
                    }
                }
            }

            if (localEdges.Count > 0)
                results[wi] = localEdges;
        });

        for (int wi = 0; wi < results.Length; wi++)
        {
            var list = results[wi];
            if (list == null)
                continue;
            for (int i = 0; i < list.Count; i++)
            {
                var (from, to, cost) = list[i];
                graph.VisibilityAdjacency[from].Add(new WalkEdge(to, cost));
            }
        }
    }

    public static PlannedRoute Solve(
        CourseScene scene,
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        MovementProfile profile = MovementProfile.Jog,
        RouteObjectiveMode objective = RouteObjectiveMode.AutoPilot) =>
        SolveFrom(scene, graph, jumpAdj, scene.StartPosition, collectedTrophyMask: 0, profile: profile, objective: objective);

    public static PlannedRoute SolveFrom(
        CourseScene scene,
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        Vector3 startPos,
        ushort collectedTrophyMask,
        HashSet<(int FromNodeId, int ToNodeId)>? penalizedJumps = null,
        HashSet<int>? penalizedWalkNodes = null,
        Dictionary<(int FromPlatformId, int ToPlatformId), int>? penalizedPlatformPairs = null,
        MovementProfile profile = MovementProfile.Jog,
        RouteObjectiveMode objective = RouteObjectiveMode.AutoPilot)
    {
        int startNode = FindBestStartNode(graph, jumpAdj, startPos, penalizedWalkNodes, scene.Collision);
        if (startNode < 0)
        {
            return new PlannedRoute
            {
                GoalReachable = false,
                Diagnostics = BuildEmptyDiagnostics(scene, "No walkable node near start position")
            };
        }

        // Identify Goal nodes (including perimeter buffer so intermediate paths don't clip Goal trigger rim)
        var goalNodes = new List<int>();
        for (int i = 0; i < graph.Nodes.Count; i++)
        {
            if (graph.Nodes[i].IsGoalZone || scene.Goal.ContainsPoint(graph.Nodes[i].Position, extraRadius: 0.25f))
                goalNodes.Add(i);
        }

        if (goalNodes.Count == 0)
        {
            int fallbackGoal = graph.FindNearestNode(scene.Goal.Position, maxRadiusXZ: 4.0f, maxDeltaY: 4.0f);
            if (fallbackGoal >= 0)
                goalNodes.Add(fallbackGoal);
        }

        // Identify Trophy anchor nodes (closest non-goal node beneath each trophy)
        int trophyCount = scene.Trophies.Count;
        var trophyAnchorNodes = new int[trophyCount];
        for (int t = 0; t < trophyCount; t++)
        {
            if ((collectedTrophyMask & (1 << t)) != 0)
            {
                trophyAnchorNodes[t] = -1;
                continue;
            }

            var tr = scene.Trophies[t];
            trophyAnchorNodes[t] = graph.FindNearestNode(
                tr.Position,
                maxRadiusXZ: tr.RadiusXZ + 1.25f,
                maxDeltaY: tr.HalfHeightY + 2.0f,
                excludeGoal: true);
        }

        // Run Lazy Theta* (Any-Angle) from Start and from each uncollected Trophy anchor
        var startDijkstra = RunDijkstra(graph, jumpAdj, startNode, goalNodes, penalizedJumps, penalizedWalkNodes, penalizedPlatformPairs, scene.SpeedBoosts, profile, objective, scene.Collision, scene.Goal);
        var trophyDijkstras = new DijkstraResult?[trophyCount];
        for (int t = 0; t < trophyCount; t++)
        {
            if (trophyAnchorNodes[t] >= 0)
                trophyDijkstras[t] = RunDijkstra(graph, jumpAdj, trophyAnchorNodes[t], goalNodes, penalizedJumps, penalizedWalkNodes, penalizedPlatformPairs, scene.SpeedBoosts, profile, objective, scene.Collision, scene.Goal);
        }

        // Reachability diagnostics & Goal-best selection
        var diagnostics = new List<TrophyReachabilityDiagnostic>(trophyCount);
        var reachableIndices = new List<int>();
        var trophyToGoalCost = new float[trophyCount];
        var trophyToGoalNode = new int[trophyCount];

        for (int t = 0; t < trophyCount; t++)
        {
            var tr = scene.Trophies[t];
            if ((collectedTrophyMask & (1 << t)) != 0)
            {
                diagnostics.Add(new TrophyReachabilityDiagnostic(t, tr.Label, tr.Position, true, true, true, "Already collected"));
                continue;
            }

            int anchor = trophyAnchorNodes[t];
            if (anchor < 0)
            {
                diagnostics.Add(new TrophyReachabilityDiagnostic(t, tr.Label, tr.Position, false, false, false, "No walkable surface near trophy"));
                continue;
            }

            bool fromStart = !float.IsPositiveInfinity(startDijkstra.Dist[anchor]);
            (int bestGNode, float bestGCost) = FindBestGoal(trophyDijkstras[t]!, goalNodes);
            bool toGoal = !float.IsPositiveInfinity(bestGCost);
            trophyToGoalCost[t] = bestGCost;
            trophyToGoalNode[t] = bestGNode;

            string reason = (fromStart, toGoal) switch
            {
                (true, true) => "Reachable",
                (false, true) => "Unreachable from start",
                (true, false) => "Cannot return to goal after collection",
                (false, false) => "Disconnected from both start and goal"
            };

            diagnostics.Add(new TrophyReachabilityDiagnostic(t, tr.Label, tr.Position, true, fromStart, toGoal, reason));
            if (fromStart && toGoal)
                reachableIndices.Add(t);
        }

        Vector3 goalFloorPos = scene.Goal.Position;
        if (scene.Collision.RaycastDown(goalFloorPos.X, goalFloorPos.Y + 2.0f, goalFloorPos.Z, 5.0f, out RaycastHit goalFloorHit, walkableOnly: true))
            goalFloorPos = goalFloorHit.Point;

        (int directGoalNode, float directGoalCost) = FindBestGoal(startDijkstra, goalNodes);
        if (reachableIndices.Count == 0)
        {
            if (float.IsPositiveInfinity(directGoalCost))
            {
                return new PlannedRoute
                {
                    GoalReachable = false,
                    Diagnostics = diagnostics
                };
            }

            var directSegs = ReconstructSegments(graph, startDijkstra, startNode, directGoalNode, scene.Collision, jumpAdj: jumpAdj, penalizedJumps: penalizedJumps, penalizedWalkNodes: penalizedWalkNodes);
            AppendGoalWalkIn(directSegs, goalFloorPos);
            return new PlannedRoute
            {
                GoalReachable = true,
                Diagnostics = diagnostics,
                Segments = directSegs,
                TotalEstimatedSeconds = ComputeRealisticRouteSeconds(directSegs, profile)
            };
        }

        // Build pairwise cost matrix among reachable trophies
        int k = reachableIndices.Count;
        var startToT = new float[k];
        var tToT = new float[k, k];
        for (int i = 0; i < k; i++)
        {
            int ti = reachableIndices[i];
            startToT[i] = startDijkstra.Dist[trophyAnchorNodes[ti]];
            for (int j = 0; j < k; j++)
            {
                if (i == j)
                {
                    tToT[i, j] = 0f;
                    continue;
                }
                int tj = reachableIndices[j];
                tToT[i, j] = trophyDijkstras[ti]!.Dist[trophyAnchorNodes[tj]];
            }
        }

        List<int> visitLocalOrder = k <= 16
            ? SolveHeldKarp(k, startToT, tToT, reachableIndices, trophyToGoalCost, out float totalCost)
            : SolveGreedy2Opt(k, startToT, tToT, reachableIndices, trophyToGoalCost, out totalCost);

        // If Held-Karp couldn't find a full tour covering all k simultaneously (e.g. two one-way branches),
        // fall back to best reachable subset starting from longest/greedy chain that reaches Goal.
        if (visitLocalOrder.Count == 0 && k > 0)
        {
            visitLocalOrder = SolveGreedyFallbackSubset(k, startToT, tToT, reachableIndices, trophyToGoalCost, out totalCost);
        }

        var trophyOrder = new List<int>(visitLocalOrder.Count);
        foreach (int idx in visitLocalOrder)
            trophyOrder.Add(reachableIndices[idx]);

        // Reconstruct segments
        var segments = new List<RouteSegment>();
        if (trophyOrder.Count == 0)
        {
            if (float.IsPositiveInfinity(directGoalCost))
            {
                return new PlannedRoute { GoalReachable = false, ReachableTrophyIndices = reachableIndices, Diagnostics = diagnostics };
            }
            segments.AddRange(ReconstructSegments(graph, startDijkstra, startNode, directGoalNode, scene.Collision, jumpAdj: jumpAdj, penalizedJumps: penalizedJumps, penalizedWalkNodes: penalizedWalkNodes));
            AppendGoalWalkIn(segments, goalFloorPos);
            return new PlannedRoute
            {
                GoalReachable = true,
                ReachableTrophyIndices = reachableIndices,
                Diagnostics = diagnostics,
                Segments = segments,
                TotalEstimatedSeconds = ComputeRealisticRouteSeconds(segments, profile)
            };
        }

        int firstT = trophyOrder[0];
        segments.AddRange(ReconstructSegments(graph, startDijkstra, startNode, trophyAnchorNodes[firstT], scene.Collision, scene.Goal, jumpAdj, penalizedJumps, penalizedWalkNodes));

        for (int i = 0; i + 1 < trophyOrder.Count; i++)
        {
            int curT = trophyOrder[i];
            int nextT = trophyOrder[i + 1];
            segments.AddRange(ReconstructSegments(graph, trophyDijkstras[curT]!, trophyAnchorNodes[curT], trophyAnchorNodes[nextT], scene.Collision, scene.Goal, jumpAdj, penalizedJumps, penalizedWalkNodes));
        }

        int lastT = trophyOrder[^1];
        segments.AddRange(ReconstructSegments(graph, trophyDijkstras[lastT]!, trophyAnchorNodes[lastT], trophyToGoalNode[lastT], scene.Collision, jumpAdj: jumpAdj, penalizedJumps: penalizedJumps, penalizedWalkNodes: penalizedWalkNodes));
        AppendGoalWalkIn(segments, goalFloorPos);

        return new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = trophyOrder,
            ReachableTrophyIndices = reachableIndices,
            Diagnostics = diagnostics,
            Segments = segments,
            TotalEstimatedSeconds = ComputeRealisticRouteSeconds(segments, profile)
        };
    }

    internal static List<int> SolveHeldKarp(
        int k,
        float[] startToT,
        float[,] tToT,
        List<int> reachableIndices,
        float[] trophyToGoalCost,
        out float bestTotal)
    {
        int maskCount = 1 << k;
        var dp = new float[maskCount, k];
        var parent = new int[maskCount, k];

        for (int m = 0; m < maskCount; m++)
        {
            for (int i = 0; i < k; i++)
            {
                dp[m, i] = float.PositiveInfinity;
                parent[m, i] = -1;
            }
        }

        for (int i = 0; i < k; i++)
            dp[1 << i, i] = startToT[i];

        for (int mask = 1; mask < maskCount; mask++)
        {
            for (int last = 0; last < k; last++)
            {
                if ((mask & (1 << last)) == 0)
                    continue;

                float cur = dp[mask, last];
                if (float.IsPositiveInfinity(cur))
                    continue;

                for (int next = 0; next < k; next++)
                {
                    if ((mask & (1 << next)) != 0)
                        continue;

                    float edge = tToT[last, next];
                    if (float.IsPositiveInfinity(edge))
                        continue;

                    int nextMask = mask | (1 << next);
                    float cand = cur + edge;
                    if (cand < dp[nextMask, next])
                    {
                        dp[nextMask, next] = cand;
                        parent[nextMask, next] = last;
                    }
                }
            }
        }

        // Prefer maximum number of trophies visited, then minimum total cost
        int bestPop = 0;
        int bestMask = 0;
        int bestLast = -1;
        bestTotal = float.PositiveInfinity;

        for (int mask = maskCount - 1; mask >= 1; mask--)
        {
            int pop = BitOperations.PopCount((uint)mask);
            if (pop < bestPop)
                continue;

            for (int last = 0; last < k; last++)
            {
                if ((mask & (1 << last)) == 0)
                    continue;

                float candTotal = dp[mask, last] + trophyToGoalCost[reachableIndices[last]];
                if (float.IsPositiveInfinity(candTotal))
                    continue;

                if (pop > bestPop || (pop == bestPop && candTotal < bestTotal))
                {
                    bestPop = pop;
                    bestMask = mask;
                    bestLast = last;
                    bestTotal = candTotal;
                }
            }
        }

        var order = new List<int>(bestPop);
        if (bestLast < 0)
            return order;

        int curMask = bestMask;
        int curNode = bestLast;
        while (curNode >= 0)
        {
            order.Add(curNode);
            int p = parent[curMask, curNode];
            curMask &= ~(1 << curNode);
            curNode = p;
        }
        order.Reverse();
        return order;
    }

    internal static List<int> SolveGreedy2Opt(
        int k,
        float[] startToT,
        float[,] tToT,
        List<int> reachableIndices,
        float[] trophyToGoalCost,
        out float bestTotal)
    {
        var used = new bool[k];
        var order = new List<int>(k);
        int cur = -1;

        for (int step = 0; step < k; step++)
        {
            int bestNext = -1;
            float bestCost = float.PositiveInfinity;
            for (int j = 0; j < k; j++)
            {
                if (used[j]) continue;
                float c = cur < 0 ? startToT[j] : tToT[cur, j];
                if (c < bestCost)
                {
                    bestCost = c;
                    bestNext = j;
                }
            }
            if (bestNext < 0)
                break;
            used[bestNext] = true;
            order.Add(bestNext);
            cur = bestNext;
        }

        // 2-opt improvement
        bool improved = true;
        while (improved && order.Count >= 3)
        {
            improved = false;
            float curCost = EvalOrderCost(order, startToT, tToT, reachableIndices, trophyToGoalCost);
            for (int i = 0; i < order.Count - 1; i++)
            {
                for (int j = i + 1; j < order.Count; j++)
                {
                    order.Reverse(i, j - i + 1);
                    float newCost = EvalOrderCost(order, startToT, tToT, reachableIndices, trophyToGoalCost);
                    if (newCost + 1e-4f < curCost)
                    {
                        curCost = newCost;
                        improved = true;
                    }
                    else
                    {
                        order.Reverse(i, j - i + 1);
                    }
                }
            }
        }

        bestTotal = EvalOrderCost(order, startToT, tToT, reachableIndices, trophyToGoalCost);
        return order;
    }

    internal static List<int> SolveGreedyFallbackSubset(
        int k,
        float[] startToT,
        float[,] tToT,
        List<int> reachableIndices,
        float[] trophyToGoalCost,
        out float bestTotal)
    {
        bestTotal = float.PositiveInfinity;
        var best = new List<int>();
        for (int i = 0; i < k; i++)
        {
            float c = startToT[i] + trophyToGoalCost[reachableIndices[i]];
            if (c < bestTotal)
            {
                bestTotal = c;
                best = [i];
            }
        }
        return best;
    }

    private static float EvalOrderCost(
        List<int> order,
        float[] startToT,
        float[,] tToT,
        List<int> reachableIndices,
        float[] trophyToGoalCost)
    {
        if (order.Count == 0)
            return float.PositiveInfinity;

        float total = startToT[order[0]];
        for (int i = 0; i + 1 < order.Count; i++)
            total += tToT[order[i], order[i + 1]];
        total += trophyToGoalCost[reachableIndices[order[^1]]];
        return total;
    }

    internal static DijkstraResult RunDijkstra(
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        int sourceNode,
        List<int> goalNodes,
        HashSet<(int FromNodeId, int ToNodeId)>? penalizedJumps = null,
        HashSet<int>? penalizedWalkNodes = null,
        Dictionary<(int FromPlatformId, int ToPlatformId), int>? penalizedPlatformPairs = null,
        IReadOnlyList<SpeedBoostPad>? speedBoosts = null,
        MovementProfile profile = MovementProfile.Jog,
        RouteObjectiveMode objective = RouteObjectiveMode.AutoPilot,
        CollisionMesh? collision = null,
        CourseMarker? goalMarker = null)
    {
        const int BoostBuckets = 4;
        float baseCruiseSpeed = MathF.Max(1.0f, CharacterPhysicsSimulator.GetBaseCruiseSpeed(profile));
        int n = graph.Nodes.Count;
        bool useLazyTheta = collision != null;
        bool hasBoosts = speedBoosts != null && speedBoosts.Count > 0;
        int stateCount = hasBoosts ? n * (1 + BoostBuckets) : n;
        var dist = new float[stateCount];
        var prevNode = new int[stateCount];
        var prevJump = new JumpEdge?[stateCount];
        Array.Fill(dist, float.PositiveInfinity);
        Array.Fill(prevNode, -1);

        bool[]? closed = useLazyTheta ? new bool[n] : null;
        bool[]? needsLazyLos = useLazyTheta ? new bool[n] : null;
        Dictionary<long, bool>? losCache = useLazyTheta ? new Dictionary<long, bool>(2048) : null;

        bool HasCachedLazyLos(int p, int u, bool isGoalDest)
        {
            Vector3 posP = graph.Nodes[p].Position;
            Vector3 posU = graph.Nodes[u].Position;
            if (HorizontalDist(posP, posU) <= 0.48f)
            {
                var adjP = graph.WalkAdjacency[p];
                for (int ei = 0; ei < adjP.Count; ei++)
                {
                    if (adjP[ei].ToNodeId == u)
                        return true;
                }
            }

            long flag = (!isGoalDest && goalMarker != null) ? 1L : 0L;
            long key = ((long)p << 22) | ((long)u << 1) | flag;
            if (losCache!.TryGetValue(key, out bool ok))
                return ok;
            ok = CanWalkStraightSafe(
                posP,
                posU,
                collision!,
                graph,
                avoidGoal: flag != 0 ? goalMarker : null,
                sampleStep: 0.22f);
            losCache[key] = ok;
            return ok;
        }

        float[]? triggerBudget = null;
        float[]? boostElapsed = null;
        float maxBoostBudget = 0f;
        if (hasBoosts)
        {
            triggerBudget = new float[n];
            boostElapsed = new float[stateCount];
            Array.Fill(boostElapsed, float.PositiveInfinity);

            var nearby = new List<int>(64);
            foreach (var pad in speedBoosts!)
            {
                float budget = MathF.Max(1.0f, pad.DurationSeconds - 1.2f);
                if (budget > maxBoostBudget)
                    maxBoostBudget = budget;

                float r = MathF.Max(0.8f, pad.TriggerRadius - 0.4f);
                float rSq = r * r;
                graph.QueryNearbyNodes(pad.TriggerPosition, pad.TriggerRadius + 0.5f, nearby);
                foreach (int nid in nearby)
                {
                    var pos = graph.Nodes[nid].Position;
                    if (MathF.Abs(pos.Y - pad.TriggerPosition.Y) > 0.65f)
                        continue;
                    float dx = pos.X - pad.TriggerPosition.X;
                    float dz = pos.Z - pad.TriggerPosition.Z;
                    if (dx * dx + dz * dz <= rSq && budget > triggerBudget[nid])
                        triggerBudget[nid] = budget;
                }
            }
        }

        float bucketSpan = hasBoosts ? MathF.Max(1.0f, maxBoostBudget / BoostBuckets) : 1.0f;
        int BucketForElapsed(float bt) => Math.Clamp((int)MathF.Floor(bt / bucketSpan) + 1, 1, BoostBuckets);

        var isGoalSet = new HashSet<int>(goalNodes);
        var pq = new PriorityQueue<int, float>();
        dist[sourceNode] = 0f;
        pq.Enqueue(sourceNode, 0f);

        while (pq.TryDequeue(out int state, out float d))
        {
            if (d > dist[state])
                continue;

            if (state >= n)
            {
                int u = state % n;

                // Allow finalizing arrival at this node (including Goal) via 0-cost boost layer exit
                if (d < dist[u])
                {
                    dist[u] = d;
                    prevNode[u] = state;
                    prevJump[u] = null;
                    pq.Enqueue(u, d);
                }

                // Forbid relaxing OUT of Goal nodes so Goal is never used as an intermediate pass-through
                if (u != sourceNode && isGoalSet.Contains(u))
                    continue;

                // Allow refreshing back into Bucket 1 when crossing another active Moonspore pad
                if (triggerBudget![u] > 0f && boostElapsed![state] > 1.0f)
                {
                    int freshState = n + u;
                    float refreshPenalty = objective == RouteObjectiveMode.AutoPilot ? 2.40f : 0.15f;
                    float refreshCost = d + refreshPenalty;
                    if (refreshCost < dist[freshState])
                    {
                        dist[freshState] = refreshCost;
                        prevNode[freshState] = state;
                        prevJump[freshState] = null;
                        boostElapsed[freshState] = 0f;
                        pq.Enqueue(freshState, refreshCost);
                    }
                }

                float bT = boostElapsed![state];
                if (bT >= maxBoostBudget)
                    continue;

                Vector3 posU = graph.Nodes[u].Position;
                for (int adjIdx = 0; adjIdx < 2; adjIdx++)
                {
                    var adj = adjIdx == 0 ? graph.WalkAdjacency[u] : graph.VisibilityAdjacency[u];
                    for (int ei = 0; ei < adj.Count; ei++)
                    {
                        var we = adj[ei];
                        float stepDist = HorizontalDist(posU, graph.Nodes[we.ToNodeId].Position);
                        float nextBT = bT + stepDist / FfxivPhysicsConstants.MoonsporeSpeed;
                        if (nextBT > maxBoostBudget)
                            continue;

                        float walkCost = we.Cost * (baseCruiseSpeed / FfxivPhysicsConstants.MoonsporeSpeed);
                        if (penalizedWalkNodes != null && penalizedWalkNodes.Contains(we.ToNodeId))
                            walkCost += 25.0f;

                        float nd = d + walkCost;
                        int nextBucket = BucketForElapsed(nextBT);
                        int nextState = nextBucket * n + we.ToNodeId;
                        if (nd < dist[nextState])
                        {
                            dist[nextState] = nd;
                            prevNode[nextState] = state;
                            prevJump[nextState] = null;
                            boostElapsed[nextState] = nextBT;
                            pq.Enqueue(nextState, nd);
                        }
                    }
                }

                // Allow Moonspore, Walk, Stand, DropOff, and Updraft inside boost layers; forbid Jog/Run jumps that real FFXIV cannot execute while Status 3512 is active
                foreach (var je in jumpAdj[u])
                {
                    if (je.Speed is not (SpeedMode.Moonspore or SpeedMode.Walk or SpeedMode.Stand) &&
                        je.Kind is not (JumpEdgeKind.DropOff or JumpEdgeKind.Updraft))
                    {
                        continue;
                    }
                    if (profile == MovementProfile.Run && je.Speed == SpeedMode.Jog)
                        continue;

                    float physDur = je.PhysicalSeconds > 0f ? je.PhysicalSeconds : MathF.Min(je.Cost, 2.0f);
                    float stepTime = je.Kind == JumpEdgeKind.Updraft
                        ? je.Cost
                        : (je.Speed == SpeedMode.Moonspore
                            ? MathF.Max(0.70f, Vector3.Distance(je.RunwayStart, je.LandingPoint) / FfxivPhysicsConstants.MoonsporeSpeed + 0.30f)
                            : MathF.Max(0.65f, physDur));
                    float nextBT = bT + stepTime;
                    if (nextBT > maxBoostBudget)
                        continue;

                    float edgeCost = ComputeEdgeCost(graph, je, penalizedJumps, penalizedWalkNodes, penalizedPlatformPairs, objective);
                    float nd = d + edgeCost;
                    int nextBucket = BucketForElapsed(nextBT);
                    int nextState = nextBucket * n + je.ToNodeId;
                    if (nd < dist[nextState])
                    {
                        dist[nextState] = nd;
                        prevNode[nextState] = state;
                        prevJump[nextState] = je;
                        boostElapsed[nextState] = nextBT;
                        pq.Enqueue(nextState, nd);
                    }
                }
            }
            else
            {
                int u = state;
                if (useLazyTheta && closed![u])
                    continue;

                // Lazy Theta* SetVertex: verify deferred straight-line parent LOS only when popped.
                if (useLazyTheta && needsLazyLos![u] && prevJump[u] == null)
                {
                    int p = prevNode[u];
                    if (p >= 0 && p < n && !HasCachedLazyLos(p, u, isGoalSet.Contains(u)))
                    {
                        float bestFallback = float.PositiveInfinity;
                        int bestParent = -1;
                        var backAdj = graph.WalkAdjacency[u];
                        for (int ei = 0; ei < backAdj.Count; ei++)
                        {
                            int nb = backAdj[ei].ToNodeId;
                            if (!closed![nb] || (nb != sourceNode && isGoalSet.Contains(nb)))
                                continue;
                            float edgeC = backAdj[ei].Cost;
                            if (penalizedWalkNodes != null && penalizedWalkNodes.Contains(u))
                                edgeC += 25.0f;
                            float cand = dist[nb] + edgeC;
                            if (cand < bestFallback)
                            {
                                bestFallback = cand;
                                bestParent = nb;
                            }
                        }
                        needsLazyLos[u] = false;
                        if (bestParent >= 0)
                        {
                            dist[u] = bestFallback;
                            prevNode[u] = bestParent;
                            prevJump[u] = null;
                            if (bestFallback > d + 1e-4f)
                            {
                                pq.Enqueue(u, bestFallback);
                                continue;
                            }
                            d = bestFallback;
                        }
                        else
                        {
                            // No closed direct neighbor yet; safely drop impossible shortcut and continue.
                            continue;
                        }
                    }
                    else
                    {
                        needsLazyLos[u] = false;
                    }
                }

                if (useLazyTheta)
                    closed![u] = true;

                // Forbid relaxing OUT of Goal nodes so Goal is never used as an intermediate pass-through
                if (u != sourceNode && isGoalSet.Contains(u))
                    continue;

                if (useLazyTheta)
                {
                    int parentU = prevJump[u] == null ? prevNode[u] : -1;
                    bool canTryPath2 = parentU >= 0 && parentU < n &&
                                       !graph.Nodes[u].IsNarrowBeam &&
                                       graph.Nodes[parentU].PlatformId >= 0 &&
                                       graph.Nodes[parentU].PlatformId == graph.Nodes[u].PlatformId &&
                                       (penalizedWalkNodes == null ||
                                        (!penalizedWalkNodes.Contains(u) && !penalizedWalkNodes.Contains(parentU)));
                    Vector3 posP = canTryPath2 ? graph.Nodes[parentU].Position : default;
                    int platU = graph.Nodes[u].PlatformId;
                    float distP = canTryPath2 ? dist[parentU] : 0f;

                    var walkAdj = graph.WalkAdjacency[u];
                    for (int ei = 0; ei < walkAdj.Count; ei++)
                    {
                        var we = walkAdj[ei];
                        int w = we.ToNodeId;
                        if (closed![w])
                            continue;

                        bool wPenalized = penalizedWalkNodes != null && penalizedWalkNodes.Contains(w);
                        float path1Cost = we.Cost + (wPenalized ? 25.0f : 0f);
                        float path1Dist = d + path1Cost;

                        bool usedPath2 = false;
                        if (canTryPath2 &&
                            w != parentU &&
                            !wPenalized &&
                            !graph.Nodes[w].IsNarrowBeam &&
                            !graph.Nodes[w].IsWallHugging &&
                            graph.Nodes[w].PlatformId == platU)
                        {
                            Vector3 posW = graph.Nodes[w].Position;
                            float dXZ = HorizontalDist(posP, posW);
                            float dY = MathF.Abs(posW.Y - posP.Y);
                            if (dXZ <= 14.0f && dY <= 6.0f)
                            {
                                float straightCost = dXZ / baseCruiseSpeed;
                                float path2Dist = distP + straightCost;
                                if (path2Dist + 1e-4f < dist[w] && path2Dist <= path1Dist + 1e-4f)
                                {
                                    dist[w] = path2Dist;
                                    prevNode[w] = parentU;
                                    prevJump[w] = null;
                                    needsLazyLos![w] = true;
                                    pq.Enqueue(w, path2Dist);
                                    usedPath2 = true;
                                }
                            }
                        }

                        if (!usedPath2 && path1Dist + 1e-5f < dist[w])
                        {
                            dist[w] = path1Dist;
                            prevNode[w] = u;
                            prevJump[w] = null;
                            needsLazyLos![w] = false;
                            pq.Enqueue(w, path1Dist);
                        }
                    }
                }
                else
                {
                    for (int adjIdx = 0; adjIdx < 2; adjIdx++)
                    {
                        var adj = adjIdx == 0 ? graph.WalkAdjacency[u] : graph.VisibilityAdjacency[u];
                        for (int ei = 0; ei < adj.Count; ei++)
                        {
                            var we = adj[ei];
                            float walkCost = we.Cost;
                            if (penalizedWalkNodes != null && penalizedWalkNodes.Contains(we.ToNodeId))
                                walkCost += 25.0f;

                            float nd = d + walkCost;
                            if (nd < dist[we.ToNodeId])
                            {
                                dist[we.ToNodeId] = nd;
                                prevNode[we.ToNodeId] = u;
                                prevJump[we.ToNodeId] = null;
                                pq.Enqueue(we.ToNodeId, nd);
                            }
                        }
                    }
                }

                foreach (var je in jumpAdj[u])
                {
                    if (je.Speed is SpeedMode.Moonspore or SpeedMode.Sprint)
                        continue;
                    if (profile == MovementProfile.Run && je.Speed == SpeedMode.Jog)
                        continue;

                    float edgeCost = ComputeEdgeCost(graph, je, penalizedJumps, penalizedWalkNodes, penalizedPlatformPairs, objective) +
                                     ComputeIncomingJumpTransitionPenalty(graph, prevNode, prevJump, state, je, profile, objective);
                    float nd = d + edgeCost;
                    if (nd < dist[je.ToNodeId] && (!useLazyTheta || !closed![je.ToNodeId]))
                    {
                        dist[je.ToNodeId] = nd;
                        prevNode[je.ToNodeId] = u;
                        prevJump[je.ToNodeId] = je;
                        if (useLazyTheta)
                            needsLazyLos![je.ToNodeId] = false;
                        pq.Enqueue(je.ToNodeId, nd);
                    }
                }

                if (hasBoosts && triggerBudget![u] > 0f)
                {
                    float boostEntryCost = objective == RouteObjectiveMode.AutoPilot ? 1.60f : 0.30f;
                    float nd = d + boostEntryCost;
                    int nextState = n + u;
                    if (nd < dist[nextState])
                    {
                        dist[nextState] = nd;
                        prevNode[nextState] = u;
                        prevJump[nextState] = null;
                        boostElapsed![nextState] = 0f;
                        pq.Enqueue(nextState, nd);
                    }
                }
            }
        }

        return new DijkstraResult { NodeCount = n, Dist = dist, PrevNode = prevNode, PrevJump = prevJump };
    }

    private static float ComputeIncomingJumpTransitionPenalty(
        SurfaceGraph graph,
        int[] prevNode,
        JumpEdge?[] prevJump,
        int currentState,
        JumpEdge nextJump,
        MovementProfile profile,
        RouteObjectiveMode objective)
    {
        if (nextJump.Kind == JumpEdgeKind.Updraft)
            return 0f;

        int n = graph.Nodes.Count;
        int cur = currentState;
        Vector2 incomingDir = Vector2.Zero;
        float incomingSpeed = CharacterPhysicsSimulator.GetBaseCruiseSpeed(profile);

        // Look back across short walk steps (<= 1.25y) so Lazy Theta* chords after landing still inherit incoming
        // jump momentum and zigzag hops (e.g. Nym 2-2 Case 2 p288 -> p384 -> p400) receive full turn cost.
        float walkedSinceJump = 0f;
        for (int hop = 0; hop < 3 && cur >= 0; hop++)
        {
            JumpEdge? pj = prevJump[cur];
            if (pj != null)
            {
                if (walkedSinceJump <= 1.25f)
                {
                    incomingDir = new Vector2(MathF.Sin(pj.HeadingRad), MathF.Cos(pj.HeadingRad));
                    incomingSpeed = pj.TargetLiftoffSpeed > 0.2f
                        ? pj.TargetLiftoffSpeed
                        : CharacterPhysicsSimulator.GetSpeedValue(pj.Speed, profile);
                }
                break;
            }

            int pState = prevNode[cur];
            if (pState < 0)
                break;
            int uIdx = cur % n;
            int pIdx = pState % n;
            Vector3 uPos = graph.Nodes[uIdx].Position;
            Vector3 pPos = graph.Nodes[pIdx].Position;
            float stepDist = Vector3.Distance(uPos, pPos);
            walkedSinceJump += stepDist;
            if (hop == 0 && stepDist > 0.04f)
            {
                Vector2 d = new(uPos.X - pPos.X, uPos.Z - pPos.Z);
                if (d.LengthSquared() > 1e-6f)
                    incomingDir = Vector2.Normalize(d);
            }
            cur = pState;
        }

        if (incomingDir == Vector2.Zero)
            return 0f;

        var contract = nextJump.ToContract();
        return ContinuousJumpRiskModel.ComputeMomentumTransitionSeconds(incomingDir, incomingSpeed, in contract, objective);
    }

    private static float ComputeEdgeCost(
        SurfaceGraph graph,
        JumpEdge je,
        HashSet<(int FromNodeId, int ToNodeId)>? penalizedJumps,
        HashSet<int>? penalizedWalkNodes,
        Dictionary<(int FromPlatformId, int ToPlatformId), int>? penalizedPlatformPairs,
        RouteObjectiveMode objective = RouteObjectiveMode.AutoPilot)
    {
        float edgeCost = je.GetCost(objective);
        if (objective == RouteObjectiveMode.AutoPilot)
        {
            if (je.FailureProbability > ContinuousJumpRiskModel.AutoPilotMaxFailureProb)
            {
                edgeCost += (je.FailureProbability - ContinuousJumpRiskModel.AutoPilotMaxFailureProb) * 28.0f;
            }
            if (je.FailureProbability > 0.15f)
            {
                edgeCost += (je.FailureProbability - 0.15f) * 28.0f;
            }
            // Reflect real timing/overshoot risk of 11.9 y/s Moonspore jumps so AutoPilot prefers Red Mushroom updrafts when comparable.
            if (je.Speed == SpeedMode.Moonspore)
            {
                edgeCost += 2.20f;
            }
        }
        // Mid-course Sylphstep Red Mushrooms cycle on a 10.07s server clock; reflect expected cycle wait in planning without altering flight timing.
        if (je.Kind == JumpEdgeKind.Updraft && je.LandingPoint.Y > je.RunwayStart.Y + 10.0f)
            edgeCost += 1.50f;
        if ((penalizedJumps != null && penalizedJumps.Contains((je.FromNodeId, je.ToNodeId))) ||
            (penalizedWalkNodes != null && penalizedWalkNodes.Contains(je.FromNodeId)))
        {
            edgeCost += 120.0f;
        }

        if (penalizedPlatformPairs != null)
        {
            int fromPid = graph.Nodes[je.FromNodeId].PlatformId;
            int toPid = graph.Nodes[je.ToNodeId].PlatformId;
            if (fromPid >= 0 && toPid >= 0 && fromPid != toPid &&
                penalizedPlatformPairs.TryGetValue((fromPid, toPid), out int failCount) &&
                failCount >= 2)
            {
                edgeCost += 45.0f * (failCount - 1);
            }
        }

        return edgeCost;
    }

    internal static (int node, float cost) FindBestGoal(DijkstraResult res, List<int> goalNodes)
    {
        int bestNode = -1;
        float bestCost = float.PositiveInfinity;
        foreach (int g in goalNodes)
        {
            if (res.Dist[g] < bestCost)
            {
                bestCost = res.Dist[g];
                bestNode = g;
            }
        }
        return (bestNode, bestCost);
    }

    internal static List<RouteSegment> ReconstructSegments(
        SurfaceGraph graph,
        DijkstraResult res,
        int fromNode,
        int toNode,
        CollisionMesh? collision = null,
        CourseMarker? avoidGoal = null,
        IReadOnlyList<List<JumpEdge>>? jumpAdj = null,
        HashSet<(int FromNodeId, int ToNodeId)>? penalizedJumps = null,
        HashSet<int>? penalizedWalkNodes = null)
    {
        int n = res.NodeCount > 0 ? res.NodeCount : graph.Nodes.Count;
        int NodeOf(int state) => state >= n ? state % n : state;

        var steps = new List<GraphStep>();
        int cur = toNode;
        while (cur != fromNode && cur >= 0)
        {
            int p = res.PrevNode[cur];
            if (p < 0)
                break;
            steps.Add(new GraphStep(p, cur, res.PrevJump[cur], res.Dist[cur] - res.Dist[p]));
            cur = p;
        }
        steps.Reverse();

        var segments = new List<RouteSegment>();
        var currentWalk = new List<Vector3>();
        float currentWalkTime = 0f;
        JumpEdge? prevManeuver = null;

        void FlushWalk(JumpEdge? prevM, JumpEdge? nextM)
        {
            if (currentWalk.Count == 0)
                return;

            if (prevM != null &&
                (prevM.Kind is JumpEdgeKind.Jump or JumpEdgeKind.DropOff or JumpEdgeKind.Updraft) &&
                currentWalk.Count >= 2 &&
                collision != null &&
                MathF.Abs(prevM.LandingPoint.Y - currentWalk[0].Y) <= 0.65f)
            {
                Vector3 nextPt = currentWalk[1];
                if (Vector3.Distance(prevM.LandingPoint, nextPt) <= 24.0f &&
                    MathF.Abs(prevM.LandingPoint.Y - nextPt.Y) <= 6.5f &&
                    CanWalkStraightSafe(prevM.LandingPoint, nextPt, collision, graph, avoidGoal))
                {
                    currentWalk[0] = prevM.LandingPoint;

                    while (currentWalk.Count >= 3)
                    {
                        Vector3 p0 = currentWalk[0];
                        Vector3 p2 = currentWalk[2];
                        if (Vector3.Distance(p0, p2) <= 24.0f &&
                            MathF.Abs(p0.Y - p2.Y) <= 6.5f &&
                            CanWalkStraightSafe(p0, p2, collision, graph, avoidGoal))
                        {
                            currentWalk.RemoveAt(1);
                        }
                        else
                        {
                            break;
                        }
                    }
                }
            }

            if (nextM != null &&
                (nextM.Kind is JumpEdgeKind.Jump or JumpEdgeKind.DropOff) &&
                currentWalk.Count >= 2 &&
                Vector3.Distance(currentWalk[^1], nextM.RunwayStart) > 0.05f)
            {
                while (currentWalk.Count >= 2)
                {
                    Vector3 prevWp = currentWalk[^2];
                    Vector3 tailWp = currentWalk[^1];
                    bool prevCloser = Vector3.Distance(prevWp, nextM.RunwayStart) <=
                                      Vector3.Distance(tailWp, nextM.RunwayStart) + 0.05f;
                    bool prevDirectLos = collision != null &&
                                         MathF.Abs(prevWp.Y - nextM.RunwayStart.Y) <= 6.5f &&
                                         Vector3.Distance(prevWp, nextM.RunwayStart) <= 24.0f &&
                                         CanWalkStraightSafe(prevWp, nextM.RunwayStart, collision, graph, avoidGoal);
                    if (!prevCloser && !prevDirectLos)
                        break;

                    currentWalk.RemoveAt(currentWalk.Count - 1);
                }

                Vector3 newTail = currentWalk[^1];
                if (Vector3.Distance(newTail, nextM.RunwayStart) > 0.05f &&
                    (collision == null || CanWalkStraightSafe(newTail, nextM.RunwayStart, collision, graph, avoidGoal)))
                {
                    currentWalk.Add(nextM.RunwayStart);
                }
            }

            List<Vector3> finalWaypoints;
            if (collision != null && currentWalk.Count >= 3)
            {
                finalWaypoints = SmoothWalkWaypoints(currentWalk, collision, graph, avoidGoal);
            }
            else if (collision != null && currentWalk.Count == 2 && HorizontalDist(currentWalk[0], currentWalk[1]) > 1.5f)
            {
                finalWaypoints = new List<Vector3>(8) { currentWalk[0] };
                AppendCollinearTerrainWaypoints(finalWaypoints, currentWalk[0], currentWalk[1], collision);
                finalWaypoints.Add(currentWalk[1]);
            }
            else
            {
                finalWaypoints = [.. currentWalk];
            }

            // P4 / Blind Spot B4 Fix: Defer colinear rolling lead-in insertion until AFTER OptimizeJumpTransitions
            // so pre-jump approach angles are not artificially masked as cosIn = 1.0 before transition swapping.
            bool skipDegenerate = nextM != null &&
                                  nextM.Kind is JumpEdgeKind.Jump or JumpEdgeKind.DropOff &&
                                  finalWaypoints.Count == 2 &&
                                  HorizontalDist(finalWaypoints[0], finalWaypoints[1]) <= 0.08f &&
                                  MathF.Abs(finalWaypoints[0].Y - finalWaypoints[1].Y) <= 0.25f;

            if (!skipDegenerate)
            {
                segments.Add(new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = finalWaypoints,
                    EstimatedSeconds = currentWalkTime
                });
            }

            currentWalk.Clear();
            currentWalkTime = 0f;
        }

        foreach (var step in steps)
        {
            int fromNodeId = NodeOf(step.FromState);
            int toNodeId = NodeOf(step.ToState);

            if (step.JumpUsed == null)
            {
                bool isInitialBoost = step.FromState < n && step.ToState >= n && fromNodeId == toNodeId;
                bool isRefreshBoost = step.FromState >= n && step.ToState == n + toNodeId && step.FromState != step.ToState && fromNodeId == toNodeId;
                if (isInitialBoost || isRefreshBoost)
                {
                    FlushWalk(prevManeuver, null);
                    prevManeuver = null;
                    segments.Add(new RouteSegment
                    {
                        Kind = RouteSegmentKind.SpeedBoost,
                        Waypoints = [graph.Nodes[toNodeId].Position],
                        EstimatedSeconds = step.Cost
                    });
                    continue;
                }

                if (step.FromState >= n && step.ToState < n && fromNodeId == toNodeId)
                    continue;

                if (currentWalk.Count == 0)
                    currentWalk.Add(graph.Nodes[fromNodeId].Position);
                currentWalk.Add(graph.Nodes[toNodeId].Position);
                currentWalkTime += step.Cost;
            }
            else
            {
                FlushWalk(prevManeuver, step.JumpUsed);
                segments.Add(new RouteSegment
                {
                    Kind = step.JumpUsed.Kind switch
                    {
                        JumpEdgeKind.DropOff => RouteSegmentKind.DropOff,
                        JumpEdgeKind.Updraft => RouteSegmentKind.Updraft,
                        _ => RouteSegmentKind.Jump
                    },
                    Maneuver = step.JumpUsed,
                    EstimatedSeconds = step.JumpUsed.Cost
                });
                prevManeuver = step.JumpUsed;
            }
        }

        FlushWalk(prevManeuver, null);

        if (jumpAdj != null && collision != null)
            OptimizeJumpTransitions(segments, graph, jumpAdj, collision, avoidGoal, penalizedJumps, penalizedWalkNodes);

        if (collision != null)
            InsertRollingLeadInWaypoints(segments, graph, collision, avoidGoal);

        return segments;
    }

    internal static void CleanAssembledRouteWaypoints(List<RouteSegment> segments)
    {
        for (int s = 0; s < segments.Count; s++)
        {
            var seg = segments[s];
            if (seg.Kind != RouteSegmentKind.Walk || seg.Waypoints.Count < 2)
                continue;

            var cleaned = new List<Vector3>(seg.Waypoints.Count) { seg.Waypoints[0] };
            for (int w = 1; w < seg.Waypoints.Count - 1; w++)
            {
                if (Vector3.Distance(cleaned[^1], seg.Waypoints[w]) >= 0.05f)
                    cleaned.Add(seg.Waypoints[w]);
            }

            Vector3 tail = seg.Waypoints[^1];
            if (cleaned.Count == 1 || Vector3.Distance(cleaned[^1], tail) >= 0.05f)
                cleaned.Add(tail);
            else
                cleaned[^1] = tail;

            if (cleaned.Count != seg.Waypoints.Count)
            {
                segments[s] = new RouteSegment
                {
                    Kind = seg.Kind,
                    Waypoints = cleaned,
                    Maneuver = seg.Maneuver,
                    EstimatedSeconds = seg.EstimatedSeconds
                };
            }
        }
    }

    internal static void OptimizeJumpTransitions(
        List<RouteSegment> segments,
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        CollisionMesh collision,
        CourseMarker? avoidGoal,
        HashSet<(int FromNodeId, int ToNodeId)>? penalizedJumps = null,
        HashSet<int>? penalizedWalkNodes = null)
    {
        static float PolylineHorizontalLen(IReadOnlyList<Vector3> wps, int fromIdx, int toIdx)
        {
            float sum = 0f;
            for (int w = fromIdx; w < toIdx; w++)
                sum += HorizontalDist(wps[w], wps[w + 1]);
            return sum;
        }

        for (int i = 0; i < segments.Count; i++)
        {
            var seg = segments[i];
            if (seg.Kind is not (RouteSegmentKind.Jump or RouteSegmentKind.DropOff) || seg.Maneuver is not { } curEdge)
                continue;
            if (curEdge.Speed is SpeedMode.Sprint or SpeedMode.Moonspore)
                continue;

            int fromPid = graph.Nodes[curEdge.FromNodeId].PlatformId;
            int toPid = graph.Nodes[curEdge.ToNodeId].PlatformId;
            if (fromPid < 0 || toPid < 0)
                continue;

            RouteSegment? prevWalk = i > 0 && segments[i - 1].Kind == RouteSegmentKind.Walk && segments[i - 1].Waypoints.Count >= 2
                ? segments[i - 1]
                : null;
            JumpEdge? prevJumpM = prevWalk == null && i > 0 && segments[i - 1].Maneuver is { } pjm
                ? pjm
                : null;
            RouteSegment? nextWalk = i + 1 < segments.Count && segments[i + 1].Kind == RouteSegmentKind.Walk && segments[i + 1].Waypoints.Count >= 2
                ? segments[i + 1]
                : null;
            if (prevWalk == null && prevJumpM == null && nextWalk == null)
                continue;

            float cruiseSpd = curEdge.Speed == SpeedMode.Run ? FfxivPhysicsConstants.RunSpeed : FfxivPhysicsConstants.JogSpeed;
            Vector2 curJumpDir = new(MathF.Sin(curEdge.HeadingRad), MathF.Cos(curEdge.HeadingRad));
            float worstDot = 1.0f;
            if (prevWalk != null)
            {
                Vector2 appDir = NormalizeXZ2(curEdge.RunwayStart, prevWalk.Waypoints[^2]);
                if (appDir != Vector2.Zero)
                    worstDot = MathF.Min(worstDot, Vector2.Dot(appDir, curJumpDir));
            }
            if (nextWalk != null)
            {
                Vector2 depDir = NormalizeXZ2(nextWalk.Waypoints[1], curEdge.LandingPoint);
                if (depDir != Vector2.Zero)
                    worstDot = MathF.Min(worstDot, Vector2.Dot(curJumpDir, depDir));
            }

            bool nextIsTerminalGoalWalk = avoidGoal == null &&
                                          nextWalk != null &&
                                          i + 1 == segments.Count - 1 &&
                                          nextWalk.Waypoints.Count >= 2;

            float prevLegLen = prevWalk != null ? PolylineHorizontalLen(prevWalk.Waypoints, 0, prevWalk.Waypoints.Count - 1) : 0f;
            float nextLegLen = nextWalk != null ? PolylineHorizontalLen(nextWalk.Waypoints, 0, nextWalk.Waypoints.Count - 1) : 0f;
            Vector2? prevJumpDirXZ = null;
            if (prevWalk == null && prevJumpM != null && prevJumpM.Kind is JumpEdgeKind.Jump or JumpEdgeKind.DropOff)
            {
                prevJumpDirXZ = new Vector2(MathF.Sin(prevJumpM.HeadingRad), MathF.Cos(prevJumpM.HeadingRad));
            }
            else if (prevWalk != null && prevLegLen <= 1.25f && i >= 2 && segments[i - 2].Maneuver is { } pjm2 &&
                     pjm2.Kind is JumpEdgeKind.Jump or JumpEdgeKind.DropOff)
            {
                prevJumpDirXZ = new Vector2(MathF.Sin(pjm2.HeadingRad), MathF.Cos(pjm2.HeadingRad));
            }
            if (prevJumpDirXZ.HasValue)
                worstDot = MathF.Min(worstDot, Vector2.Dot(prevJumpDirXZ.Value, curJumpDir));
            if (worstDot >= 0.82f && prevLegLen < 2.2f && nextLegLen < 2.2f)
                continue;

            bool sharpTurnFix = worstDot < -0.15f;
            float maxCandExtraCost = sharpTurnFix ? 1.50f : 0.90f;
            float minScoreGain = sharpTurnFix ? 0.18f : 0.12f;

            // Baseline score over full prevWalk + curEdge + nextWalk span
            Vector3 basePrevAnchor = prevWalk != null ? prevWalk.Waypoints[^2] : (prevJumpM != null ? prevJumpM.LandingPoint : default);
            Vector3 baseNextAnchor = nextWalk != null ? nextWalk.Waypoints[1] : default;
            float baseEdgeScore = ScoreTransition(prevWalk != null, basePrevAnchor, nextWalk != null, baseNextAnchor, curEdge, cruiseSpd, prevJumpDirXZ, out float baseMinDot);
            float basePrefixWalkSec = prevWalk != null ? PolylineHorizontalLen(prevWalk.Waypoints, 0, prevWalk.Waypoints.Count - 2) / cruiseSpd : 0f;
            float baseSuffixWalkSec = nextWalk != null ? PolylineHorizontalLen(nextWalk.Waypoints, 1, nextWalk.Waypoints.Count - 1) / cruiseSpd : 0f;
            float baseTotalScore = basePrefixWalkSec + baseEdgeScore + baseSuffixWalkSec;

            JumpEdge? bestSwap = null;
            bool bestSwapDirectToGoal = false;
            int bestPwIdx = -1;
            int bestNwIdx = -1;
            Vector3? bestBridgeMidPos = null;
            bool bestUsedPrevJumpBridge = false;
            float bestTotalScore = baseTotalScore;

            if (!graph.PlatformNodes.TryGetValue(fromPid, out var fromNodes))
                continue;

            int[]? prevWalkNodes = null;
            Dictionary<(int PwIdx, int MidId), bool>? bridgeFirstLegCache = null;
            List<int>? bridgeCandidates = null;
            if (prevWalk != null)
            {
                int pwCount = prevWalk.Waypoints.Count - 1;
                prevWalkNodes = new int[pwCount];
                for (int pw = 0; pw < pwCount; pw++)
                    prevWalkNodes[pw] = graph.FindNearestNode(prevWalk.Waypoints[pw], maxRadiusXZ: 0.65f, maxDeltaY: 0.65f, requiredPlatformId: fromPid, excludeGoal: true);
            }

            for (int fn = 0; fn < fromNodes.Count; fn++)
            {
                int srcId = fromNodes[fn];
                var edges = jumpAdj[srcId];
                for (int e = 0; e < edges.Count; e++)
                {
                    var cand = edges[e];
                    if (cand.Kind is not (JumpEdgeKind.Jump or JumpEdgeKind.DropOff) ||
                        cand.Speed is SpeedMode.Sprint or SpeedMode.Moonspore ||
                        graph.Nodes[cand.ToNodeId].PlatformId != toPid ||
                        cand.Cost > curEdge.Cost + maxCandExtraCost)
                    {
                        continue;
                    }

                    if ((penalizedJumps != null && penalizedJumps.Contains((cand.FromNodeId, cand.ToNodeId))) ||
                        (penalizedWalkNodes != null && penalizedWalkNodes.Contains(cand.FromNodeId)))
                    {
                        continue;
                    }

                    bool curHealthyMargins = curEdge.LandMarginFront >= 0.24f &&
                                             curEdge.LandMarginBack >= 0.20f &&
                                             curEdge.SafeLateralHalfWidth >= 0.18f;
                    if (curHealthyMargins &&
                        cand.Kind == JumpEdgeKind.Jump &&
                        (cand.LandMarginFront < 0.20f || cand.LandMarginBack < 0.18f || cand.SafeLateralHalfWidth < 0.16f))
                    {
                        continue;
                    }

                    if (cand.FailureProbability > ContinuousJumpRiskModel.AutoPilotMaxFailureProb &&
                        cand.FailureProbability > curEdge.FailureProbability + 0.01f)
                    {
                        continue;
                    }

                    if (HorizontalDist(cand.RunwayStart, curEdge.RunwayStart) > 18.0f ||
                        HorizontalDist(cand.LandingPoint, curEdge.LandingPoint) > 18.0f)
                    {
                        continue;
                    }

                    if (prevWalk == null && prevJumpM == null && HorizontalDist(cand.RunwayStart, curEdge.RunwayStart) > 0.35f)
                        continue;

                    if (nextWalk == null &&
                        (HorizontalDist(cand.LandingPoint, curEdge.LandingPoint) > 0.35f ||
                         graph.Nodes[cand.ToNodeId].IsGoalZone != graph.Nodes[curEdge.ToNodeId].IsGoalZone))
                    {
                        continue;
                    }

                    int chosenPwIdx = -1;
                    Vector3? chosenBridgeMidPos = null;
                    bool usedPrevJumpBridge = false;
                    float candPrefixWalkSec = 0f;
                    Vector3 candPrevAnchor = default;
                    bool hasCandPrev = false;

                    if (prevWalk != null)
                    {
                        for (int pw = 0; pw <= prevWalk.Waypoints.Count - 2; pw++)
                        {
                            Vector3 wp = prevWalk.Waypoints[pw];
                            if (HorizontalDist(wp, cand.RunwayStart) <= 22.0f &&
                                MathF.Abs(wp.Y - cand.RunwayStart.Y) <= 5.5f &&
                                CanWalkStraightSafe(wp, cand.RunwayStart, collision, graph, avoidGoal))
                            {
                                chosenPwIdx = pw;
                                candPrevAnchor = wp;
                                candPrefixWalkSec = PolylineHorizontalLen(prevWalk.Waypoints, 0, pw) / cruiseSpd;
                                hasCandPrev = true;
                                break;
                            }
                        }
                        if (chosenPwIdx < 0)
                        {
                            // Fallback: 1-hub intra-platform visibility bridge on curved/arched paths
                            bridgeFirstLegCache ??= new Dictionary<(int PwIdx, int MidId), bool>();
                            bridgeCandidates ??= new List<int>(16);
                            graph.PlatformAnchors.TryGetValue(fromPid, out var pAnchors);
                            for (int pw = 0; pw <= prevWalk.Waypoints.Count - 2 && chosenPwIdx < 0; pw++)
                            {
                                Vector3 wp = prevWalk.Waypoints[pw];
                                float directXZ = HorizontalDist(wp, cand.RunwayStart);
                                if (directXZ > 26.0f || MathF.Abs(wp.Y - cand.RunwayStart.Y) > 7.5f)
                                    continue;

                                float maxBridgeSum = directXZ * 2.2f + 4.0f;
                                var ranked = new List<(int MidId, float SumXZ)>();
                                bridgeCandidates.Clear();

                                int wpNode = prevWalkNodes![pw];
                                if (wpNode >= 0 && wpNode < graph.VisibilityAdjacency.Count)
                                {
                                    var visEdges = graph.VisibilityAdjacency[wpNode];
                                    for (int vi = 0; vi < visEdges.Count; vi++)
                                        bridgeCandidates.Add(visEdges[vi].ToNodeId);
                                }
                                if (pAnchors != null)
                                {
                                    for (int ai = 0; ai < pAnchors.Count; ai++)
                                        bridgeCandidates.Add(pAnchors[ai]);
                                }

                                var seenMid = new HashSet<int>();
                                for (int bi = 0; bi < bridgeCandidates.Count; bi++)
                                {
                                    int midId = bridgeCandidates[bi];
                                    if (!seenMid.Add(midId) || graph.Nodes[midId].PlatformId != fromPid || graph.Nodes[midId].IsGoalZone)
                                        continue;

                                    Vector3 midPos = graph.Nodes[midId].Position;
                                    if (avoidGoal != null && avoidGoal.ContainsPoint(midPos, extraRadius: 0.30f))
                                        continue;
                                    if (MathF.Abs(wp.Y - midPos.Y) > 5.5f || MathF.Abs(midPos.Y - cand.RunwayStart.Y) > 5.5f)
                                        continue;
                                    float d1 = HorizontalDist(wp, midPos);
                                    float d2 = HorizontalDist(midPos, cand.RunwayStart);
                                    if (d1 < 0.35f || d1 > 18.0f || d2 < 0.35f || d2 > 18.0f || d1 + d2 > maxBridgeSum)
                                        continue;
                                    ranked.Add((midId, d1 + d2));
                                }

                                ranked.Sort((a, b) =>
                                {
                                    int cmp = a.SumXZ.CompareTo(b.SumXZ);
                                    return cmp != 0 ? cmp : a.MidId.CompareTo(b.MidId);
                                });

                                int limit = Math.Min(8, ranked.Count);
                                for (int ri = 0; ri < limit; ri++)
                                {
                                    int midId = ranked[ri].MidId;
                                    Vector3 midPos = graph.Nodes[midId].Position;
                                    var key = (pw, midId);
                                    if (!bridgeFirstLegCache.TryGetValue(key, out bool firstOk))
                                    {
                                        firstOk = CanWalkStraightSafe(wp, midPos, collision, graph, avoidGoal);
                                        bridgeFirstLegCache[key] = firstOk;
                                    }
                                    if (!firstOk)
                                        continue;
                                    if (!CanWalkStraightSafe(midPos, cand.RunwayStart, collision, graph, avoidGoal))
                                        continue;

                                    chosenPwIdx = pw;
                                    chosenBridgeMidPos = midPos;
                                    candPrevAnchor = midPos;
                                    candPrefixWalkSec = (PolylineHorizontalLen(prevWalk.Waypoints, 0, pw) + HorizontalDist(wp, midPos)) / cruiseSpd;
                                    hasCandPrev = true;
                                    break;
                                }
                            }
                        }
                        if (chosenPwIdx < 0)
                            continue;
                    }
                    else if (prevJumpM != null)
                    {
                        float bridgeDist = HorizontalDist(prevJumpM.LandingPoint, cand.RunwayStart);
                        if (bridgeDist <= 0.35f)
                        {
                            usedPrevJumpBridge = bridgeDist > 0.08f;
                        }
                        else if (bridgeDist <= 3.5f &&
                                 MathF.Abs(prevJumpM.LandingPoint.Y - cand.RunwayStart.Y) <= 1.2f &&
                                 CanWalkStraightSafe(prevJumpM.LandingPoint, cand.RunwayStart, collision, graph, avoidGoal))
                        {
                            usedPrevJumpBridge = true;
                            candPrevAnchor = prevJumpM.LandingPoint;
                            hasCandPrev = true;
                        }
                        else
                        {
                            continue;
                        }
                    }

                    bool directToGoal = nextIsTerminalGoalWalk && graph.Nodes[cand.ToNodeId].IsGoalZone;
                    int chosenNwIdx = -1;
                    float candSuffixWalkSec = 0f;
                    Vector3 candNextAnchor = default;
                    bool hasCandNext = false;

                    if (!directToGoal && nextWalk != null)
                    {
                        for (int nw = nextWalk.Waypoints.Count - 1; nw >= 1; nw--)
                        {
                            Vector3 wp = nextWalk.Waypoints[nw];
                            if (HorizontalDist(cand.LandingPoint, wp) <= 22.0f &&
                                MathF.Abs(cand.LandingPoint.Y - wp.Y) <= 5.5f &&
                                CanWalkStraightSafe(cand.LandingPoint, wp, collision, graph, avoidGoal))
                            {
                                chosenNwIdx = nw;
                                candNextAnchor = wp;
                                candSuffixWalkSec = PolylineHorizontalLen(nextWalk.Waypoints, nw, nextWalk.Waypoints.Count - 1) / cruiseSpd;
                                hasCandNext = true;
                                break;
                            }
                        }
                        if (chosenNwIdx < 0)
                            continue;
                    }

                    float candEdgeScore = ScoreTransition(hasCandPrev, candPrevAnchor, hasCandNext, candNextAnchor, cand, cruiseSpd, prevJumpDirXZ, out float minDot);
                    float candTotalScore = candPrefixWalkSec + candEdgeScore + candSuffixWalkSec;
                    bool losesRolling = curEdge.SupportsRolling && !cand.SupportsRolling && cand.Kind == JumpEdgeKind.Jump;
                    bool dotAcceptable = minDot >= baseMinDot - 0.05f || minDot >= 0.65f;
                    float requiredGain = losesRolling ? MathF.Max(minScoreGain, 0.35f) : minScoreGain;
                    if (dotAcceptable && (!losesRolling || (baseMinDot < 0f && minDot >= 0.45f) || candTotalScore + 0.45f < bestTotalScore) && candTotalScore + requiredGain < bestTotalScore)
                    {
                        bestTotalScore = candTotalScore;
                        bestSwap = cand;
                        bestSwapDirectToGoal = directToGoal;
                        bestPwIdx = chosenPwIdx;
                        bestNwIdx = chosenNwIdx;
                        bestBridgeMidPos = chosenBridgeMidPos;
                        bestUsedPrevJumpBridge = usedPrevJumpBridge;
                    }
                }
            }

            if (bestSwap != null)
            {
                segments[i] = new RouteSegment
                {
                    Kind = bestSwap.Kind == JumpEdgeKind.DropOff ? RouteSegmentKind.DropOff : RouteSegmentKind.Jump,
                    Maneuver = bestSwap,
                    EstimatedSeconds = bestSwap.Cost
                };
                if (bestSwapDirectToGoal && nextWalk != null)
                {
                    segments.RemoveAt(i + 1);
                }
                else if (nextWalk != null && bestNwIdx >= 1)
                {
                    var wps = new List<Vector3>(nextWalk.Waypoints.Count - bestNwIdx + 1) { bestSwap.LandingPoint };
                    AppendCollinearTerrainWaypoints(wps, bestSwap.LandingPoint, nextWalk.Waypoints[bestNwIdx], collision);
                    for (int nw = bestNwIdx; nw < nextWalk.Waypoints.Count; nw++)
                        wps.Add(nextWalk.Waypoints[nw]);
                    var smoothedNext = wps.Count >= 3 ? SmoothWalkWaypoints(wps, collision, graph, avoidGoal) : wps;
                    float lenNext = 0f;
                    for (int w = 0; w + 1 < smoothedNext.Count; w++)
                        lenNext += HorizontalDist(smoothedNext[w], smoothedNext[w + 1]);
                    segments[i + 1] = new RouteSegment
                    {
                        Kind = nextWalk.Kind,
                        Waypoints = smoothedNext,
                        EstimatedSeconds = lenNext / cruiseSpd
                    };
                }

                if (prevWalk != null && bestPwIdx >= 0)
                {
                    var wps = new List<Vector3>(bestPwIdx + (bestBridgeMidPos.HasValue ? 4 : 2));
                    for (int pw = 0; pw <= bestPwIdx; pw++)
                        wps.Add(prevWalk.Waypoints[pw]);
                    if (bestBridgeMidPos is { } midPos)
                    {
                        AppendCollinearTerrainWaypoints(wps, prevWalk.Waypoints[bestPwIdx], midPos, collision);
                        wps.Add(midPos);
                        AppendCollinearTerrainWaypoints(wps, midPos, bestSwap.RunwayStart, collision);
                    }
                    else
                    {
                        AppendCollinearTerrainWaypoints(wps, prevWalk.Waypoints[bestPwIdx], bestSwap.RunwayStart, collision);
                    }
                    wps.Add(bestSwap.RunwayStart);
                    var smoothedPrev = wps.Count >= 3 ? SmoothWalkWaypoints(wps, collision, graph, avoidGoal) : wps;
                    float lenPrev = 0f;
                    for (int w = 0; w + 1 < smoothedPrev.Count; w++)
                        lenPrev += HorizontalDist(smoothedPrev[w], smoothedPrev[w + 1]);
                    segments[i - 1] = new RouteSegment
                    {
                        Kind = prevWalk.Kind,
                        Waypoints = smoothedPrev,
                        EstimatedSeconds = lenPrev / cruiseSpd
                    };
                }
                else if (bestUsedPrevJumpBridge && prevJumpM != null)
                {
                    var bridgeWps = new List<Vector3> { prevJumpM.LandingPoint };
                    AppendCollinearTerrainWaypoints(bridgeWps, prevJumpM.LandingPoint, bestSwap.RunwayStart, collision);
                    bridgeWps.Add(bestSwap.RunwayStart);
                    float lenBridge = 0f;
                    for (int w = 0; w + 1 < bridgeWps.Count; w++)
                        lenBridge += HorizontalDist(bridgeWps[w], bridgeWps[w + 1]);
                    segments.Insert(i, new RouteSegment
                    {
                        Kind = RouteSegmentKind.Walk,
                        Waypoints = bridgeWps,
                        EstimatedSeconds = lenBridge / cruiseSpd
                    });
                    i++;
                }
            }
        }
    }

    internal static void InsertRollingLeadInWaypoints(
        List<RouteSegment> segments,
        SurfaceGraph graph,
        CollisionMesh collision,
        CourseMarker? avoidGoal)
    {
        for (int i = 0; i + 1 < segments.Count; i++)
        {
            var walkSeg = segments[i];
            var nextSeg = segments[i + 1];
            if (walkSeg.Kind != RouteSegmentKind.Walk ||
                walkSeg.Waypoints.Count < 2 ||
                nextSeg.Kind is not (RouteSegmentKind.Jump or RouteSegmentKind.DropOff) ||
                nextSeg.Maneuver is not { } nextM ||
                nextM.StandDuringStartup ||
                nextM.Speed is not (SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore))
            {
                continue;
            }

            float runwayLen = HorizontalDist(nextM.RunwayStart, nextM.TakeoffPoint);
            bool isDropOff = nextSeg.Kind == RouteSegmentKind.DropOff;
            if (!isDropOff && !nextM.SupportsRolling)
            {
                if (runwayLen < 0.30f || (!nextM.RequiresPrecisionAlign && nextM.Cost > 4.50f))
                    continue;
            }
            if (!isDropOff)
            {
                float maxSlopeDy = nextM.SupportsRolling
                    ? MathF.Max(0.28f, runwayLen * MathF.Tan(FfxivPhysicsConstants.MaxWalkableSlopeRad) + 0.12f)
                    : MathF.Max(0.18f, runwayLen * 0.55f);
                if (MathF.Abs(nextM.TakeoffPoint.Y - nextM.RunwayStart.Y) > maxSlopeDy)
                    continue;
            }

            Vector3 prevWp = walkSeg.Waypoints[^2];
            Vector3 rw = walkSeg.Waypoints[^1];
            Vector2 jumpDir = new(MathF.Sin(nextM.HeadingRad), MathF.Cos(nextM.HeadingRad));
            Vector2 inVec = new(rw.X - prevWp.X, rw.Z - prevWp.Z);
            float inLen = inVec.Length();
            if (inLen < 0.70f)
                continue;

            float cosIn = Vector2.Dot(inVec / inLen, jumpDir);
            if (cosIn >= 0.15f && cosIn < 0.985f)
            {
                ReadOnlySpan<float> leadDists = [0.75f, 0.50f];
                for (int li = 0; li < leadDists.Length; li++)
                {
                    float ld = leadDists[li];
                    Vector3 leadProbe = new(rw.X - jumpDir.X * ld, rw.Y, rw.Z - jumpDir.Y * ld);
                    if (collision.RaycastDown(leadProbe.X, rw.Y + 0.75f, leadProbe.Z, 1.55f, out RaycastHit leadHit, walkableOnly: true) &&
                        MathF.Abs(leadHit.Point.Y - rw.Y) <= 0.48f &&
                        HorizontalDist(prevWp, leadHit.Point) >= 0.20f &&
                        HorizontalDist(prevWp, leadHit.Point) + ld <= inLen + 0.45f &&
                        CanWalkStraightSafe(prevWp, leadHit.Point, collision, graph, avoidGoal) &&
                        CanWalkStraightSafe(leadHit.Point, rw, collision, graph, avoidGoal))
                    {
                        walkSeg.Waypoints.Insert(walkSeg.Waypoints.Count - 1, leadHit.Point);
                        break;
                    }
                }
            }
        }
    }

    internal static void TrimTrophyCylinderWalkEndpoint(
        List<RouteSegment> segments,
        CourseMarker trophy,
        bool isArrivalEnd,
        CollisionMesh collision,
        SurfaceGraph graph,
        CourseMarker? avoidGoal)
    {
        if (segments.Count == 0 || trophy.RadiusXZ < 0.45f)
            return;

        const float targetRadius = 0.18f;
        float safeRadius = Math.Clamp(trophy.RadiusXZ - 0.57f, 0.14f, targetRadius);
        var seg = isArrivalEnd ? segments[^1] : segments[0];
        if (seg.Kind != RouteSegmentKind.Walk || seg.Waypoints.Count < 2)
            return;

        ReadOnlySpan<float> pullRadii = [0.12f, safeRadius];

        if (isArrivalEnd)
        {
            Vector3 prev = seg.Waypoints[^2];
            Vector3 end = seg.Waypoints[^1];
            float dEnd = HorizontalDist(end, trophy.Position);
            float dPrev = HorizontalDist(prev, trophy.Position);
            if (dEnd <= safeRadius && dPrev > safeRadius + 0.12f)
            {
                Vector2 ray = NormalizeXZ2(prev, trophy.Position);
                Vector3 cand = new(trophy.Position.X + ray.X * safeRadius, end.Y, trophy.Position.Z + ray.Y * safeRadius);
                if (collision.RaycastDown(cand.X, end.Y + 0.65f, cand.Z, 1.35f, out RaycastHit hit, walkableOnly: true) &&
                    MathF.Abs(hit.Point.Y - end.Y) <= 0.25f &&
                    trophy.ContainsPoint(hit.Point, extraRadius: -0.05f) &&
                    CanWalkStraightSafe(prev, hit.Point, collision, graph, avoidGoal))
                {
                    seg.Waypoints[^1] = hit.Point;
                }
            }
            else if (dEnd > safeRadius && dEnd <= trophy.RadiusXZ + 0.55f)
            {
                Vector2 ray = NormalizeXZ2(dEnd > 0.05f ? end : prev, trophy.Position);
                for (int ri = 0; ri < pullRadii.Length; ri++)
                {
                    float r = pullRadii[ri];
                    Vector3 cand = new(trophy.Position.X + ray.X * r, end.Y, trophy.Position.Z + ray.Y * r);
                    if (!collision.RaycastDown(cand.X, end.Y + 0.65f, cand.Z, 1.35f, out RaycastHit hit, walkableOnly: true) ||
                        MathF.Abs(hit.Point.Y - end.Y) > 0.30f ||
                        !trophy.ContainsPoint(hit.Point, extraRadius: -0.05f))
                    {
                        continue;
                    }

                    if (CanWalkStraightSafe(prev, hit.Point, collision, graph, avoidGoal))
                    {
                        seg.Waypoints[^1] = hit.Point;
                        break;
                    }

                    if (HorizontalDist(end, hit.Point) >= 0.05f &&
                        CanWalkStraightSafe(end, hit.Point, collision, graph, avoidGoal))
                    {
                        seg.Waypoints.Add(hit.Point);
                        break;
                    }
                }
            }
        }
        else
        {
            Vector3 start = seg.Waypoints[0];
            Vector3 next = seg.Waypoints[1];
            float dStart = HorizontalDist(start, trophy.Position);
            float dNext = HorizontalDist(next, trophy.Position);
            if (dStart <= safeRadius && dNext > safeRadius + 0.12f)
            {
                Vector2 ray = NormalizeXZ2(next, trophy.Position);
                Vector3 cand = new(trophy.Position.X + ray.X * safeRadius, start.Y, trophy.Position.Z + ray.Y * safeRadius);
                if (collision.RaycastDown(cand.X, start.Y + 0.65f, cand.Z, 1.35f, out RaycastHit hit, walkableOnly: true) &&
                    MathF.Abs(hit.Point.Y - start.Y) <= 0.25f &&
                    trophy.ContainsPoint(hit.Point, extraRadius: -0.05f) &&
                    CanWalkStraightSafe(hit.Point, next, collision, graph, avoidGoal))
                {
                    seg.Waypoints[0] = hit.Point;
                }
            }
            else if (dStart > safeRadius && dStart <= trophy.RadiusXZ + 0.55f)
            {
                Vector2 ray = NormalizeXZ2(dStart > 0.05f ? start : next, trophy.Position);
                for (int ri = 0; ri < pullRadii.Length; ri++)
                {
                    float r = pullRadii[ri];
                    Vector3 cand = new(trophy.Position.X + ray.X * r, start.Y, trophy.Position.Z + ray.Y * r);
                    if (!collision.RaycastDown(cand.X, start.Y + 0.65f, cand.Z, 1.35f, out RaycastHit hit, walkableOnly: true) ||
                        MathF.Abs(hit.Point.Y - start.Y) > 0.30f ||
                        !trophy.ContainsPoint(hit.Point, extraRadius: -0.05f))
                    {
                        continue;
                    }

                    if (CanWalkStraightSafe(hit.Point, next, collision, graph, avoidGoal))
                    {
                        seg.Waypoints[0] = hit.Point;
                        break;
                    }

                    if (HorizontalDist(start, hit.Point) >= 0.05f &&
                        CanWalkStraightSafe(hit.Point, start, collision, graph, avoidGoal))
                    {
                        seg.Waypoints.Insert(0, hit.Point);
                        break;
                    }
                }
            }
        }
    }

    private static float ScoreTransition(
        bool hasPrev,
        Vector3 prevAnchor,
        bool hasNext,
        Vector3 nextAnchor,
        JumpEdge edge,
        float cruiseSpeed,
        Vector2? prevJumpDirXZ,
        out float minDot)
    {
        Vector2 jDir = new(MathF.Sin(edge.HeadingRad), MathF.Cos(edge.HeadingRad));
        float distSum = 0f;
        float turnCostSec = 0f;
        minDot = 1.0f;

        if (prevJumpDirXZ.HasValue)
        {
            float dotPrevJump = Vector2.Dot(prevJumpDirXZ.Value, jDir);
            minDot = MathF.Min(minDot, dotPrevJump);
            turnCostSec += 0.55f * (1.0f - dotPrevJump);
            if (dotPrevJump < -0.10f)
                turnCostSec += (-0.10f - dotPrevJump) * 0.90f;
        }

        if (hasPrev)
        {
            distSum += HorizontalDist(prevAnchor, edge.RunwayStart);
            Vector2 d = NormalizeXZ2(edge.RunwayStart, prevAnchor);
            if (d != Vector2.Zero)
            {
                float dotIn = Vector2.Dot(d, jDir);
                minDot = MathF.Min(minDot, dotIn);
                turnCostSec += 0.45f * (1.0f - dotIn);
                if (dotIn < -0.10f)
                    turnCostSec += (-0.10f - dotIn) * 0.75f;
            }
        }

        if (hasNext)
        {
            distSum += HorizontalDist(edge.LandingPoint, nextAnchor);
            Vector2 d = NormalizeXZ2(nextAnchor, edge.LandingPoint);
            if (d != Vector2.Zero)
            {
                float dotOut = Vector2.Dot(jDir, d);
                minDot = MathF.Min(minDot, dotOut);
                turnCostSec += 0.35f * (1.0f - dotOut);
            }
        }

        float walkSec = distSum / MathF.Max(1.0f, cruiseSpeed);
        float edgeAlign = edge.SupportsRolling ? 0.04f : (edge.Kind == JumpEdgeKind.Jump ? 0.45f : 0.22f);
        float baseOverhead = edge.SupportsRolling ? 0.22f : 0.28f;
        float riskExcess = edge.PhysicalSeconds > 0f
            ? MathF.Max(0f, edge.Cost - edge.PhysicalSeconds - baseOverhead)
            : 0f;
        float edgeSec = edge.PhysicalSeconds > 0f ? edge.PhysicalSeconds + edgeAlign + riskExcess : edge.Cost;
        return walkSec + edgeSec + turnCostSec;
    }

    private static Vector2 NormalizeXZ2(Vector3 to, Vector3 from)
    {
        Vector2 d = new(to.X - from.X, to.Z - from.Z);
        float len = d.Length();
        return len > 1e-4f ? d / len : Vector2.Zero;
    }

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        PolylineGeometry.HorizontalDist(a, b);

    internal static List<Vector3> SmoothWalkWaypoints(
        List<Vector3> waypoints,
        CollisionMesh collision,
        SurfaceGraph graph,
        CourseMarker? avoidGoal = null)
    {
        var smoothed = new List<Vector3>(waypoints.Count) { waypoints[0] };
        int i = 0;
        while (i < waypoints.Count - 1)
        {
            int chosen = i + 1;
            for (int j = waypoints.Count - 1; j >= i + 2; j--)
            {
                if (HorizontalDist(waypoints[i], waypoints[j]) > 28.0f ||
                    MathF.Abs(waypoints[i].Y - waypoints[j].Y) > 7.5f)
                {
                    continue;
                }

                if (CanWalkStraightSafe(waypoints[i], waypoints[j], collision, graph, avoidGoal))
                {
                    chosen = j;
                    break;
                }
            }

            if (chosen >= i + 2 ||
                MathF.Abs(waypoints[chosen].Y - waypoints[i].Y) > 1.8f ||
                HorizontalDist(waypoints[i], waypoints[chosen]) > 4.5f)
            {
                AppendCollinearTerrainWaypoints(smoothed, waypoints[i], waypoints[chosen], collision);
            }
            smoothed.Add(waypoints[chosen]);
            i = chosen;
        }

        return smoothed;
    }

    internal static void AppendCollinearTerrainWaypoints(
        List<Vector3> outList,
        Vector3 a,
        Vector3 b,
        CollisionMesh collision,
        float deviationThresholdY = 0.32f,
        float emitSpacingXZ = 3.5f)
    {
        float distXZ = HorizontalDist(a, b);
        if (distXZ <= 1.5f)
            return;

        float totalDy = MathF.Abs(b.Y - a.Y);
        bool needsSubdivision = totalDy > FfxivPhysicsConstants.MaxStepHeight - 0.05f;
        if (!needsSubdivision)
        {
            int probeSteps = Math.Clamp((int)MathF.Ceiling(distXZ / 0.50f), 3, 64);
            float prevY = a.Y;
            for (int s = 1; s < probeSteps; s++)
            {
                float u = (float)s / probeSteps;
                Vector3 p = Vector3.Lerp(a, b, u);
                if (!collision.RaycastDown(p.X, prevY + 1.25f, p.Z, 1.97f, out RaycastHit hit, walkableOnly: true))
                    continue;
                prevY = hit.Point.Y;
                if (MathF.Abs(hit.Point.Y - p.Y) > deviationThresholdY)
                {
                    needsSubdivision = true;
                    break;
                }
            }
        }

        if (!needsSubdivision)
            return;

        int emitByHoriz = (int)MathF.Ceiling(distXZ / emitSpacingXZ);
        int emitByVert = (int)MathF.Ceiling(totalDy / (FfxivPhysicsConstants.MaxStepHeight - 0.06f));
        int emitCount = Math.Max(2, Math.Max(emitByHoriz, emitByVert));
        float walkY = a.Y;
        for (int k = 1; k < emitCount; k++)
        {
            float u = (float)k / emitCount;
            Vector3 p = Vector3.Lerp(a, b, u);
            if (collision.RaycastDown(p.X, MathF.Max(p.Y, walkY) + 1.25f, p.Z, 2.50f, out RaycastHit hit, walkableOnly: true))
            {
                walkY = hit.Point.Y;
                outList.Add(new Vector3(p.X, hit.Point.Y, p.Z));
            }
        }
    }

    internal static bool CanWalkStraightSafe(
        Vector3 a,
        Vector3 b,
        CollisionMesh collision,
        SurfaceGraph graph,
        CourseMarker? avoidGoal = null,
        float sampleStep = 0.07f)
    {
        Vector2 deltaXZ = new(b.X - a.X, b.Z - a.Z);
        float distXZ = deltaXZ.Length();
        if (distXZ < 1e-4f)
            return MathF.Abs(a.Y - b.Y) <= 0.35f;

        int na = graph.FindNearestNode(a, maxRadiusXZ: 0.35f, maxDeltaY: 0.45f);
        int nb = graph.FindNearestNode(b, maxRadiusXZ: 0.35f, maxDeltaY: 0.45f);
        bool eitherNarrow = (na >= 0 && graph.Nodes[na].IsNarrowBeam) || (nb >= 0 && graph.Nodes[nb].IsNarrowBeam);
        bool eitherWallHugging = (na >= 0 && graph.Nodes[na].IsWallHugging) || (nb >= 0 && graph.Nodes[nb].IsWallHugging);
        bool enforceWideWallMargin = !eitherNarrow && !eitherWallHugging;
        float losRadius = enforceWideWallMargin ? 0.40f : 0.28f;
        float losLowHeight = enforceWideWallMargin ? FfxivPhysicsConstants.MaxStepHeight + losRadius + 0.03f : 0.80f;

        Vector2 dirXZ = deltaXZ / distXZ;
        Vector2 perpXZ = new(-dirXZ.Y, dirXZ.X);

        float dist3D = Vector3.Distance(a, b);
        int steps = Math.Max(4, (int)MathF.Ceiling(dist3D / MathF.Max(0.05f, sampleStep)));
        float prevY = a.Y;
        float latOffset = eitherNarrow ? 0.14f : 0.24f;
        int consecutiveBevel = 0;
        float lastWalkY = a.Y;

        int profileStride = Math.Max(1, (int)MathF.Ceiling(1.40f / MathF.Max(0.01f, dist3D / steps)));
        var groundProfile = new List<Vector3>(steps / profileStride + 3) { a };
        float maxChordDevY = 0f;

        for (int s = 0; s <= steps; s++)
        {
            float t = (float)s / steps;
            Vector3 sample = Vector3.Lerp(a, b, t);
            float probeTop = (s == 0 ? a.Y : prevY) + 1.25f;
            if (!collision.RaycastDown(sample.X, probeTop, sample.Z, 1.97f, out RaycastHit hit, walkableOnly: false))
                return false;

            if (s > 0)
            {
                float stepDy = hit.Point.Y - prevY;
                if (hit.IsWalkable)
                {
                    if (MathF.Abs(stepDy) > 0.355f)
                        return false;
                    if (stepDy > 0.24f && hit.Normal.Y < 0.85f)
                        return false;
                }
                else if (MathF.Abs(stepDy) > 0.22f)
                {
                    return false;
                }
            }

            if (hit.IsWalkable)
            {
                consecutiveBevel = 0;
                lastWalkY = hit.Point.Y;
            }
            else if (s > 0 &&
                     s < steps &&
                     hit.Normal.Y >= 0.50f &&
                     consecutiveBevel < 3 &&
                     MathF.Abs(hit.Point.Y - lastWalkY) <= FfxivPhysicsConstants.MaxStepHeight - 0.03f)
            {
                consecutiveBevel++;
            }
            else
            {
                return false;
            }

            prevY = hit.Point.Y;
            float devY = MathF.Abs(hit.Point.Y - sample.Y);
            if (devY > maxChordDevY)
                maxChordDevY = devY;

            if (s > 0 && s < steps && (s % profileStride) == 0)
                groundProfile.Add(hit.Point);

            if (enforceWideWallMargin && s > 0 && s < steps)
            {
                if (!SurfaceGraphBuilder.HasWalkWallMargin(hit.Point, collision, 0.40f))
                    return false;
            }
            else if (!SurfaceGraphBuilder.HasBodyWallClearance(hit.Point, collision, 0.245f))
            {
                return false;
            }

            if (avoidGoal != null && avoidGoal.ContainsPoint(hit.Point, extraRadius: 0.30f))
                return false;

            if (s > 0 && s < steps)
            {
                for (int side = -1; side <= 1; side += 2)
                {
                    float lx = hit.Point.X + perpXZ.X * (latOffset * side);
                    float lz = hit.Point.Z + perpXZ.Y * (latOffset * side);
                    if (!collision.RaycastDown(lx, hit.Point.Y + 0.52f, lz, 1.05f, out RaycastHit latHit, walkableOnly: false) ||
                        !latHit.IsWalkable ||
                        MathF.Abs(latHit.Point.Y - hit.Point.Y) > (enforceWideWallMargin ? 0.28f : 0.35f))
                    {
                        return false;
                    }
                }
            }
        }

        if (MathF.Abs(prevY - b.Y) > 0.35f)
            return false;

        if (groundProfile.Count <= 2 || maxChordDevY <= 0.12f)
        {
            if (!collision.HasLineOfSightCapsule(a, b, losRadius, heightOffset: losLowHeight) ||
                !collision.HasLineOfSightCapsule(a, b, losRadius, heightOffset: 1.30f))
            {
                return false;
            }
            if (enforceWideWallMargin &&
                (!collision.HasLineOfSightCapsule(a, b, 0.28f, heightOffset: 0.80f) ||
                 !collision.HasLineOfSightCapsule(a, b, 0.28f, heightOffset: 1.40f)))
            {
                return false;
            }
            return true;
        }

        groundProfile.Add(b);
        for (int p = 0; p + 1 < groundProfile.Count; p++)
        {
            Vector3 p0 = groundProfile[p];
            Vector3 p1 = groundProfile[p + 1];
            if (!collision.HasLineOfSightCapsule(p0, p1, losRadius, heightOffset: losLowHeight) ||
                !collision.HasLineOfSightCapsule(p0, p1, losRadius, heightOffset: 1.30f))
            {
                return false;
            }
            if (enforceWideWallMargin &&
                (!collision.HasLineOfSightCapsule(p0, p1, 0.28f, heightOffset: 0.80f) ||
                 !collision.HasLineOfSightCapsule(p0, p1, 0.28f, heightOffset: 1.40f)))
            {
                return false;
            }
        }

        return true;
    }

    internal static void AppendGoalWalkIn(List<RouteSegment> segments, Vector3 goalFloorPos)
    {
        if (segments.Count > 0 && segments[^1].Kind == RouteSegmentKind.Walk && segments[^1].Waypoints.Count > 0)
        {
            if (Vector3.Distance(segments[^1].Waypoints[^1], goalFloorPos) > 0.05f)
                segments[^1].Waypoints.Add(goalFloorPos);
        }
        else
        {
            segments.Add(new RouteSegment
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = [goalFloorPos],
                EstimatedSeconds = 0.25f
            });
        }
    }

    internal static float ComputeRealisticRouteSeconds(IReadOnlyList<RouteSegment> segments, MovementProfile profile)
    {
        float walkCruise = MathF.Max(1.0f, CharacterPhysicsSimulator.GetBaseCruiseSpeed(profile));
        float total = 0f;
        float moonsporeRemSec = 0f;
        for (int i = 0; i < segments.Count; i++)
        {
            var seg = segments[i];
            if (seg.Kind == RouteSegmentKind.SpeedBoost)
            {
                total += MathF.Min(seg.EstimatedSeconds, 0.45f);
                moonsporeRemSec = FfxivPhysicsConstants.MoonsporeDurationSec;
                continue;
            }

            if (seg.Kind == RouteSegmentKind.Walk)
            {
                float len = 0f;
                for (int w = 0; w + 1 < seg.Waypoints.Count; w++)
                    len += HorizontalDist(seg.Waypoints[w], seg.Waypoints[w + 1]);
                if (len > 0.01f)
                {
                    if (moonsporeRemSec > 0.05f)
                    {
                        float boostDist = MathF.Min(len, moonsporeRemSec * FfxivPhysicsConstants.MoonsporeSpeed);
                        float boostSec = boostDist / FfxivPhysicsConstants.MoonsporeSpeed;
                        float remDist = len - boostDist;
                        float remSec = remDist / walkCruise;
                        moonsporeRemSec = MathF.Max(0f, moonsporeRemSec - boostSec);
                        total += boostSec + remSec;
                    }
                    else
                    {
                        total += len / walkCruise;
                    }
                }
                else
                {
                    float fallbackSec = MathF.Min(seg.EstimatedSeconds, 0.25f);
                    total += fallbackSec;
                    moonsporeRemSec = MathF.Max(0f, moonsporeRemSec - fallbackSec);
                }
                continue;
            }

            if (seg.Maneuver is { } m)
            {
                float spd = MathF.Max(1.0f, CharacterPhysicsSimulator.GetSpeedValue(m.Speed, profile));
                float runwayLen = HorizontalDist(m.RunwayStart, m.TakeoffPoint);
                float runwaySec = runwayLen / spd;
                float flightSec = m.Kind switch
                {
                    JumpEdgeKind.Jump => MathF.Max(0.25f, FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(m.LandingPoint.Y - m.TakeoffPoint.Y) ?? 0.6f),
                    JumpEdgeKind.DropOff => MathF.Sqrt(2f * MathF.Max(0.1f, m.TakeoffPoint.Y - m.LandingPoint.Y) / MathF.Abs(FfxivPhysicsConstants.Gravity)) +
                                            HorizontalDist(m.TakeoffPoint, m.LandingPoint) / spd,
                    JumpEdgeKind.Updraft => 2.0f,
                    _ => MathF.Min(m.Cost, 2.0f)
                };
                float stepSec = runwaySec + flightSec + (m.StandDuringStartup ? 0.15f : 0f);
                float riskPenaltySec = 0f;
                if (m.FailureProbability > ContinuousJumpRiskModel.AutoPilotMaxFailureProb)
                {
                    float basePhys = m.PhysicalSeconds > 0f ? m.PhysicalSeconds : stepSec;
                    float retryExcess = MathF.Max(0f, m.Cost - basePhys - 0.30f);
                    riskPenaltySec = retryExcess + (m.FailureProbability - ContinuousJumpRiskModel.AutoPilotMaxFailureProb) * 28.0f;
                }
                total += stepSec + riskPenaltySec;
                moonsporeRemSec = MathF.Max(0f, moonsporeRemSec - stepSec);
            }
            else
            {
                float stepSec = MathF.Min(seg.EstimatedSeconds, 2.0f);
                total += stepSec;
                moonsporeRemSec = MathF.Max(0f, moonsporeRemSec - stepSec);
            }
        }
        return total;
    }

    internal static int FindBestStartNode(
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        Vector3 startPos,
        HashSet<int>? penalizedWalkNodes,
        CollisionMesh? collision = null)
    {
        var nearby = new List<int>(64);
        graph.QueryNearbyNodes(startPos, 2.5f, nearby);

        int bestTier = int.MaxValue;
        float bestDistSq = float.MaxValue;
        int bestId = -1;

        foreach (int id in nearby)
        {
            var n = graph.Nodes[id];
            if (n.IsGoalZone || MathF.Abs(n.Position.Y - startPos.Y) > 3.0f)
                continue;

            bool connected = graph.WalkAdjacency[id].Count > 0 || jumpAdj[id].Count > 0;
            if (!connected)
                continue;

            bool hasDirectLos = collision == null ||
                                (MathF.Abs(n.Position.Y - startPos.Y) <= 0.55f &&
                                 collision.HasLineOfSightCapsule(startPos, n.Position, 0.24f, heightOffset: 0.80f));
            bool multiNodeOrJump = (n.PlatformId >= 0 && graph.PlatformNodes.TryGetValue(n.PlatformId, out var pList) && pList.Count >= 2) ||
                                   jumpAdj[id].Count > 0;
            bool penalized = penalizedWalkNodes != null && penalizedWalkNodes.Contains(id);

            int tier = (hasDirectLos, multiNodeOrJump, penalized) switch
            {
                (true, true, false) => 0,
                (true, false, false) => 1,
                (true, _, true) => 2,
                (false, true, false) => 3,
                (false, false, false) => 4,
                _ => 5
            };

            float dSq = Vector3.DistanceSquared(n.Position, startPos);
            if (tier < bestTier || (tier == bestTier && dSq < bestDistSq))
            {
                bestTier = tier;
                bestDistSq = dSq;
                bestId = id;
            }
        }

        if (bestId >= 0)
            return bestId;

        int fallback = graph.FindNearestNode(startPos, maxRadiusXZ: 3.5f, maxDeltaY: 4.0f, excludeGoal: true);
        return fallback >= 0 ? fallback : graph.FindNearestNode(startPos, maxRadiusXZ: 8.0f, maxDeltaY: 8.0f, excludeGoal: false);
    }

    private static List<TrophyReachabilityDiagnostic> BuildEmptyDiagnostics(CourseScene scene, string reason)
    {
        var list = new List<TrophyReachabilityDiagnostic>(scene.Trophies.Count);
        for (int i = 0; i < scene.Trophies.Count; i++)
        {
            var t = scene.Trophies[i];
            list.Add(new TrophyReachabilityDiagnostic(i, t.Label, t.Position, false, false, false, reason));
        }
        return list;
    }
}
